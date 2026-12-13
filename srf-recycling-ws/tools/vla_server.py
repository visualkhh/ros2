#!/usr/bin/env python3
"""VLA 추론 서버 (SmolVLA, pa200 GPU) — 엔진 vla_pilot 노드의 VLA 집기가 10 Hz 로 부른다. detect_server.py 와 같은 꼴: 모델은 주소 경로로.

    HF_HOME=artifacts/ml/hf-cache ml/vla/.venv/bin/python tools/vla_server.py --port 8766 [--preload smolvla-v10/020000]
    (./tools/run-vla.sh 가 이렇게 띄운다)

GET  /health → {"ok": true, "models": [고를 수 있는 "<run>/<step>"], "loaded": [{"name","format","state"}], "name": 마지막에 올린 것,
                "loading": 불러오는 이름|null, "error": 마지막 불러오기 오류}
POST /load/<run>/<step> → 뒤에서 불러온다 (바로 {"ok": true, "loading": 이름}) — 엔진이 model.json 의 모델을 미리 올린다
POST /act/<run>/<step>  multipart/form-data — 아직 안 올라왔으면 불러오기를 시작하고 503 {"error", "loading"}
  모델 꼴은 행동 길이로 안다 (to_lerobot.FORMATS: 8 = v10, 6 = pick). /health 의 loaded[].format · state 가 그 모델이 받는 것
  info      JSON {"task": "pick up the can", "state": [그 꼴의 state 순서 — v10 13 개 · pick 9 개 (j1-4 · grip · cur_grip · target xyz base_link)],
                  "realsense": {"encoding": "jpeg"|"rgb8", "width", "height"}, "pi": {...}, "depth": {"encoding": "16UC1"|"jpeg", ...}}
  realsense 손목 RealSense color (640x360)
  pi        차체 Pi 카메라 (400x300, jpeg) — v10 만
  depth     손목 depth (16UC1 mm 또는 jpeg)
  → {"actions": [[v, w, j1, j2, j3, j4, grip, done] x 묶음], "ms"} — 늘 8 칸 (pick 꼴은 v, w = 0)
"""
import argparse
import io
import json
import sys
import threading
import time
from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import torch
from PIL import Image

WS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(WS / "ml" / "vla"))
from to_lerobot import DEPTH_FAR_MM, FORMATS  # noqa: E402  학습 데이터와 같은 크기 · 깊이 칠하기 (ml/vla/to_lerobot.py)

RUNS = WS / "artifacts" / "ml" / "vla" / "runs"
KEEP = 2  # shortcut: GPU 에 이만큼까지 올려 둔다 (넘으면 가장 오래 안 쓴 것을 내린다) — 큰 모델이 늘면 메모리로 정한다


def list_models(runs: Path) -> list[str]:
    """<runs>/<run>/checkpoints/<step>/pretrained_model → "<run>/<step>"."""
    return sorted(f"{p.parent.parent.name}/{p.name}" for p in runs.glob("*/checkpoints/*")
                  if p.name.isdigit() and (p / "pretrained_model" / "model.safetensors").exists())


# 카메라 이름 → smolvla_base 의 camera1~3 (train-smolvla.sh 와 같게)
RENAMES = {"v10": {"observation.images.realsense": "observation.images.camera1",
                   "observation.images.pi": "observation.images.camera2",
                   "observation.images.depth": "observation.images.camera3"},
           "pick": {"observation.images.realsense": "observation.images.camera1",
                    "observation.images.depth": "observation.images.camera2"}}


def parse_multipart(body: bytes, content_type: str) -> dict[str, bytes]:
    boundary = content_type.split("boundary=", 1)[1].strip().strip('"').encode()
    parts = {}
    for chunk in body.split(b"--" + boundary):
        if b"\r\n\r\n" not in chunk:
            continue
        head, data = chunk.split(b"\r\n\r\n", 1)
        name = head.split(b'name="', 1)[1].split(b'"', 1)[0].decode() if b'name="' in head else None
        if name:
            parts[name] = data[:-2] if data.endswith(b"\r\n") else data
    return parts


def to_rgb(data: bytes, meta: dict, shape) -> np.ndarray:
    enc = meta.get("encoding", "jpeg")
    if enc in ("jpeg", "jpg"):
        image = np.asarray(Image.open(io.BytesIO(data)).convert("RGB"))
    elif enc == "rgb8":
        image = np.frombuffer(data, np.uint8).reshape(int(meta["height"]), int(meta["width"]), 3)
    elif enc == "bgr8":
        image = np.frombuffer(data, np.uint8).reshape(int(meta["height"]), int(meta["width"]), 3)[..., ::-1]
    elif enc == "16UC1":  # 깊이 mm → to_lerobot.load_depth 와 같은 3채널
        d = np.frombuffer(data, "<u2").reshape(int(meta["height"]), int(meta["width"])).astype(np.float32)
        v = np.where(d > 0, np.clip(1.0 - d / DEPTH_FAR_MM, 0.0, 1.0) * 255.0, 0.0).astype(np.uint8)
        image = np.repeat(v[..., None], 3, axis=2)
    else:
        raise ValueError(f"모르는 encoding {enc}")
    if image.shape[:2] != tuple(shape):  # 학습과 같은 크기로 (보통은 이미 같다)
        image = np.asarray(Image.fromarray(image).resize((shape[1], shape[0]), Image.BILINEAR))
    return image


class Model:
    def __init__(self, path: str, device: str):
        from lerobot.policies.factory import make_pre_post_processors
        from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy

        self.path = path
        self.policy = SmolVLAPolicy.from_pretrained(path).to(device).eval()
        actions = self.policy.config.output_features["action"].shape[0]
        self.format = next(name for name, f in FORMATS.items() if len(f["action"]) == actions)
        self.spec = FORMATS[self.format]
        self.pre, self.post = make_pre_post_processors(
            self.policy.config, pretrained_path=path,
            preprocessor_overrides={"device_processor": {"device": device},
                                    "rename_observations_processor": {"rename_map": RENAMES[self.format]}})
        self.lock = threading.Lock()  # GPU 하나 — 요청을 한 줄로

    def act(self, task: str, state, images: dict[str, np.ndarray]) -> np.ndarray:
        obs = {f"observation.images.{name}": torch.from_numpy(np.ascontiguousarray(img)).permute(2, 0, 1).float() / 255.0
               for name, img in images.items()}
        obs["observation.state"] = torch.tensor(state, dtype=torch.float32)
        obs["task"] = task
        with self.lock, torch.no_grad():
            self.policy.reset()  # 묶음마다 새로 (엔진이 매번 최신 관측으로 다시 묻는다)
            batch = self.pre(obs)
            chunk = self.policy.predict_action_chunk(batch)  # [1, chunk, 8] (정규화된 값)
            chunk = self.post(chunk)
        out = chunk.squeeze(0).float().cpu().numpy()
        if self.format == "pick":  # 엔진은 늘 8 칸 [v, w, j1-4, grip, done] 을 읽는다 — 몸은 서 있다
            out = np.concatenate([np.zeros((len(out), 2), out.dtype), out], axis=1)
        return out


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"  # keep-alive (엔진 http 클라이언트가 연결을 이어 쓴다)
    runs: Path = RUNS
    device = "cuda"
    models: "OrderedDict[str, Model]" = OrderedDict()  # 이름 → 올린 모델 (오래 안 쓴 것부터)
    last = ""
    loading: str | None = None
    load_error = ""
    lock = threading.Lock()
    dump = ""
    dumped = 0

    @classmethod
    def start_load(cls, name: str) -> bool:
        """뒤에서 불러오기 시작 (이미 올라왔거나 다른 것을 불러오는 중이면 False)."""
        with cls.lock:
            if name in cls.models or cls.loading:
                return False
            cls.loading = name
        threading.Thread(target=cls.load, args=(name,), daemon=True).start()
        return True

    @classmethod
    def load(cls, name: str):
        try:
            run, step = name.split("/")
            model = Model(str(cls.runs / run / "checkpoints" / step / "pretrained_model"), cls.device)
            with cls.lock:
                cls.models[name] = model
                while len(cls.models) > KEEP:
                    cls.models.popitem(last=False)
                cls.last, cls.load_error = name, ""
            torch.cuda.empty_cache()
            print(f"[vla_server] 올림 {name}", flush=True)
        except Exception as e:  # noqa: BLE001 — 실패해도 서버는 계속
            cls.load_error = f"{name}: {type(e).__name__}: {e}"
            print(f"[vla_server] 못 올림 {cls.load_error}", flush=True)
        finally:
            cls.loading = None

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def model_name(self, prefix: str) -> str:
        return self.path.split("?")[0][len(prefix):].strip("/")

    def do_GET(self):
        if self.path.startswith("/health"):
            with Handler.lock:
                loaded = [{"name": n, "format": m.format, "state": m.spec["state"]} for n, m in Handler.models.items()]
            return self.reply(200, {"ok": True, "models": list_models(self.runs), "loaded": loaded, "name": Handler.last,
                                    "loading": Handler.loading, "error": Handler.load_error})
        self.reply(404, {"error": "not found"})

    def do_POST(self):
        body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
        if self.path.startswith("/load/"):
            name = self.model_name("/load/")
            if name not in list_models(self.runs):
                return self.reply(400, {"ok": False, "error": f"없는 모델: {name}"})
            started = Handler.start_load(name)
            return self.reply(200, {"ok": True, "name": name, "loading": Handler.loading, "loaded": name in Handler.models, "started": started})
        if not self.path.startswith("/act"):
            return self.reply(404, {"error": "not found"})
        name = self.model_name("/act")
        if not name:
            return self.reply(400, {"error": "모델을 경로로: POST /act/<run>/<step> (GET /health 의 models)"})
        with Handler.lock:
            model = Handler.models.get(name)
            if model:
                Handler.models.move_to_end(name)
        if model is None:
            if name not in list_models(self.runs):
                return self.reply(400, {"error": f"없는 모델: {name}"})
            Handler.start_load(name)
            return self.reply(503, {"error": f"{name} 불러오는 중 — 잠시 뒤 다시", "loading": Handler.loading})
        try:
            parts = parse_multipart(body, self.headers.get("Content-Type", ""))
            info = json.loads(parts["info"])
            state = [float(x) for x in info["state"]]
            spec = model.spec
            if len(state) != len(spec["state"]):
                raise ValueError(f"{model.format} 모델의 state 는 {len(spec['state'])} 개 ({', '.join(spec['state'])}) — {len(state)} 개 왔다")
            images = {cam: to_rgb(parts[cam], info.get(cam, {}), shape) for cam, shape in spec["cameras"].items()}
            t0 = time.perf_counter()
            actions = model.act(info.get("task", "pick up the can"), state, images)
            if self.dump:  # 디버그: 받은 입력과 낸 행동을 그대로 남긴다 (학습 프레임과 비교)
                Handler.dumped += 1
                np.savez_compressed(Path(self.dump) / f"{Handler.dumped:05d}.npz", task=info.get("task", ""), state=np.asarray(state),
                                    actions=actions, **images)
            self.reply(200, {"actions": actions.astype(np.float64).round(5).tolist(), "ms": round((time.perf_counter() - t0) * 1000, 1)})
        except Exception as e:  # 엔진은 오류면 스크립트 집기로 되돌아간다
            self.reply(400, {"error": f"{type(e).__name__}: {e}"})

    def log_message(self, fmt, *args):
        pass


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8766)
    p.add_argument("--device", default="auto", help="auto = cuda → mps → cpu 중 되는 것 (사용자 2026-12-14)")
    p.add_argument("--preload", default="", help='켤 때 미리 올릴 모델 "<run>/<step>" (없으면 첫 요청 · 엔진 /load 때)')
    p.add_argument("--dump", default="", help="디버그: 요청마다 입력 이미지 · state · 행동을 <dump>/NNNNN.npz 로")
    p.add_argument("--runs", default=str(RUNS), help="고를 수 있는 체크포인트: <runs>/<run>/checkpoints/<step>/pretrained_model")
    args = p.parse_args()
    device = args.device
    if device == "auto":  # cuda (pa200 GPU) → mps (Mac) → cpu
        device = "cuda" if torch.cuda.is_available() else "mps" if torch.backends.mps.is_available() else "cpu"
    print(f"[vla] 장치 {device}", flush=True)
    Handler.runs, Handler.device, Handler.dump = Path(args.runs), device, args.dump
    if args.dump:
        Path(args.dump).mkdir(parents=True, exist_ok=True)
    if args.preload:
        Handler.loading = args.preload
        Handler.load(args.preload)
    print(f"[vla_server] http://{args.host}:{args.port}/act/<run>/<step> — 모델 {len(list_models(Handler.runs))} 개 ({Handler.runs})", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
