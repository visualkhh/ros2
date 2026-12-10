#!/usr/bin/env python3
"""SmolVLA 추론 서버 (pa200 GPU). 엔진 미션의 VLA 집기가 10 Hz 로 부른다.

    HF_HOME=artifacts/ml/hf-cache ml/vla/.venv/bin/python ml/vla/serve_smolvla.py \
        --model artifacts/ml/vla/runs/smolvla-v10/checkpoints/last/pretrained_model --port 8766

POST /act  multipart/form-data
  모델 꼴은 행동 길이로 안다 (to_lerobot.FORMATS: 8 = v10, 6 = pick). GET /health 의 "format" · "state" 가 지금 모델이 받는 것
  info      JSON {"task": "pick up the can", "state": [그 꼴의 state 순서 — v10 13 개 · pick 9 개 (j1-4 · grip · cur_grip · target xyz base_link)],
                  "realsense": {"encoding": "jpeg"|"rgb8", "width", "height"}, "pi": {...}, "depth": {"encoding": "16UC1"|"jpeg", ...}}
  realsense 손목 RealSense color (640x360)
  pi        차체 Pi 카메라 (400x300, jpeg) — v10 만
  depth     RealSense depth: v10 = 424x240 (raw), pick = color 에 맞춘 640x360 (16UC1 mm, 또는 to_lerobot 과 같게 칠한 jpeg)
→ {"actions": [[v, w, j1, j2, j3, j4, grip, done], …] (chunk 50 개, 10 Hz — pick 모델도 같은 8 칸, v · w = 0), "ms": 추론 시간}
GET /health → {"ok": true, "model": 경로, "name": "<run>/<step>", "models": [고를 수 있는 체크포인트], "loading": 불러오는 이름|null, "error": 마지막 불러오기 오류}
POST /model {"name": "<run>/<step>"} → 뒤에서 불러와 바꾼다 (바로 {"ok": true, "loading": 이름}). 다 되면 /health 의 name 이 바뀐다
  — 엔진 vla_pilot 노드가 부른다 (viz 분리수거 탭 "VLA 모델" → service vla_pilot/model)
"""
import argparse
import io
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
import torch
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from to_lerobot import DEPTH_FAR_MM, FORMATS  # 학습 데이터와 같은 크기 · 깊이 칠하기

RUNS = Path(__file__).resolve().parents[2] / "artifacts" / "ml" / "vla" / "runs"


def model_id(path) -> str:
    """…/runs/<run>/checkpoints/<step>/pretrained_model → "<run>/<step>" (밖이면 경로 그대로)."""
    p = Path(path).resolve()
    return f"{p.parents[2].name}/{p.parent.name}" if p.parent.parent.name == "checkpoints" else str(p)


def list_models(runs: Path) -> list[str]:
    found = [p / "pretrained_model" for p in runs.glob("*/checkpoints/*") if p.name.isdigit() and (p / "pretrained_model" / "model.safetensors").exists()]
    return sorted(model_id(p) for p in found)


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
        self.name = model_id(path)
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
    model: Model = None
    runs: Path = RUNS
    device = "cuda"
    loading: str | None = None
    load_error = ""
    swap_lock = threading.Lock()
    dump = ""
    dumped = 0

    @classmethod
    def load(cls, name: str):
        try:
            new = Model(str(cls.runs / name.split("/")[0] / "checkpoints" / name.split("/")[1] / "pretrained_model"), cls.device)
            old, cls.model = cls.model, new  # 새것을 다 불러온 뒤 바꾼다 (그동안 요청은 옛 모델로)
            del old
            torch.cuda.empty_cache()
            cls.load_error = ""
            print(f"[serve_smolvla] 모델 → {name}", flush=True)
        except Exception as e:  # noqa: BLE001 — 실패해도 옛 모델로 계속
            cls.load_error = f"{name}: {type(e).__name__}: {e}"
        finally:
            cls.loading = None

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Access-Control-Allow-Origin", "*")  # viz 분리수거 탭이 /health 를 브라우저에서 읽는다
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/health"):
            return self.reply(200, {"ok": True, "model": self.model.path, "name": self.model.name, "models": list_models(self.runs),
                                    "format": self.model.format, "state": self.model.spec["state"],
                                    "loading": self.loading, "error": self.load_error})
        self.reply(404, {"error": "not found"})

    def do_POST(self):
        if self.path.startswith("/model"):
            try:
                name = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))) or b"{}").get("name", "")
            except ValueError:
                name = ""
            if name not in list_models(self.runs):
                return self.reply(400, {"ok": False, "error": f"없는 모델: {name}"})
            with Handler.swap_lock:
                if Handler.loading:
                    return self.reply(409, {"ok": False, "error": f"이미 불러오는 중: {Handler.loading}"})
                Handler.loading = name
            threading.Thread(target=Handler.load, args=(name,), daemon=True).start()
            return self.reply(200, {"ok": True, "loading": name, "name": name})
        if not self.path.startswith("/act"):
            return self.reply(404, {"error": "not found"})
        try:
            body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            parts = parse_multipart(body, self.headers.get("Content-Type", ""))
            info = json.loads(parts["info"])
            state = [float(x) for x in info["state"]]
            spec = self.model.spec
            if len(state) != len(spec["state"]):
                raise ValueError(f"{self.model.format} 모델의 state 는 {len(spec['state'])} 개 ({', '.join(spec['state'])}) — {len(state)} 개 왔다")
            images = {name: to_rgb(parts[name], info.get(name, {}), shape) for name, shape in spec["cameras"].items()}
            t0 = time.perf_counter()
            actions = self.model.act(info.get("task", "pick up the can"), state, images)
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
    p.add_argument("--model", required=True)
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8766)
    p.add_argument("--device", default="cuda")
    p.add_argument("--dump", default="", help="디버그: 요청마다 입력 이미지 · state · 행동을 <dump>/NNNNN.npz 로")
    p.add_argument("--runs", default=str(RUNS), help="고를 수 있는 체크포인트: <runs>/<run>/checkpoints/<step>/pretrained_model")
    args = p.parse_args()
    Handler.runs, Handler.device, Handler.dump = Path(args.runs), args.device, args.dump
    if args.dump:
        Path(args.dump).mkdir(parents=True, exist_ok=True)
    Handler.model = Model(args.model, args.device)
    print(f"[serve_smolvla] {args.model} → http://{args.host}:{args.port}/act", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
