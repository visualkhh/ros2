#!/usr/bin/env python3
"""SmolVLA 추론 서버 (pa200 GPU). 엔진 미션의 VLA 집기가 10 Hz 로 부른다.

    HF_HOME=artifacts/ml/hf-cache ml/vla/.venv/bin/python ml/vla/serve_smolvla.py \
        --model artifacts/ml/vla/runs/smolvla-v10/checkpoints/last/pretrained_model --port 8766

POST /act  multipart/form-data
  info      JSON {"task": "pick up the can", "state": [13 개 — to_lerobot.STATE_NAMES 순서],
                  "realsense": {"encoding": "jpeg"|"rgb8", "width", "height"}, "pi": {...}, "depth": {"encoding": "16UC1"|"jpeg", ...}}
  realsense 손목 RealSense color (640x360)
  pi        차체 Pi 카메라 (400x300, jpeg)
  depth     RealSense depth (424x240: 16UC1 mm, 또는 엔진이 to_lerobot 과 같게 칠해 보낸 jpeg)
→ {"actions": [[v, w, j1, j2, j3, j4, grip, done], …] (chunk 50 개, 10 Hz), "ms": 추론 시간}
GET /health → {"ok": true, "model": …}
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
from to_lerobot import CAMERAS, DEPTH_FAR_MM, STATE_NAMES  # 학습 데이터와 같은 크기 · 깊이 칠하기

RENAME = {"observation.images.realsense": "observation.images.camera1",
          "observation.images.pi": "observation.images.camera2",
          "observation.images.depth": "observation.images.camera3"}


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
        self.pre, self.post = make_pre_post_processors(
            self.policy.config, pretrained_path=path,
            preprocessor_overrides={"device_processor": {"device": device},
                                    "rename_observations_processor": {"rename_map": RENAME}})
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
        return chunk.squeeze(0).float().cpu().numpy()


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"  # keep-alive (엔진 http 클라이언트가 연결을 이어 쓴다)
    model: Model = None

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path.startswith("/health"):
            return self.reply(200, {"ok": True, "model": self.model.path})
        self.reply(404, {"error": "not found"})

    def do_POST(self):
        if not self.path.startswith("/act"):
            return self.reply(404, {"error": "not found"})
        try:
            body = self.rfile.read(int(self.headers.get("Content-Length", 0)))
            parts = parse_multipart(body, self.headers.get("Content-Type", ""))
            info = json.loads(parts["info"])
            state = [float(x) for x in info["state"]]
            if len(state) != len(STATE_NAMES):
                raise ValueError(f"state 는 {len(STATE_NAMES)} 개 ({', '.join(STATE_NAMES)}) — {len(state)} 개 왔다")
            images = {name: to_rgb(parts[name], info.get(name, {}), shape) for name, shape in CAMERAS.items()}
            t0 = time.perf_counter()
            actions = self.model.act(info.get("task", "pick up the can"), state, images)
            self.reply(200, {"actions": np.round(actions, 5).tolist(), "ms": round((time.perf_counter() - t0) * 1000, 1)})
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
    args = p.parse_args()
    Handler.model = Model(args.model, args.device)
    print(f"[serve_smolvla] {args.model} → http://{args.host}:{args.port}/act", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
