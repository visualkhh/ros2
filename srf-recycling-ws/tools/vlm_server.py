#!/usr/bin/env python3
"""VLM sidecar (PC): 엔진 vlm 노드(vlm/query·vlm/select·vlm/detect)가 HTTP 로 묻는다. 로봇(Pi)은 모델을 돌리지 않는다.

  ml/vlm/.venv/bin/python tools/vlm_server.py --model artifacts/models/vlm/runs/v1/merged   # torch
  ml/vlm/.venv/bin/python tools/vlm_server.py --onnx artifacts/models/vlm/onnx/v1           # ONNX (export_onnx.py)

  GET  /health → {"ok":true,"model":...}
  POST /query  {"image_b64","encoding":"jpeg|png|rgb8|bgr8","width","height","question"} → {"ok":true,"answer":...}
"""
import argparse
import base64
import io
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from pathlib import Path

import numpy as np
from PIL import Image

sys.path.append(str(Path(__file__).resolve().parents[1] / "ml" / "vlm"))  # smol.py, export_onnx.py
import smol  # noqa: E402


def image_from(payload):
    raw = base64.b64decode(payload["image_b64"])
    encoding = str(payload.get("encoding", "jpeg")).lower()
    if encoding in ("jpeg", "jpg", "png"):
        return Image.open(io.BytesIO(raw)).convert("RGB")
    array = np.frombuffer(raw, dtype=np.uint8).reshape(int(payload["height"]), int(payload["width"]), 3)
    return Image.fromarray(array[:, :, ::-1] if encoding == "bgr8" else array, "RGB")


class Handler(BaseHTTPRequestHandler):
    answer = None  # (image, question) -> str
    model = ""
    lock = threading.Lock()  # 모델 하나를 여러 요청이 같이 쓰지 않게

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "model": self.model})
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        if self.path != "/query":
            self.reply(404, {"ok": False, "error": "not found"})
            return
        try:
            payload = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))).decode("utf-8"))
            question = str(payload.get("question", "")).strip() or "What do you see?"
            image = image_from(payload)
            with self.lock:
                text = self.answer(image, question)
            self.reply(200, {"ok": True, "answer": text})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        sys.stderr.write("[vlm serve] " + fmt % args + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--model", help="torch 모델 (train.py 의 RUN/merged 또는 HF 이름)")
    group.add_argument("--onnx", help="export_onnx.py 결과 폴더")
    parser.add_argument("--device", default="auto", choices=["auto", "cpu", "cuda"],
                        help="torch 추론 장치 (auto: CUDA 있으면 GPU, 없으면 CPU)")
    parser.add_argument("--host", default="0.0.0.0")  # 로봇(Pi)이 LAN 으로 붙는다
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--threads", type=int, default=0)
    args = parser.parse_args()
    if args.onnx:
        from export_onnx import OnnxVlm
        vlm = OnnxVlm(args.onnx, threads=args.threads)
        Handler.answer = staticmethod(lambda image, question: vlm.generate(image, question))
        Handler.model = f"onnx:{args.onnx}"
    else:
        import torch
        device = args.device
        if device == "auto":
            device = "cuda" if torch.cuda.is_available() else "cpu"
        if args.threads > 0:
            torch.set_num_threads(args.threads)
        processor, net = smol.load(args.model, device=device)
        net.eval()
        Handler.answer = staticmethod(lambda image, question: smol.generate(processor, net, image, question))
        Handler.model = f"torch:{args.model} ({device})"
    print(f"[vlm serve] {Handler.model} → http://{args.host}:{args.port}/query", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
