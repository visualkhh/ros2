#!/usr/bin/env python3
"""VLA sidecar (PC): 엔진 vla 노드(vla/execute)가 4 Hz 로 관측을 보내면 앞으로 8 스텝 행동을 돌려준다.

  ml/vlm/.venv/bin/python tools/vla_server.py --head artifacts/models/vla/runs/v1/head.pt \\
      --vlm artifacts/models/vlm/runs/v1/merged

  GET  /health → {"ok":true,"model":...}
  POST /act    {"instruction", "state":{odom, arm, ee, scan_front_min, target_xyz, bin_xyz},
                "rgb":{"b64","encoding","width","height"}, "depth":{"b64","encoding":"16UC1","width","height","step"}}
             → {"ok":true,"actions":[[v, w, j1, j2, j3, j4, gripper, buzzer, arm_speed], ...]}   (물리 단위, 부저 0/1)
학습과 같은 입력 처리 (ml/vla/data.py·features.py): 얼린 VLM 의 장면 이해 벡터 + 깊이 격자 + 상태 29개.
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

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ml" / "vla"))  # data.py, features.py, train.py (data.py 가 ml/vlm 을 붙인다)
import data  # noqa: E402
import features  # noqa: E402
import smol  # noqa: E402
import torch  # noqa: E402
import train  # noqa: E402


def rgb_image(payload):
    raw = base64.b64decode(payload["b64"])
    encoding = str(payload.get("encoding", "jpeg")).lower()
    if encoding in ("jpeg", "jpg", "png"):
        return Image.open(io.BytesIO(raw)).convert("RGB")
    array = np.frombuffer(raw, dtype=np.uint8).reshape(int(payload["height"]), int(payload["width"]), 3)
    return Image.fromarray(array[:, :, ::-1] if encoding == "bgr8" else array, "RGB")


def depth_grid(payload, size=(32, 24)):
    """16UC1 mm → data.depth_grid 와 같은 격자 (가까운 값, 0~1)."""
    raw = base64.b64decode(payload["b64"])
    width, height = int(payload["width"]), int(payload["height"])
    step = int(payload.get("step") or width * 2)
    rows = np.frombuffer(raw, dtype="<u2").reshape(height, step // 2)[:, :width]
    depth = rows.astype(np.float32) / 1000.0
    depth[depth <= 0] = 3.0
    gw, gh = size
    depth = depth[: height - height % gh, : width - width % gw].reshape(gh, height // gh, gw, width // gw).min(axis=(1, 3))
    return np.clip(depth, 0.0, 3.0).reshape(-1) / 3.0


class Handler(BaseHTTPRequestHandler):
    act = None
    model = ""
    lock = threading.Lock()

    def reply(self, status, body):
        payload = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "model": self.model})
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        if self.path != "/act":
            self.reply(404, {"ok": False, "error": "not found"})
            return
        try:
            request = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))).decode("utf-8"))
            with self.lock:
                actions = self.act(request)
            self.reply(200, {"ok": True, "actions": actions})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        sys.stderr.write("[vla server] " + fmt % args + "\n")


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--head", required=True, help="ml/vla/train.py 의 head.pt")
    parser.add_argument("--vlm", required=True, help="특징을 만든 VLM (features.py --vlm 과 같은 것)")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--threads", type=int, default=0)
    parser.add_argument("--device", default="auto", choices=["auto", "cpu", "cuda"],
                        help="VLM 특징 추출 장치 (auto: CUDA 있으면 GPU, 없으면 CPU)")
    args = parser.parse_args()
    if args.threads > 0:
        torch.set_num_threads(args.threads)
    device = args.device
    if device == "auto":
        device = "cuda" if torch.cuda.is_available() else "cpu"
    saved = torch.load(args.head, map_location="cpu", weights_only=False)
    head = train.Head(vlm_dim=saved["vlm_dim"], depth_dim=saved["depth_dim"], n_act=len(saved.get("config",{}).get("action_names",data.ACTION_NAMES)))
    head.load_state_dict(saved["state_dict"])
    head.eval()
    processor, net = smol.load(args.vlm, device=device)
    net.eval()

    def act(request):
        vlm = features.vlm_feature(processor, net, rgb_image(request["rgb"]), request["instruction"])
        depth = depth_grid(request["depth"]).astype(np.float32)
        state = data.state_vector(request["state"])
        with torch.no_grad():
            raw = head(torch.from_numpy(vlm)[None], torch.from_numpy(state)[None], torch.from_numpy(depth)[None])[0]
        out = []
        for step in raw.numpy():
            physical = data.physical_action(step)
            physical[7] = 1.0 if step[7] > 0 else 0.0  # 부저: logit > 0
            if len(physical) > 8:
                physical[8] = max(0.05, min(1.2, float(physical[8])))  # arm_speed
            out.append([round(float(x), 5) for x in physical])
        return out

    Handler.act = staticmethod(act)
    Handler.model = f"head:{args.head} vlm:{args.vlm} ({device})"
    print(f"[vla server] {Handler.model} → http://{args.host}:{args.port}/act", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
