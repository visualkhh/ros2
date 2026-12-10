#!/usr/bin/env python3
"""VLA sidecar (PC): 엔진 vla 노드(vla/execute)가 4 Hz 로 관측을 보내면 앞으로 8 스텝 행동을 돌려준다.

  tools/.venv/bin/python tools/vla_server.py --head artifacts/ml/vla/runs/v1/head.pt \
      --vlm artifacts/ml/vlm/runs/v1/merged
  tools/.venv/bin/python tools/vla_server.py --onnx artifacts/models/vla/v3-onnx/vla_head.onnx \
      --vlm artifacts/ml/vlm/runs/v3/merged

  GET  /            모델 선택 페이지 (artifacts/models/vla/* 폴더)
  GET  /health      {"ok":true,"model":...,"name":...,"models":[...],"vlm":...}
  GET  /models      {"ok":true,"models":[...],"name":...}
  POST /act         관측 → action chunk
  POST /model       {"name":"v3-onnx"} → 그 폴더의 VLA head로 교체 (VLM은 그대로)
"""
import argparse
import time
import base64
import io
import json
import os
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image

import server_log  # noqa: E402  (tools/server_log.py)

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ml" / "vla"))  # data.py, features.py, train.py (data.py 가 ml/vlm 을 붙인다)
import data  # noqa: E402
import features  # noqa: E402
import smol  # noqa: E402
sys.path.append(str(Path(__file__).resolve().parents[1] / "ml" / "common"))
import devices  # noqa: E402  (ml/common/devices.py)
import torch  # noqa: E402
import train  # noqa: E402

MODELS_ROOT = ROOT / "artifacts" / "models" / "vla"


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
    if width >= 320:  # 큰 depth (640x360 등) 는 반으로 — shortcut: VLA 는 212x120 depth 로 학습했다, 640x360 으로 다시 학습할 때 맞춘다
        depth, height, width = depth[::2, ::2], depth.shape[0] // 2 + depth.shape[0] % 2, depth.shape[1] // 2 + depth.shape[1] % 2
    gw, gh = size
    depth = depth[: height - height % gh, : width - width % gw].reshape(gh, height // gh, gw, width // gw).min(axis=(1, 3))
    return np.clip(depth, 0.0, 3.0).reshape(-1) / 3.0


def is_head_dir(path):
    return (Path(path) / "vla_head.onnx").exists()


def list_models():
    if not MODELS_ROOT.exists():
        return []
    return sorted(p.name for p in MODELS_ROOT.iterdir() if p.is_dir() and is_head_dir(p))


class HeadModel:
    """VLA action head 하나를 들고 있다가 /model 요청에서 교체한다. VLM은 서버 시작 시 고정."""

    def __init__(self, path, vlm_path, device, threads):
        self.vlm_path = str(Path(vlm_path).resolve()) if Path(vlm_path).exists() else str(vlm_path)
        self.device = device
        self.threads = threads
        self.lock = threading.Lock()
        self.load_lock = threading.Lock()
        self.head_onnx = None
        self.head = None
        self.label = ""
        self.name = ""
        self.load(path)

    def _load(self, path):
        path = Path(path).resolve()
        if (path.is_dir() and is_head_dir(path)) or (path.is_file() and path.suffix == ".onnx"):
            import onnxruntime as ort
            model_file = path / "vla_head.onnx" if path.is_dir() else path
            providers = devices.ort_providers(self.device)  # cuda → gpu(mps·rocm·directml) → cpu
            try:
                session = ort.InferenceSession(str(model_file), providers=providers)
            except Exception:
                session = ort.InferenceSession(str(model_file), providers=["CPUExecutionProvider"])
            return session, None, f"onnx:{model_file} ({session.get_providers()[0]})"
        saved = torch.load(path, map_location="cpu", weights_only=False)
        head = train.Head(vlm_dim=saved["vlm_dim"], depth_dim=saved["depth_dim"],
                          n_act=len(saved.get("config", {}).get("action_names", data.ACTION_NAMES)))
        head.load_state_dict(saved["state_dict"])
        head.eval()
        return None, head, f"head:{path} ({self.device})"

    def load(self, path):
        head_onnx, head, label = self._load(path)
        with self.lock:
            self.head_onnx = head_onnx
            self.head = head
            self.label = label
            self.name = str(Path(path).name if Path(path).is_dir() else Path(path).parent.name)
        print(f"[vla server] model → {self.label}", flush=True)

    def select(self, name):
        if not name or Path(name).name != name:
            raise ValueError("모델 이름이 잘못됐다")
        path = MODELS_ROOT / name
        if not path.is_dir() or not is_head_dir(path):
            raise ValueError(f"VLA ONNX 폴더가 아니다: {path}")
        meta_path = path / "vla_head.json"
        if meta_path.exists():
            meta = json.loads(meta_path.read_text())
            wanted = str(meta.get("vlm_model", ""))
            if wanted:
                have = self.vlm_path
                same = False
                try:
                    same = Path(wanted).resolve() == Path(have).resolve()
                except Exception:
                    same = wanted == have
                if not same:
                    raise ValueError(f"이 head는 다른 VLM으로 학습됐다: {wanted} (현재 {have})")
        with self.load_lock:
            head_onnx, head, label = self._load(path)
            with self.lock:
                self.head_onnx = head_onnx
                self.head = head
                self.label = label
                self.name = name
        print(f"[vla server] selected → {self.label}", flush=True)
        return label

    def act(self, vlm, state, depth):
        with self.lock:
            if self.head_onnx is not None:
                raw = self.head_onnx.run(None, {"vlm": vlm[None].astype(np.float32),
                                                "state": state[None].astype(np.float32),
                                                "depth": depth[None].astype(np.float32)})[0][0]
                out = []
                for step in raw:
                    physical = [float(x) for x in step]
                    physical[7] = 1.0 if physical[7] > 0.5 else 0.0
                    if len(physical) > 8:
                        physical[8] = max(0.05, min(1.2, physical[8]))
                    out.append([round(x, 5) for x in physical])
                return out
            with torch.no_grad():
                raw = self.head(torch.from_numpy(vlm)[None], torch.from_numpy(state)[None],
                                torch.from_numpy(depth)[None])[0]
            out = []
            for step in raw.numpy():
                physical = data.physical_action(step)
                physical[7] = 1.0 if step[7] > 0 else 0.0
                if len(physical) > 8:
                    physical[8] = max(0.05, min(1.2, float(physical[8])))
                out.append([round(float(x), 5) for x in physical])
            return out


def page():
    return """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VLA 모델 선택</title>
<style>
body{margin:0;padding:24px;background:#141a22;color:#e7edf5;font:14px/1.5 system-ui,sans-serif}
main{max-width:720px;margin:auto}h1{font-size:20px;margin:0 0 6px}.muted{color:#8fa2b8}
select,button{font:inherit;padding:8px 10px;border-radius:6px;border:1px solid #33445c;background:#1d2735;color:#e7edf5}
button{cursor:pointer;background:#2563eb;border-color:#2563eb;margin-left:8px}
pre{background:#1d2735;border:1px solid #33445c;border-radius:8px;padding:12px;overflow:auto}
.row{margin:16px 0}
</style></head><body><main>
<h1>VLA 모델 선택</h1>
<div class="muted">artifacts/models/vla 아래 ONNX head 폴더를 고른다. VLM은 서버 시작 시 고정이다.</div>
<div class="row">
  <select id="model"></select>
  <button id="apply">적용</button>
</div>
<pre id="status">불러오는 중...</pre>
<script>
const sel = document.getElementById('model');
const status = document.getElementById('status');
async function refresh() {
  const r = await fetch('/models');
  const j = await r.json();
  sel.replaceChildren(...(j.models || []).map(name => {
    const o = document.createElement('option');
    o.value = name; o.textContent = name;
    if (name === j.name) o.selected = true;
    return o;
  }));
  status.textContent = `현재: ${j.name || '-'}\\n모델: ${(j.models || []).join('\\n') || '(없음)'}`;
}
document.getElementById('apply').addEventListener('click', async () => {
  if (!sel.value) return;
  status.textContent = `적용 중: ${sel.value}`;
  const r = await fetch('/model', {method: 'POST', headers: {'Content-Type': 'application/json'},
                                  body: JSON.stringify({name: sel.value})});
  const j = await r.json();
  status.textContent = j.ok ? `적용됨: ${j.model}` : `실패: ${j.error}`;
  refresh();
});
refresh().catch(e => { status.textContent = `오류: ${e}`; });
</script>
</main></body></html>"""


class Handler(BaseHTTPRequestHandler):
    state = None
    vlm = None
    processor = None
    net = None

    def reply(self, status, body):
        payload = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(payload)

    def reply_html(self, text):
        payload = text.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "model": self.state.label, "name": self.state.name,
                             "models": list_models(), "vlm": self.state.vlm_path})
        elif self.path == "/models":
            self.reply(200, {"ok": True, "models": list_models(), "name": self.state.name})
        elif self.path in ("/", "/index.html"):
            self.reply_html(page())
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            request = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
            if self.path == "/act":
                started = time.time()
                server_log.log("vla_server", "REQUEST", path=self.path, instruction=request.get("instruction", ""),
                               state=request.get("state"), rgb=request.get("rgb"), depth=request.get("depth"),
                               model=self.state.name)
                vlm = features.vlm_feature(self.processor, self.net, rgb_image(request["rgb"]), request["instruction"])
                depth = depth_grid(request["depth"]).astype(np.float32)
                state = data.state_vector(request["state"])
                actions = self.state.act(vlm, state, depth)
                # 행동 청크 8스텝 = [v, w, j1~j4, gripper, buzzer, arm_speed] (모델 원출력, 어댑터 한계로 자르기 전)
                server_log.log("vla_server", "RESPONSE", path=self.path, actions=actions, ms=round((time.time() - started) * 1000))
                self.reply(200, {"ok": True, "actions": actions})
            elif self.path == "/model":
                name = str(request.get("name", "")).strip()
                server_log.log("vla_server", "REQUEST", path=self.path, name=name)
                label = self.state.select(name)
                server_log.log("vla_server", "RESPONSE", path=self.path, model=label, name=self.state.name)
                self.reply(200, {"ok": True, "model": label, "name": self.state.name})
            else:
                self.reply(404, {"ok": False, "error": "not found"})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            server_log.log("vla_server", "ERROR", path=self.path, error=str(error))
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        pass  # 접속 줄은 REQUEST/RESPONSE 가 대신한다


def main():
    global MODELS_ROOT
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--head", help="ml/vla/train.py 의 head.pt")
    parser.add_argument("--onnx", help="vla_head.onnx (또는 그 폴더)")
    parser.add_argument("--vlm", required=True, help="특징을 만든 VLM (features.py --vlm 과 같은 것)")
    parser.add_argument("--models-root", default=str(ROOT / "artifacts" / "models" / "vla"),
                        help="선택 가능한 VLA head 폴더 루트")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--threads", type=int, default=0)
    parser.add_argument("--device", default="auto", choices=devices.CHOICES,
                        help="VLM 특징 추출 장치 (auto: cuda → gpu(mps 등) → cpu 순서로 있는 것을 쓴다)")
    args = parser.parse_args()
    if not args.head and not args.onnx:
        parser.error("--head 또는 --onnx 하나")
    if args.threads > 0:
        torch.set_num_threads(args.threads)
    device = smol.resolve_device("auto" if args.device == "gpu" else args.device)  # torch: cuda → mps → cpu (없는 장치는 cpu 로 내려간다)
    MODELS_ROOT = Path(args.models_root).resolve()
    initial = args.onnx or args.head
    if Path(initial).is_dir():
        initial = Path(initial) / "vla_head.onnx"
    state = HeadModel(initial, args.vlm, device, args.threads)
    processor, net = smol.load(args.vlm, device=device)
    net.eval()
    Handler.state = state
    Handler.processor = processor
    Handler.net = net
    print(f"[vla server] {state.label} → http://{args.host}:{args.port}/act  "
          f"(models: http://{args.host}:{args.port}/)", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
