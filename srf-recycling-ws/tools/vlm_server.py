#!/usr/bin/env python3
"""VLM sidecar (PC): 엔진 vlm 노드(vlm/step·vlm/detect)가 HTTP 로 묻는다.

  tools/.venv/bin/python tools/vlm_server.py --onnx artifacts/models/vlm/v3-onnx
  tools/.venv/bin/python tools/vlm_server.py --model artifacts/ml/vlm/runs/v1/merged

  GET  /            모델 선택 페이지 (artifacts/models/vlm/* 폴더 목록)
  GET  /health      {"ok":true,"model":...,"name":...,"models":[...]}
  GET  /models      {"ok":true,"models":[...],"name":...}
  POST /query       {"image_b64","encoding","width","height","question"} → {"ok":true,"answer":...}
                    "List every object you can see ..." (detect) 질문은 작은 검출기(ml/detector, artifacts/models/detector/*)가 답한다 —
                    VLM 이 글자로 내는 bbox 는 IoU 가 낮아서. 검출기가 없으면(또는 SRF_RECYCLING_WS_DETECTOR=0) VLM 이 답한다.
  POST /model       {"name":"v3-onnx"} → 그 폴더의 ONNX로 교체
"""
import argparse
import os
import time
import json
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np
from PIL import Image

import server_log  # noqa: E402  (tools/server_log.py)
from detector import Detector, find_detector, image_from  # noqa: E402,F401  (tools/detector.py)

ROOT = Path(__file__).resolve().parents[1]
sys.path.append(str(ROOT / "ml" / "vlm"))  # smol.py, export_onnx.py
import smol  # noqa: E402
sys.path.append(str(ROOT / "ml" / "common"))
import devices  # noqa: E402  (ml/common/devices.py)

MODELS_ROOT = ROOT / "artifacts" / "models" / "vlm"


def is_detect_question(question):
    return "List every object you can see" in question


def is_onnx(path):
    return (Path(path) / "decoder_model_merged.onnx").exists()


def list_models():
    if not MODELS_ROOT.exists():
        return []
    return sorted(p.name for p in MODELS_ROOT.iterdir() if p.is_dir() and is_onnx(p))


def name_of(path):
    """models-root 안의 항목(링크 포함)과 같은 폴더면 그 이름, 아니면 폴더 이름. 선택 목록과 현재 모델 이름이 어긋나지 않게."""
    path = Path(path).resolve()
    if MODELS_ROOT.exists():
        for entry in MODELS_ROOT.iterdir():
            if entry.is_dir() and entry.resolve() == path:
                return entry.name
    return path.name


class VlmModel:
    """모델 하나를 들고 있다가 /model 요청에서 원자적으로 교체한다."""

    def __init__(self, path, device, threads):
        self.device = device
        self.threads = threads
        self.lock = threading.Lock()       # answer 교체/호출
        self.load_lock = threading.Lock()  # 동시에 두 모델을 로드하지 않는다
        self.answer = None
        self.label = ""
        self.path = Path(path).resolve()
        self.name = name_of(self.path)
        self.load(self.path)

    def _load(self, path):
        path = Path(path).resolve()
        if is_onnx(path):
            from export_onnx import OnnxVlm
            vlm = OnnxVlm(path, threads=self.threads, device=self.device)
            return (lambda image, question: vlm.generate(image, question)), f"onnx:{path} ({self.device})"
        import torch
        if self.threads > 0:
            torch.set_num_threads(self.threads)
        processor, net = smol.load(str(path), device=self.device)
        net.eval()
        return (lambda image, question: smol.generate(processor, net, image, question)), f"torch:{path} ({self.device})"

    def load(self, path):
        answer, label = self._load(path)
        with self.lock:
            self.answer = answer
            self.label = label
            self.path = Path(path).resolve()
            self.name = name_of(self.path)
        print(f"[vlm serve] model → {self.label}", flush=True)

    def select(self, name):
        if not name or Path(name).name != name:
            raise ValueError("모델 이름이 잘못됐다")
        path = MODELS_ROOT / name
        if not path.is_dir() or not is_onnx(path):
            raise ValueError(f"ONNX 모델 폴더가 아니다: {path}")
        with self.load_lock:
            answer, label = self._load(path)
            with self.lock:
                self.answer = answer
                self.label = label
                self.path = path.resolve()
                self.name = name
        print(f"[vlm serve] selected → {self.label}", flush=True)
        return label

    def generate(self, image, question):
        with self.lock:
            if self.answer is None:
                raise RuntimeError("모델이 없다")
            return self.answer(image, question)


def page():
    return """<!doctype html><html lang="ko"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>VLM 모델 선택</title>
<style>
body{margin:0;padding:24px;background:#141a22;color:#e7edf5;font:14px/1.5 system-ui,sans-serif}
main{max-width:720px;margin:auto}h1{font-size:20px;margin:0 0 6px}.muted{color:#8fa2b8}
select,button{font:inherit;padding:8px 10px;border-radius:6px;border:1px solid #33445c;background:#1d2735;color:#e7edf5}
button{cursor:pointer;background:#2563eb;border-color:#2563eb;margin-left:8px}
pre{background:#1d2735;border:1px solid #33445c;border-radius:8px;padding:12px;overflow:auto}
.row{margin:16px 0}
</style></head><body><main>
<h1>VLM 모델 선택</h1>
<div class="muted">artifacts/models/vlm 아래 ONNX 폴더를 고른다.</div>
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
    detector = None

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def reply_html(self, text):
        data = text.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, {"ok": True, "model": self.state.label, "name": self.state.name,
                             "models": list_models()})
        elif self.path == "/models":
            self.reply(200, {"ok": True, "models": list_models(), "name": self.state.name})
        elif self.path in ("/", "/index.html"):
            self.reply_html(page())
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
            if self.path == "/query":
                question = str(payload.get("question", "")).strip() or "What do you see?"
                image = image_from(payload)
                started = time.time()
                server_log.log("vlm_server", "REQUEST", path=self.path, question=question,
                               image={"size": list(image.size), "encoding": payload.get("encoding")}, model=self.state.name)
                if self.detector is not None and is_detect_question(question):
                    text = self.detector.answer(image)
                else:
                    text = self.state.generate(image, question)
                server_log.log("vlm_server", "RESPONSE", path=self.path, answer=text, ms=round((time.time() - started) * 1000),
                               by=self.detector.name if self.detector is not None and is_detect_question(question) else self.state.name)
                self.reply(200, {"ok": True, "answer": text})
            elif self.path == "/model":
                name = str(payload.get("name", "")).strip()
                server_log.log("vlm_server", "REQUEST", path=self.path, name=name)
                label = self.state.select(name)
                server_log.log("vlm_server", "RESPONSE", path=self.path, model=label, name=self.state.name)
                self.reply(200, {"ok": True, "model": label, "name": self.state.name})
            else:
                self.reply(404, {"ok": False, "error": "not found"})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            server_log.log("vlm_server", "ERROR", path=self.path, error=str(error))
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        pass  # 접속 줄은 REQUEST/RESPONSE 가 대신한다 (health 확인이 몇 초마다 와서 로그만 흐린다)


def main():
    global MODELS_ROOT
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--model", help="torch 모델 (train.py 의 RUN/merged 또는 HF 이름)")
    group.add_argument("--onnx", help="export_onnx.py 결과 폴더")
    parser.add_argument("--models-root", default=str(ROOT / "artifacts" / "models" / "vlm"),
                        help="선택 가능한 ONNX 모델 폴더 루트")
    parser.add_argument("--device", default="auto", choices=devices.CHOICES,
                        help="torch/ONNX 추론 장치 (auto: cuda → gpu(mps 등) → cpu 순서로 있는 것을 쓴다)")
    parser.add_argument("--host", default="0.0.0.0")  # 로봇(Pi)이 LAN 으로 붙는다
    parser.add_argument("--port", type=int, default=8766)
    parser.add_argument("--threads", type=int, default=0)
    args = parser.parse_args()

    MODELS_ROOT = Path(args.models_root).resolve()
    device = args.device
    try:
        device = smol.resolve_device("auto" if device == "gpu" else device)  # torch: cuda → mps → cpu (없는 장치는 cpu 로 내려간다)
    except Exception:  # torch 가 없다: ONNX 만 쓴다 (장치는 onnxruntime 제공자가 고른다)
        device = "cpu" if device == "auto" else device
    state = VlmModel(args.onnx or args.model, device=device, threads=args.threads)
    Handler.state = state
    Handler.detector = find_detector()
    print(f"[vlm serve] detector → {Handler.detector.name if Handler.detector else '없음 (VLM 이 detect 에도 답한다)'}", flush=True)
    print(f"[vlm serve] {state.label} → http://{args.host}:{args.port}/query  "
          f"(models: http://{args.host}:{args.port}/)", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
