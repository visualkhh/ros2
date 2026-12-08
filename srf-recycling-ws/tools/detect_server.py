#!/usr/bin/env python3
"""물체 검출기 + AprilTag 서버 (PC 든 Pi 든 CPU 만으로 돈다): 엔진 recycler 노드가 영상 한 장씩 보내 bbox 를 받는다. VLM 서버와 따로 산다.

  tools/.venv/bin/python tools/detect_server.py [--host 0.0.0.0] [--port 8768]

  GET  /            모델 선택 페이지 (artifacts/models/detector/* 폴더 목록)
  GET  /health      {"ok":true,"model":...,"name":...,"models":[...]}
  GET  /models      {"ok":true,"models":[...],"name":...}
  POST /detect      multipart/form-data: info(JSON {"encoding","width","height","meta"(선택 — 그대로 돌려준다)}) + image(원본 바이트). 옛 JSON {"image_b64",…} 도 받는다 → {"ok":true,"objects":[{"category","label","bbox"(0~1000)}],
                    "tags":[{"id","center"(0~1000),"bbox"(0~1000)}],"answer":"<objects JSON 글자>"}
                    tags = AprilTag tag36h11 (회수통 안쪽 뒷벽: 30 can · 31 pet · 32 paper). 엔진 recycler 가 회수통 종류를 확인한다.
  POST /model       {"name":"v11"} → 그 폴더의 검출기로 교체 (vlm_server·vla_server 와 같은 방식)
검출기: artifacts/models/detector 아래 가장 최근 폴더 (SRF_RECYCLING_WS_DETECTOR_DIR 로 지정). 장치: --device auto|cuda|gpu|mps|cpu (cuda → gpu → cpu 폴백)
"""
import argparse
import json
import math
from email.parser import BytesParser
from email.policy import default
import os
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import server_log  # noqa: E402  (tools/server_log.py)
import numpy as np
from pupil_apriltags import Detector as TagDetector

from detector import MODELS_ROOT, Detector, devices, find_detector, image_from, list_models  # noqa: E402  (tools/detector.py; devices = ml/common/devices.py)

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>detect_server</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font:14px system-ui;margin:24px;background:#0b0f15;color:#cdd6e4}select,button{font:inherit;padding:6px 10px;background:#121821;color:#e8eef8;border:1px solid #263041;border-radius:6px}
button{cursor:pointer;background:#2563eb;border-color:#2563eb;margin-left:8px}.muted{color:#8493a8}</style></head><body><main>
<h2>detect_server · 물체 검출기</h2><div class="muted">artifacts/models/detector 아래 ONNX 폴더를 고른다.</div><p>
<select id="m"></select><button id="b">교체</button></p><div id="s" class="muted"></div>
<script>
const m=document.getElementById('m'),s=document.getElementById('s');
async function refresh(){const r=await (await fetch('/models')).json();m.replaceChildren(...r.models.map(n=>{const o=document.createElement('option');o.value=o.textContent=n;return o}));if(r.name)m.value=r.name;s.textContent='현재: '+(r.name||'-')}
document.getElementById('b').onclick=async()=>{s.textContent='교체 중…';const r=await (await fetch('/model',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({name:m.value})})).json();s.textContent=r.ok?'교체됨: '+r.name:'실패: '+r.error;refresh()};
refresh().catch(e=>{s.textContent='오류: '+e});
</script></main></body></html>"""


class Model:
    """검출기 하나를 들고 있다가 /model 요청에서 원자적으로 교체한다 (vlm_server 의 VlmModel 과 같은 역할)."""

    def __init__(self, detector):
        self.detector = detector
        self.lock = threading.Lock()

    @property
    def name(self):
        return self.detector.name

    def select(self, name):
        folder = MODELS_ROOT / name
        if not (folder / "detector.onnx").exists():
            raise ValueError(f"검출기 없음: {name} (있는 것: {', '.join(list_models()) or '없음'})")
        new = Detector(folder, device=self.detector.device)  # 로드가 실패하면 지금 것을 그대로 쓴다
        with self.lock:
            self.detector = new
        return new.name


TAGS = TagDetector(families="tag36h11")
TAGS_LOCK = threading.Lock()  # pupil_apriltags 검출기는 스레드 안전하지 않다


def read_tags(image, hfov_deg=None, tag_size=None):
    """RGB PIL 이미지 → [{"id","center","bbox","pose"?}] (bbox 는 0~1000, 검출기 bbox 와 같은 좌표).
    hfov_deg·tag_size (검은 테두리 한 변, m) 를 받으면 pose 도 낸다: t = 카메라 광학 좌표(+z 앞) 의 태그 가운데 (m),
    n = 태그 면의 법선 (카메라 쪽을 향한다) — 정면으로 마주 보는지·어느 쪽에서 보는지를 알 수 있다."""
    gray = np.asarray(image.convert("L"))
    h, w = gray.shape
    params = None
    if hfov_deg and tag_size:
        fx = (w / 2.0) / math.tan(math.radians(float(hfov_deg)) / 2.0)
        params = (fx, fx, w / 2.0, h / 2.0)
    with TAGS_LOCK:
        found = TAGS.detect(gray, estimate_tag_pose=params is not None, camera_params=params, tag_size=float(tag_size) if params else None)
    out = []
    for tag in found:
        xs, ys = tag.corners[:, 0], tag.corners[:, 1]
        item = {"id": int(tag.tag_id),
                "center": [round(float(tag.center[0]) * 1000 / w), round(float(tag.center[1]) * 1000 / h)],
                "bbox": [round(float(xs.min()) * 1000 / w), round(float(ys.min()) * 1000 / h),
                         round(float(xs.max()) * 1000 / w), round(float(ys.max()) * 1000 / h)]}
        if params is not None and tag.pose_t is not None:
            t = np.asarray(tag.pose_t, dtype=float).reshape(3)
            n = np.asarray(tag.pose_R, dtype=float)[:, 2]
            if float(n @ t) > 0.0:  # 카메라 쪽을 향하게
                n = -n
            item["pose"] = {"t": [round(float(v), 4) for v in t], "n": [round(float(v), 4) for v in n]}
        out.append(item)
    return out


class Handler(BaseHTTPRequestHandler):
    # HTTP/1.1 = keep-alive: 로봇이 연결을 이어 써서 장마다 TCP 연결을 다시 맺지 않는다 (WiFi 왕복 ~120 ms × 몇 번이 한 장 ~0.5 s 였다). 모든 답에 Content-Length 가 있다
    protocol_version = "HTTP/1.1"
    state = None  # Model

    def reply(self, status, body):
        data = json.dumps(body, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        if self.path == "/health":
            d = self.state.detector
            self.reply(200, {"ok": True, "model": f"{d.name} ({d.provider})", "name": d.name, "models": list_models()})
        elif self.path == "/models":
            self.reply(200, {"ok": True, "models": list_models(), "name": self.state.name})
        elif self.path in ("/", "/index.html"):
            data = PAGE.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length else b""
            raw_image = None
            content_type = self.headers.get("Content-Type", "")
            if content_type.startswith("multipart/form-data"):  # 영상은 바이트 그대로 (info = JSON: encoding·width·height·meta)
                parts = {p.get_param("name", header="content-disposition"): p.get_payload(decode=True)
                         for p in BytesParser(policy=default).parsebytes(b"Content-Type: " + content_type.encode() + b"\r\n\r\n" + body).iter_parts()}
                payload = json.loads(parts["info"].decode("utf-8"))
                raw_image = parts["image"]
            else:
                payload = json.loads(body.decode("utf-8")) if body else {}
            if self.path == "/model":
                name = str(payload.get("name", "")).strip()
                server_log.log("detect_server", "REQUEST", path=self.path, name=name)
                chosen = self.state.select(name)
                server_log.log("detect_server", "RESPONSE", path=self.path, name=chosen)
                self.reply(200, {"ok": True, "model": chosen, "name": chosen})
                return
            if self.path != "/detect":
                self.reply(404, {"ok": False, "error": "not found"})
                return
            image = image_from(payload, raw_image)
            started = time.time()
            answer = self.state.detector.answer(image)
            tags = read_tags(image, payload.get("hfov_deg"), payload.get("tag_size"))
            server_log.log("detect_server", "RESPONSE", size=list(image.size), n=len(json.loads(answer)), tags=[t["id"] for t in tags],
                           ms=round((time.time() - started) * 1000))
            self.reply(200, {"ok": True, "objects": json.loads(answer), "tags": tags, "answer": answer, "meta": payload.get("meta")})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            server_log.log("detect_server", "ERROR", path=self.path, error=str(error))
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8768)
    parser.add_argument("--device", default=os.environ.get("SRF_RECYCLING_WS_AI_DEVICE", "auto"), choices=devices.CHOICES,
                        help="추론 장치 (auto: cuda → gpu(mps 등) → cpu 순서로 있는 것을 쓴다)")
    parser.add_argument("--onnx", help="시작할 검출기: detector.onnx 가 든 폴더 (또는 그 detector.onnx). 없으면 artifacts/models/detector 의 가장 최근 폴더")
    args = parser.parse_args()
    if args.onnx:  # VLM·VLA 서버와 같은 --onnx. find_detector 가 읽는 환경변수로 넘긴다
        path = Path(args.onnx).resolve()
        os.environ["SRF_RECYCLING_WS_DETECTOR_DIR"] = str(path.parent if path.is_file() else path)
    detector = find_detector(device=args.device)
    if detector is None:
        sys.exit("검출기가 없다: artifacts/models/detector/<버전>/detector.onnx")
    Handler.state = Model(detector)
    print(f"[detect_server] {detector.name} ({detector.provider}) http://{args.host}:{args.port}/detect", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
