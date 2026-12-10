#!/usr/bin/env python3
"""물체 검출기 + AprilTag 서버 (PC 든 Pi 든 CPU 만으로 돈다): 엔진 recycler 노드가 영상 한 장씩 보내 bbox 를 받는다. VLM 서버와 따로 산다.

  tools/.venv/bin/python tools/detect_server.py [--host 0.0.0.0] [--port 8768]

  GET  /            모델 목록 페이지 (artifacts/models/detector/* 폴더 · 설명)
  GET  /health      {"ok":true,"models":[이름...],"loaded":[올라와 있는 것]}
  GET  /models      {"ok":true,"models":[{"name","description","format","input":[w,h],"classes","metrics","source","updated","loaded"}]}
                    description 은 그 폴더 classes.json 의 "description" (없으면 형식 · 입력 · 클래스 수로 만든다)
  POST /detect/<모델>  multipart/form-data: info(JSON {"encoding","width","height","meta"(선택 — 그대로 돌려준다)}) + image(원본 바이트). 옛 JSON {"image_b64",…} 도 받는다
                    → {"ok":true,"model","objects":[{"category","label","bbox"(0~1000)}],"tags":[{"id","center"(0~1000),"bbox"(0~1000)}],"answer":"<objects JSON 글자>"}
                    depth (선택): 부분 "depth" (16 비트 PNG, mm) + info color_camera · depth_camera · color_from_depth (· depth_aligned · camera_pose) →
                    서버가 depth 를 color 에 맞춰 물체마다 "depth3d" (3D 중심 · 크기 · 고친 윤곽 …, tools/depth3d.py). 스펙이 모자라면 400
                    모델은 늘 부르는 쪽이 고른다 (기본 모델 없음 — 경로 없는 /detect 는 400). 처음 부를 때 올려 두고 계속 들고 있다.
                    tags = AprilTag tag36h11 (회수통 안쪽 뒷벽: 30 can · 31 pet · 32 paper). 엔진 recycler 가 회수통 종류를 확인한다.
장치: --device auto|cuda|gpu|mps|cpu (cuda → gpu → cpu 폴백)
"""
import argparse
import base64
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
from urllib.parse import unquote

import depth3d  # noqa: E402  (tools/depth3d.py)
import server_log  # noqa: E402  (tools/server_log.py)
import numpy as np
from pupil_apriltags import Detector as TagDetector

from detector import MODELS_ROOT, Detector, devices, image_from, list_models, model_info  # noqa: E402  (tools/detector.py; devices = ml/common/devices.py)

PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>detect_server</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>body{font:14px system-ui;margin:24px;background:#0b0f15;color:#cdd6e4}select,button{font:inherit;padding:6px 10px;background:#121821;color:#e8eef8;border:1px solid #263041;border-radius:6px}
td{padding:4px 10px;border-bottom:1px solid #263041}.muted{color:#8493a8}</style></head><body><main>
<h2>detect_server · 물체 검출기</h2><div class="muted">artifacts/models/detector 아래 모델. 부르는 쪽이 POST /detect/&lt;모델&gt; 로 고른다 (기본 모델 없음).</div>
<table id="t"></table><div id="s" class="muted"></div>
<script>
const t=document.getElementById('t'),s=document.getElementById('s');
const td=(x)=>{const c=document.createElement('td');c.textContent=x;return c};
async function refresh(){const r=await (await fetch('/models')).json();t.replaceChildren(...r.models.map(m=>{const tr=document.createElement('tr');tr.append(td(m.name),td(m.description),td(Object.entries(m.metrics).map(([k,v])=>k+' '+v).join(' · ')),td(m.updated),td(m.loaded?'올라와 있음':''));return tr}))}
refresh().catch(e=>{s.textContent='오류: '+e});
</script></main></body></html>"""


class Model:
    """부르는 쪽이 고른 검출기들을 이름마다 하나씩 올려 들고 있다 (처음 부를 때 올린다)."""

    def __init__(self, device):
        self.device = device
        self.lock = threading.Lock()
        self.loaded = {}

    def get(self, name):
        """이름의 검출기 (없으면 올려 둔다). 이름은 폴더 목록 안의 것만 — 경로로 쓰이니 밖에서 온 값을 그대로 믿지 않는다."""
        with self.lock:
            if name not in self.loaded:
                if name not in list_models():
                    raise ValueError(f"검출기 없음: {name} (있는 것: {', '.join(list_models()) or '없음'})")
                self.loaded[name] = Detector(MODELS_ROOT / name, device=self.device)
            return self.loaded[name]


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
            self.reply(200, {"ok": True, "models": list_models(), "loaded": sorted(self.state.loaded)})
        elif self.path == "/models":
            self.reply(200, {"ok": True, "models": [dict(model_info(n), loaded=n in self.state.loaded) for n in list_models()]})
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
            raw_image = raw_depth = None
            content_type = self.headers.get("Content-Type", "")
            if content_type.startswith("multipart/form-data"):  # 영상은 바이트 그대로 (info = JSON: encoding·width·height·meta)
                parts = {p.get_param("name", header="content-disposition"): p.get_payload(decode=True)
                         for p in BytesParser(policy=default).parsebytes(b"Content-Type: " + content_type.encode() + b"\r\n\r\n" + body).iter_parts()}
                payload = json.loads(parts["info"].decode("utf-8"))
                raw_image = parts["image"]
                raw_depth = parts.get("depth")
            else:
                payload = json.loads(body.decode("utf-8")) if body else {}
                raw_depth = base64.b64decode(payload["depth_b64"]) if payload.get("depth_b64") else None
            if not self.path.startswith("/detect/"):
                self.reply(404 if self.path != "/detect" else 400,
                           {"ok": False, "error": "모델을 경로로 고른다: POST /detect/<모델> (목록: GET /models)" if self.path == "/detect" else "not found"})
                return
            detector = self.state.get(unquote(self.path[len("/detect/"):]))
            image = image_from(payload, raw_image)
            started = time.time()
            answer = detector.answer(image)
            objects = json.loads(answer)
            depth_ms = None
            if raw_depth:
                depth_started = time.time()
                depth3d.annotate(objects, *depth3d.prepare(payload, raw_depth, image.size, objects))
                depth_ms = round((time.time() - depth_started) * 1000, 1)
            tags = read_tags(image, payload.get("hfov_deg"), payload.get("tag_size"))
            server_log.log("detect_server", "RESPONSE", model=detector.name, size=list(image.size), n=len(objects), tags=[t["id"] for t in tags],
                           ms=round((time.time() - started) * 1000), depth_ms=depth_ms)
            self.reply(200, {"ok": True, "model": detector.name, "objects": objects, "tags": tags, "answer": answer, "meta": payload.get("meta")})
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
    args = parser.parse_args()
    Handler.state = Model(args.device)
    print(f"[detect_server] 모델 {', '.join(list_models()) or '없음'} — POST http://{args.host}:{args.port}/detect/<모델>", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
