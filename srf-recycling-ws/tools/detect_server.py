#!/usr/bin/env python3
"""물체 검출기 서버 (PC 든 Pi 든 CPU 만으로 돈다): 엔진 vlm 노드가 영상 한 장씩 보내 bbox 를 받는다. VLM 서버와 따로 산다.

  tools/.venv/bin/python tools/detect_server.py [--host 0.0.0.0] [--port 8768]

  GET  /health   {"ok":true,"name":<검출기 폴더>}
  POST /detect   {"image_b64","encoding","width","height"} → {"ok":true,"objects":[{"category","label","bbox"(0~1000)}],"answer":"<objects JSON 글자>"}
                 (answer 는 vlm_server /query 의 detect 답과 같은 형식 — 엔진이 같은 코드로 읽는다)
검출기: artifacts/models/detector 아래 가장 최근 폴더 (SRF_RECYCLING_WS_DETECTOR_DIR 로 지정).
"""
import argparse
import json
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import server_log  # noqa: E402  (tools/server_log.py)
from detector import find_detector, image_from  # noqa: E402  (tools/detector.py)


class Handler(BaseHTTPRequestHandler):
    detector = None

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
            self.reply(200, {"ok": True, "name": self.detector.name})
        else:
            self.reply(404, {"ok": False, "error": "not found"})

    def do_POST(self):
        try:
            if self.path != "/detect":
                self.reply(404, {"ok": False, "error": "not found"})
                return
            length = int(self.headers.get("Content-Length", "0"))
            payload = json.loads(self.rfile.read(length).decode("utf-8")) if length else {}
            image = image_from(payload)
            started = time.time()
            answer = self.detector.answer(image)
            server_log.log("detect_server", "RESPONSE", size=list(image.size), n=len(json.loads(answer)), ms=round((time.time() - started) * 1000))
            self.reply(200, {"ok": True, "objects": json.loads(answer), "answer": answer})
        except Exception as error:  # noqa: BLE001 - 노드에 그대로 알린다
            server_log.log("detect_server", "ERROR", path=self.path, error=str(error))
            self.reply(400, {"ok": False, "error": str(error)})

    def log_message(self, fmt, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8768)
    args = parser.parse_args()
    Handler.detector = find_detector()
    if Handler.detector is None:
        sys.exit("검출기가 없다: artifacts/models/detector/<버전>/detector.onnx")
    print(f"[detect_server] {Handler.detector.name} http://{args.host}:{args.port}/detect", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
