#!/usr/bin/env python3
"""cloude_ai_server 자체 시험 — 키 없이, 외부 API 를 부르지 않는다.

    python3 srf-recycling-ws/tools/cloude/test_cloude_ai_server.py
"""
import json
import os
import sys
import threading
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

# 키를 비우고 제공자 주소를 닫힌 포트로 돌려 밖으로 나가지 않게 한다 (.env 는 main() 만 읽는다)
os.environ.update(ANTHROPIC_API_KEY="", OPENCODE_API_KEY="",
                  ANTHROPIC_BASE_URL="http://127.0.0.1:9", OPENCODE_BASE_URL="http://127.0.0.1:9")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cloude_ai_server  # noqa: E402


def request(base, path, body=None):
    data = None if body is None else json.dumps(body).encode()
    try:
        with urllib.request.urlopen(urllib.request.Request(base + path, data=data), timeout=10) as r:
            return r.status, json.loads(r.read())
    except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read())


def main():
    server = ThreadingHTTPServer(("127.0.0.1", 0), cloude_ai_server.Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        status, r = request(base, "/")
        assert status == 200 and r["providers"] == ["claude", "opencode"], r
        for provider in ("claude", "opencode"):
            status, r = request(base, f"/{provider}")
            assert status == 200 and r["ok"] and not r["key_set"] and not r["live"], r
            assert r["models"] and "prompt" in r["request"], r
            status, r = request(base, f"/{provider}/claude-opus-5-5", {"prompt": "hi"})
            assert status == 401 and not r["ok"] and "_API_KEY" in r["error"], r
        status, r = request(base, "/health")  # 키가 없으면 ok false, 모델은 .env VLA_MODEL (기본 claude/claude-opus-5-5)
        assert status == 200 and not r["ok"] and r["model"] == "claude/claude-opus-5-5" and "키" in r["error"], r
        status, r = request(base, "/vla", {"image": "AAAA"})
        assert status == 401 and "키" in r["error"], r
        status, r = request(base, "/nope")
        assert status == 404, r
        os.environ["ANTHROPIC_API_KEY"] = "test-not-a-real-key"  # 키가 있으면 닫힌 포트로 가서 502
        status, r = request(base, "/claude/claude-opus-5-5", {"prompt": "hi"})
        assert status == 502 and "연결 실패" in r["error"], r
        status, r = request(base, "/claude/claude-opus-5-5", {})
        assert status == 400 and "prompt" in r["error"], r
        # 쥘 계획 (/vla): 영상이 없으면 400, 답 JSON 은 코드 울타리가 붙어도 읽고 bbox 를 0~1000 · 작은 값 먼저로
        status, r = request(base, "/vla", {"category": "can"})
        assert status == 400 and "image" in r["error"], r
        plan = cloude_ai_server.parse_plan('```json\n{"bbox": [700, 50, 400, 1200], "pose": "lying", "what": "can"}\n```')
        assert plan["bbox"] == [400.0, 50.0, 700.0, 1000.0] and plan["pose"] == "lying", plan
        assert cloude_ai_server.parse_plan('{"bbox": null, "pose": "x"}') == {"bbox": None, "pose": None}
    finally:
        server.shutdown()
    print("ok")


if __name__ == "__main__":
    main()
