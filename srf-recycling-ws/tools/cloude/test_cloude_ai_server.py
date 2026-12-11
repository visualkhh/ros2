#!/usr/bin/env python3
"""cloude_ai_server 자체 시험 — 키 없이, 외부 API 를 부르지 않는다.

    python3 srf-recycling-ws/tools/cloude/test_cloude_ai_server.py
"""
import json
import os
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

# 키를 비우고 제공자 주소를 닫힌 포트로 돌려 밖으로 나가지 않게 한다 (.env 는 main() 만 읽는다)
os.environ.update(ANTHROPIC_API_KEY="", OPENCODE_API_KEY="", CLAUDE_LLM_MODEL="claude-opus-5-5", CLAUDE_VLA_MODEL="claude-opus-5-5",
                  CLAUDE_VLM_MODEL="", OPENCODE_LLM_MODEL="", OPENCODE_VLM_MODEL="", OPENCODE_VLA_MODEL="",
                  ANTHROPIC_BASE_URL="http://127.0.0.1:9", OPENCODE_BASE_URL="http://127.0.0.1:9", OPENCODE_GO_BASE_URL="http://127.0.0.1:9")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cloude_ai_server  # noqa: E402
import tempfile  # noqa: E402

cloude_ai_server.USAGE_LOG = os.path.join(tempfile.mkdtemp(), "cloude_usage.jsonl")  # 실제 기록을 더럽히지 않게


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
        assert status == 200 and set(r["providers"]) == {"claude", "opencode", "opencode-go"}, r
        assert r["providers"]["claude"]["vla"] == "claude-opus-5-5" and r["providers"]["opencode"]["vla"] == "", r
        for provider in ("claude", "opencode", "opencode-go"):
            status, r = request(base, f"/{provider}")
            assert status == 200 and r["ok"] and not r["key_set"] and not r["live"], r
            assert r["models"] and "prompt" in r["request"]["llm"], r
            status, r = request(base, f"/{provider}/llm", {"prompt": "hi"})
            assert status == 401 and not r["ok"] and "_API_KEY" in r["error"], r
        status, r = request(base, "/health")  # 키가 없으면 ok false, 모델도 안 보인다
        assert status == 200 and not r["ok"] and r["models"] == {} and "키" in r["error"], r
        status, r = request(base, "/claude/claude-opus-5-5", {"prompt": "hi"})  # 모델을 경로로 못 고른다
        assert status == 404 and ".env" in r["error"], r
        status, r = request(base, "/nope")
        assert status == 404, r
        os.environ["ANTHROPIC_API_KEY"] = "test-not-a-real-key"  # 키가 있으면 닫힌 포트로 가서 502
        status, r = request(base, "/health")
        assert r["ok"] and r["models"] == {"claude": {"llm": "claude-opus-5-5", "vlm": "", "vla": "claude-opus-5-5"}}, r
        status, r = request(base, "/claude/llm", {"prompt": "hi", "model": "claude-haiku-5-5"})
        assert status == 502 and "연결 실패" in r["error"], r
        status, r = request(base, "/claude/llm", {})
        assert status == 400 and "prompt" in r["error"], r
        status, r = request(base, "/claude/vlm", {"image": "AAAA"})  # CLAUDE_VLM_MODEL 비었다
        assert status == 503 and "CLAUDE_VLM_MODEL" in r["error"], r
        # 쥘 계획 (/vla): 영상이 없으면 400, 답 JSON 은 코드 울타리가 붙어도 읽고 bbox 를 0~1000 · 작은 값 먼저로
        status, r = request(base, "/claude/vla", {"category": "can"})
        assert status == 400 and "image" in r["error"], r
        m = cloude_ai_server.plan_messages("opencode", {"image": "AAAA", "category": "can", "state": {"joints_rad": [0, 0, 0, 0, 0.01]}})
        assert m[0]["content"][0]["type"] == "image_url" and '"joints_rad":[0,0,0,0,0.01]' in m[0]["content"][1]["text"], m
        os.environ["MAX_CALLS_PER_HOUR"] = "1"  # 상한: 위에서 이미 불렀다 → 429, 제공자를 안 부른다
        status, r = request(base, "/claude/llm", {"prompt": "hi"})
        assert status == 429 and "상한" in r["error"], r
        # 호출 기록: 키 · 모델이 정해진 요청만 한 줄씩 (위 502 · 400 · 400 · 429), 키 오류 (401) · 모델 없음 (503) 은 안 센다
        for _ in range(50):  # 답을 보낸 뒤에 적는다 — 잠깐 기다린다
            lines = [json.loads(x) for x in open(cloude_ai_server.USAGE_LOG, encoding="utf-8")]
            if len(lines) >= 4:
                break
            time.sleep(0.02)
        assert [x["status"] for x in lines] == [502, 400, 400, 429], lines
        assert lines[0]["provider"] == "claude" and lines[0]["use"] == "llm" and lines[0]["model"] == "claude-opus-5-5" and "error" in lines[0], lines[0]
        status, r = request(base, "/usage")
        assert status == 200 and r["today"]["claude/llm"]["calls"] == 3 and r["today"]["claude/vla"]["calls"] == 1, r
        assert cloude_ai_server.tokens({"usage": {"input_tokens": 5, "output_tokens": 7}}) == (5, 7)
        assert cloude_ai_server.tokens({"usage": {"prompt_tokens": 2, "completion_tokens": 3}}) == (2, 3)
        c = cloude_ai_server.clip({"image": "A" * 5000, "short": "hi", "list": ["B" * 1000]})
        assert c["short"] == "hi" and "...(5000 chars)..." in c["image"] and len(c["image"]) < 300 and "...(1000 chars)..." in c["list"][0], c
        plan = cloude_ai_server.parse_plan('```json\n{"bbox": [700, 50, 400, 1200], "pose": "lying", "what": "can"}\n```')
        assert plan["bbox"] == [400.0, 50.0, 700.0, 1000.0] and plan["pose"] == "lying", plan
        assert cloude_ai_server.parse_plan('{"bbox": null, "pose": "x"}') == {"bbox": None, "pose": None}
    finally:
        server.shutdown()
    print("ok")


if __name__ == "__main__":
    main()
