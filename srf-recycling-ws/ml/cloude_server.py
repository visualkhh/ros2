#!/usr/bin/env python3
"""Claude · OpenCode API 게이트웨이. 경로 변수로 제공자를 고른다.

    GET  /                      제공자 목록
    GET  /{provider}            쓸 수 있는 모델 · 보낼 요청 형식 (provider: claude | opencode)
    POST /{provider}/{model}    그 모델로 호출 → {"ok", "text", "stop_reason", "raw"}

키는 ml/.env 에서 읽는다 (ml/.env.example 참고, .env 는 git 에 안 올린다).
    claude   → Anthropic Messages API (ANTHROPIC_API_KEY)
    opencode → OpenCode Zen 의 OpenAI 호환 chat completions (OPENCODE_API_KEY) — Zen 은 모든 텍스트 모델을 이 API 로 번역해 준다

Run on the PC:
    srf-recycling-ws/ml/.venv/bin/python srf-recycling-ws/ml/cloude_server.py --host 0.0.0.0 --port 8769
"""
import argparse
import json
import os
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))

# 키 없이도 GET 이 답하도록 둔 목록. 키가 있으면 (opencode 는 키 없이도) 실제 목록으로 바꾼다.
PROVIDERS = {
    "claude": {
        "key": "ANTHROPIC_API_KEY",
        "base": ("ANTHROPIC_BASE_URL", "https://api.anthropic.com"),
        "models": ["claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5", "claude-fable-5-2"],
    },
    "opencode": {
        "key": "OPENCODE_API_KEY",
        "base": ("OPENCODE_BASE_URL", "https://opencode.ai/inference"),
        "models": ["claude-opus-5-5", "claude-sonnet-5-5", "gpt-5.5", "gemini-3.5-flash", "kimi-k3", "glm-5.3"],
    },
}
# 거절 (stop_reason refusal) 이 나면 서버가 다른 모델로 다시 돌리는 기능을 받는 모델
FALLBACK_MODELS = {"claude-opus-5-5", "claude-opus-5", "claude-sonnet-5-5", "claude-fable-5-2", "claude-fable-5-1"}
REQUEST_EXAMPLE = {
    "prompt": "캔과 페트병을 어떻게 나눠?",
    "system": "(선택) 시스템 프롬프트",
    "max_tokens": 1024,
    "_note": "prompt 대신 messages: [{role, content}, ...] 를 줘도 된다. 그 밖의 필드는 그대로 제공자 API 로 넘어간다.",
}


def load_env(path):
    """KEY=VALUE 줄만 읽는다. 이미 있는 환경변수가 이긴다."""
    if not os.path.exists(path):
        return
    for line in open(path, encoding="utf-8"):
        line = line.strip()
        if line and not line.startswith("#") and "=" in line:
            key, value = line.split("=", 1)
            os.environ.setdefault(key.strip(), value.strip().strip('"').strip("'"))


def base_url(provider):
    name, default = PROVIDERS[provider]["base"]
    return os.environ.get(name, default).rstrip("/")


def headers(provider, key):
    if provider == "claude":
        h = {"x-api-key": key, "anthropic-version": "2026-10-21"}
    else:
        h = {"Authorization": f"Bearer {key}"} if key else {}
    return {"Content-Type": "application/json", "Accept": "application/json", **h}


def call(url, hdrs, payload=None, timeout=120.0):
    data = None if payload is None else json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=hdrs, method="GET" if data is None else "POST")
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read())


def list_models(provider):
    """(models, live, error). 실제 목록을 못 받으면 PROVIDERS 의 기본 목록."""
    key = os.environ.get(PROVIDERS[provider]["key"], "")
    if provider == "claude" and not key:
        return PROVIDERS[provider]["models"], False, "ANTHROPIC_API_KEY 없음 — 기본 목록"
    url = base_url(provider) + ("/v1/models?limit=1000" if provider == "claude" else "/v1/models")
    try:
        return [m["id"] for m in call(url, headers(provider, key), timeout=5.0).get("data", [])], True, ""
    except Exception as error:  # noqa: BLE001 - 목록은 못 받아도 기본 목록으로 답한다
        return PROVIDERS[provider]["models"], False, f"모델 목록 못 받음 ({error}) — 기본 목록"


def chat(provider, model, payload, key, timeout):
    """payload(prompt|messages, system, ...) → (text, stop_reason, raw)."""
    body = dict(payload)
    prompt, system = body.pop("prompt", None), body.pop("system", None)
    messages = body.get("messages") or [{"role": "user", "content": prompt}]
    if not messages[0].get("content"):
        raise ValueError("prompt 또는 messages 가 필요하다")
    hdrs = headers(provider, key)
    body["model"] = model
    if provider == "claude":
        body["messages"] = messages
        body.setdefault("max_tokens", 16000)
        if system:
            body["system"] = system
        if model in FALLBACK_MODELS and "fallbacks" not in body:
            body["fallbacks"] = "default"
            hdrs["anthropic-beta"] = "server-side-fallback-2026-07-01"
        raw = call(base_url(provider) + "/v1/messages", hdrs, body, timeout)
        text = "".join(b.get("text", "") for b in raw.get("content", []) if b.get("type") == "text")
        return text, raw.get("stop_reason"), raw
    body["messages"] = ([{"role": "system", "content": system}] if system else []) + messages
    raw = call(base_url(provider) + "/openai/v1/chat/completions", hdrs, body, timeout)
    choice = (raw.get("choices") or [{}])[0]
    return (choice.get("message") or {}).get("content") or "", choice.get("finish_reason"), raw


class Handler(BaseHTTPRequestHandler):
    timeout_s = 120.0

    def _reply(self, status, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _route(self):
        parts = self.path.split("?", 1)[0].strip("/").split("/", 1)
        provider, model = parts[0], (parts[1] if len(parts) > 1 else "")
        if provider and provider not in PROVIDERS:
            self._reply(404, {"ok": False, "error": f"모르는 제공자: {provider} ({' | '.join(PROVIDERS)})"})
            return None
        return provider, model

    def do_GET(self):
        route = self._route()
        if route is None:
            return
        provider, model = route
        if not provider:
            self._reply(200, {"ok": True, "providers": list(PROVIDERS)})
        elif model:
            self._reply(405, {"ok": False, "error": f"POST /{provider}/{model} 로 보낸다 (형식은 GET /{provider})"})
        else:
            models, live, error = list_models(provider)
            self._reply(200, {"ok": True, "provider": provider, "key_set": bool(os.environ.get(PROVIDERS[provider]["key"])),
                              "live": live, "note": error, "models": models,
                              "endpoint": f"POST /{provider}/{{model}}", "request": REQUEST_EXAMPLE,
                              "response": {"ok": True, "text": "...", "stop_reason": "...", "raw": "제공자 원본 응답"}})

    def do_POST(self):
        route = self._route()
        if route is None:
            return
        provider, model = route
        if not model:
            self._reply(404, {"ok": False, "error": f"POST /{provider}/{{model}} 로 보낸다 (모델 목록은 GET /{provider})"})
            return
        key_name = PROVIDERS[provider]["key"]
        key = os.environ.get(key_name, "")
        if not key:
            self._reply(401, {"ok": False, "error": f"{key_name} 가 없다 — ml/.env 에 넣는다 (ml/.env.example 참고)"})
            return
        try:
            payload = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
            if not isinstance(payload, dict):
                raise ValueError("body 는 JSON object 여야 한다")
            text, stop_reason, raw = chat(provider, model, payload, key, self.timeout_s)
        except urllib.error.HTTPError as error:  # 제공자 오류는 상태 코드 그대로
            self._reply(error.code, {"ok": False, "error": error.read().decode("utf-8", "replace")})
            return
        except (urllib.error.URLError, TimeoutError) as error:
            self._reply(502, {"ok": False, "error": f"{provider} 연결 실패: {error}"})
            return
        except Exception as error:  # noqa: BLE001
            self._reply(400, {"ok": False, "error": f"bad request: {error}"})
            return
        self._reply(200, {"ok": True, "provider": provider, "model": model, "text": text,
                          "stop_reason": stop_reason, "raw": raw})

    def log_message(self, fmt, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8769)
    parser.add_argument("--timeout", type=float, default=120.0)
    parser.add_argument("--env", default=os.path.join(HERE, ".env"))
    args = parser.parse_args()
    load_env(args.env)
    Handler.timeout_s = max(1.0, args.timeout)
    for name, p in PROVIDERS.items():
        print(f"[cloude_server] {name}: key={'있음' if os.environ.get(p['key']) else '없음'} base={base_url(name)}", flush=True)
    print(f"[cloude_server] ready http://{args.host}:{args.port}/", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
