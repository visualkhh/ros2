#!/usr/bin/env python3
"""Claude · OpenCode API 게이트웨이. 경로 변수로 제공자를 고른다.

    GET  /                      제공자 목록
    GET  /{provider}            쓸 수 있는 모델 · 보낼 요청 형식 (provider: claude | opencode)
    POST /{provider}/{model}    그 모델로 호출 → {"ok", "text", "stop_reason", "raw"}
    GET  /health                쥘 곳 모델 (.env VLA_MODEL) · 키가 있나 — 로봇 vla_pilot 이 3 s 마다 본다
    POST /vla                   손목 카메라 영상 한 장 → 어디를 · 어떻게 쥘지 (모델은 .env VLA_MODEL 로만 정한다, 부르는 쪽이 못 바꾼다) {"ok", "plan": {"bbox" [x0,y0,x1,y1] 0~1000, "pose" standing|lying,
                                  "what", "confidence", "reason"}, "ms"} — 엔진이 bbox 를 depth 로 3D 로 바꿔 스크립트 집기로 쥔다 (사용자 2026-12-11)
                                  본문: {"image": base64, "media_type": "image/jpeg", "category": "can|pet|paper", "width", "height"}

키 · VLA_MODEL ("<provider>/<model>") 은 tools/cloude/.env 에서 읽는다 (tools/cloude/.env.example 참고, .env 는 git 에 안 올린다).
    claude   → Anthropic Messages API (ANTHROPIC_API_KEY)
    opencode → OpenCode Zen 의 OpenAI 호환 chat completions (OPENCODE_API_KEY) — Zen 은 모든 텍스트 모델을 이 API 로 번역해 준다

Run on the PC:
    srf-recycling-ws/tools/.venv/bin/python srf-recycling-ws/tools/cloude/cloude_ai_server.py --host 0.0.0.0 --port 8769
"""
import argparse
import json
import os
import re
import time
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


VLA_SYSTEM = (
    "You are the grasp planner of a small recycling robot (TurtleBot3 + OpenMANIPULATOR-X, 4-DOF arm, no wrist roll). "
    "The image is from the wrist RealSense camera looking down at the floor in front of the robot. "
    "The robot's own two black gripper fingers may appear at the bottom of the image: they are never the target. "
    "Find the single recyclable item the robot should pick now (prefer the given category, else the closest item to the image bottom center). "
    "Answer with ONE JSON object only, no prose, no code fence: "
    '{"bbox": [x0, y0, x1, y1], "pose": "standing" | "lying", "what": "<short name>", "confidence": 0.0-1.0, "reason": "<one short sentence>"} '
    "bbox is the tight box around the item in image coordinates normalized to 0-1000 (x right, y down). "
    "pose: standing = upright (can/bottle on its base, box on its end), lying = on its side. "
    'If no item is visible, answer {"bbox": null, "pose": null, "what": "none", "confidence": 0.0, "reason": "..."}.'
)


def vla_model():
    """.env VLA_MODEL ("<provider>/<model>", 기본 claude/claude-opus-5-5) → (provider, model, error)."""
    provider, _, model = os.environ.get("VLA_MODEL", "claude/claude-opus-5-5").strip().partition("/")
    if provider not in PROVIDERS or not model:
        return provider, model, f"VLA_MODEL 은 <provider>/<model> ({' | '.join(PROVIDERS)}) — tools/cloude/.env"
    if not os.environ.get(PROVIDERS[provider]["key"]):
        return provider, model, f"키 없음 — tools/cloude/.env 에 {PROVIDERS[provider]['key']}"
    return provider, model, ""


def plan_messages(provider, payload):
    """엔진 본문 (image base64 · category) → 제공자 형식 messages."""
    image, media = payload.get("image") or "", payload.get("media_type") or "image/jpeg"
    if not image:
        raise ValueError("image (base64) 가 없다")
    text = f"Target category: {payload.get('category') or 'any'}. Image {payload.get('width', '?')}x{payload.get('height', '?')}."
    if provider == "claude":
        content = [{"type": "image", "source": {"type": "base64", "media_type": media, "data": image}}, {"type": "text", "text": text}]
    else:
        content = [{"type": "image_url", "image_url": {"url": f"data:{media};base64,{image}"}}, {"type": "text", "text": text}]
    return [{"role": "user", "content": content}]


def parse_plan(text):
    """모델 답 (JSON 하나, 코드 울타리가 붙어도) → plan dict. bbox 는 0~1000 네 수로 맞춘다."""
    m = re.search(r"\{.*\}", text or "", re.S)
    if not m:
        raise ValueError(f"답에 JSON 이 없다: {text[:200]!r}")
    plan = json.loads(m.group(0))
    box = plan.get("bbox")
    if box is not None:
        if not (isinstance(box, list) and len(box) == 4):
            raise ValueError(f"bbox 는 네 수: {box!r}")
        x0, y0, x1, y1 = (max(0.0, min(1000.0, float(v))) for v in box)
        plan["bbox"] = [min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)]
    if plan.get("pose") not in ("standing", "lying", None):
        plan["pose"] = None
    return plan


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
        if self.path.rstrip("/") == "/health":  # 로봇 vla_pilot 이 3 s 마다 본다 (밖으로 안 나간다)
            provider, model, error = vla_model()
            body = {"ok": not error, "name": "cloude_ai_server", "model": f"{provider}/{model}"}
            if error:
                body["error"] = error
            self._reply(200, body)
            return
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
        vla = self.path.rstrip("/") == "/vla"
        if vla:  # 쥘 곳: 모델은 .env VLA_MODEL
            provider, model, error = vla_model()
            if error:
                self._reply(401 if "키" in error else 500, {"ok": False, "error": error})
                return
        else:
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
            self._reply(401, {"ok": False, "error": f"{key_name} 가 없다 — tools/cloude/.env 에 넣는다 (tools/cloude/.env.example 참고)"})
            return
        try:
            payload = json.loads(self.rfile.read(int(self.headers.get("Content-Length", "0"))) or b"{}")
            if not isinstance(payload, dict):
                raise ValueError("body 는 JSON object 여야 한다")
            if vla:  # 쥘 계획: 영상 한 장 → plan (raw 는 영상이 없어 작다)
                t0 = time.perf_counter()
                body = {"messages": plan_messages(provider, payload), "system": VLA_SYSTEM, "max_tokens": 1024}
                text, stop_reason, raw = chat(provider, model, body, key, self.timeout_s)
                plan = parse_plan(text)
                self._reply(200, {"ok": True, "provider": provider, "model": model, "plan": plan, "text": text,
                                  "stop_reason": stop_reason, "ms": round((time.perf_counter() - t0) * 1000)})
                return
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
        print(f"[cloude_ai_server] {name}: key={'있음' if os.environ.get(p['key']) else '없음'} base={base_url(name)}", flush=True)
    print(f"[cloude_ai_server] ready http://{args.host}:{args.port}/", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
