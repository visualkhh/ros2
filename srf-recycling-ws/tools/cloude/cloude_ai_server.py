#!/usr/bin/env python3
"""Claude · OpenCode API 게이트웨이. 경로로 제공자 · 쓰임새를 고르고, 모델은 tools/cloude/.env 로만 정한다 (부르는 쪽이 못 바꾼다, 사용자 2026-12-11).

    GET  /                      제공자마다 키가 있나 · 쓰임새별 모델
    GET  /health                로봇 vla_pilot 이 3 s 마다 본다 — models: {provider: {llm, vlm, vla}} (키 있는 제공자만)
    GET  /usage                 오늘 · 최근 1 시간 호출 수 · 입력/출력 토큰 (artifacts/logs/cloude_usage.jsonl — 호출마다 한 줄)
    GET  /{provider}            그 제공자가 쓸 수 있는 모델 목록 · 쓰임새별 모델 · 보낼 형식 (provider: claude | opencode)
    POST /{provider}/llm        글 → 글. 본문 {"prompt" 또는 "messages", "system"?, ...} → {"ok", "model", "text", "stop_reason", "raw"}
    POST /{provider}/vlm        영상 + 글 → 글. 본문 {"image": base64, "media_type"?, "prompt", "system"?} → {"ok", "model", "text", "stop_reason"}
    POST /{provider}/vla        손목 카메라 영상 한 장 → 어디를 · 어떻게 쥘지 {"ok", "model", "plan": {"bbox" [x0,y0,x1,y1] 0~1000, "pose" standing|lying,
                                  "what", "confidence", "reason"}, "ms"} — 엔진이 bbox 를 depth 로 3D 로 바꿔 스크립트 집기로 쥔다
                                  본문: {"image": base64, "media_type": "image/jpeg", "category": "can|pet|paper", "width", "height"}

tools/cloude/.env (tools/cloude/.env.example 참고, git 에 안 올린다):
    키      ANTHROPIC_API_KEY (claude → Anthropic Messages API) · OPENCODE_API_KEY (opencode → OpenCode Zen 의 OpenAI 호환 chat completions)
    모델    <PROVIDER>_<쓰임새>_MODEL — CLAUDE_LLM_MODEL · CLAUDE_VLM_MODEL · CLAUDE_VLA_MODEL · OPENCODE_LLM_MODEL · OPENCODE_VLM_MODEL · OPENCODE_VLA_MODEL

Run on the PC: ./tools/run-cloude.sh (정지 ./tools/stop-cloude.sh) — 로그 artifacts/logs/cloude_ai_server.log, 호출 기록 artifacts/logs/cloude_usage.jsonl
"""
import argparse
import json
import os
import re
import sys
import threading
import time
import urllib.error
import urllib.request
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
import server_log  # noqa: E402  (tools/server_log.py — 다른 AI 서버와 같은 한 줄 형식, stderr → artifacts/logs/cloude_ai_server.log)

# 호출 기록 (사용자 2026-12-11: 얼마나 부르고 얼마나 받았나 볼 수 있게) — 한 줄 JSON, 제공자를 부른 요청 · 상한에 걸린 요청 모두
USAGE_LOG = os.path.join(os.path.dirname(os.path.dirname(HERE)), "artifacts", "logs", "cloude_usage.jsonl")


def usage_summary():
    """usage 로그 → 오늘 · 최근 1 시간: 호출 수 · 입력/출력 토큰 (제공자/쓰임새별)."""
    today, out = time.strftime("%Y-%m-%d"), {"ok": True, "log": USAGE_LOG, "today": {}, "last_hour": {}}
    hour_ago = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(time.time() - 3600))
    try:
        lines = open(USAGE_LOG, encoding="utf-8").read().splitlines()
    except OSError:
        lines = []
    for line in lines:
        try:
            e = json.loads(line)
        except ValueError:
            continue
        for span, ok in (("today", e.get("at", "").startswith(today)), ("last_hour", e.get("at", "") >= hour_ago)):
            if ok:
                s = out[span].setdefault(f"{e.get('provider')}/{e.get('use')}", {"calls": 0, "ok": 0, "in_tokens": 0, "out_tokens": 0})
                s["calls"] += 1
                s["ok"] += e.get("status") == 200
                s["in_tokens"] += e.get("in_tokens") or 0
                s["out_tokens"] += e.get("out_tokens") or 0
    return out


def tokens(raw):
    """제공자 답의 usage → (입력, 출력) 토큰 (모르면 None)."""
    usage = (raw or {}).get("usage") or {}
    return usage.get("input_tokens", usage.get("prompt_tokens")), usage.get("output_tokens", usage.get("completion_tokens"))


# 서버를 켠 뒤 호출 통계 · 마지막 호출 — /health 에 싣는다 (로봇 vla_pilot 이 3 s 마다 보고 viz VLA 패널에 보인다, 사용자 2026-12-11)
STATS = {"requests": 0, "responses": 0, "mean_ms": 0.0}
LAST = {}


def record(entry, text=""):
    """호출 한 번을 usage 로그 (jsonl) 와 서버 로그 (stderr) 에 남긴다. 키 · 영상은 안 남긴다. text: 받은 답 (패널 표시용, 메모리에만)."""
    server_log.log("cloude_ai_server", "CALL", **entry)
    with CALLS_LOCK:
        STATS["requests"] += 1
        if entry.get("status") == 200:
            STATS["responses"] += 1
            STATS["mean_ms"] += (entry["ms"] - STATS["mean_ms"]) / STATS["responses"]
        LAST.clear()
        LAST.update(entry, at=time.time() * 1000, text=text[:4000])
    try:
        os.makedirs(os.path.dirname(USAGE_LOG), exist_ok=True)
        with CALLS_LOCK, open(USAGE_LOG, "a", encoding="utf-8") as f:
            f.write(json.dumps(entry, ensure_ascii=False, separators=(",", ":")) + "\n")
    except OSError as error:
        server_log.log("cloude_ai_server", "ERROR", error=f"usage 로그: {error}")

# 키 없이도 GET 이 답하도록 둔 목록. 키가 있으면 (opencode 는 키 없이도) 실제 목록으로 바꾼다.
PROVIDERS = {
    "claude": {
        "key": "ANTHROPIC_API_KEY",
        "base": ("ANTHROPIC_BASE_URL", "https://api.anthropic.com"),
        "models": ["claude-opus-5-5", "claude-sonnet-5-5", "claude-haiku-5-5", "claude-fable-5-2"],
    },
    "opencode-go": {  # OpenCode Go 구독 — 잔액이 아니라 구독으로 (Go 모델만, 사용자 2026-12-11: opencode 는 잔액 과금이라 402)
        "key": "OPENCODE_API_KEY",
        "base": ("OPENCODE_GO_BASE_URL", "https://opencode.ai/inference/go"),
        "chat": "/v1/chat/completions",
        "list": "/v1/models",
        "models": ["muse-spark-1.3-contributor", "glm-5.3", "kimi-k3", "qwen3.8-max"],  # 목록을 못 받을 때만 (2026-12-11 Go 목록에서)
    },
    "opencode": {  # OpenCode API (Zen) — 계정 잔액에서 과금
        "key": "OPENCODE_API_KEY",
        "chat": "/openai/v1/chat/completions",
        "list": "/v1/models",
        "base": ("OPENCODE_BASE_URL", "https://opencode.ai/inference"),
        "models": ["muse-spark-1.3", "claude-opus-5-5", "claude-sonnet-5-5", "gpt-5.5", "gemini-3.5-flash", "kimi-k3", "glm-5.3"],
    },
}
# 거절 (stop_reason refusal) 이 나면 서버가 다른 모델로 다시 돌리는 기능을 받는 모델
FALLBACK_MODELS = {"claude-opus-5-5", "claude-opus-5", "claude-sonnet-5-5", "claude-fable-5-2", "claude-fable-5-1"}
CALLS = []  # 최근 제공자 호출 시각 (time.monotonic) — 시간당 상한 (.env MAX_CALLS_PER_HOUR, 기본 30, 사용자 2026-12-11: API 호출이 마구 나가면 안 된다)
CALLS_LOCK = threading.Lock()


def take_call():
    """상한 안이면 한 번 쓰고 ""; 넘으면 왜 (부르지 않는다)."""
    limit = int(os.environ.get("MAX_CALLS_PER_HOUR", "30") or 30)
    with CALLS_LOCK:
        now = time.monotonic()
        CALLS[:] = [t for t in CALLS if now - t < 3600.0]
        if len(CALLS) >= limit:
            return f"시간당 호출 상한 {limit} 번을 넘었다 (MAX_CALLS_PER_HOUR, {round(3600 - (now - CALLS[0]))} s 뒤 풀린다)"
        CALLS.append(now)
        return ""


USES = ("llm", "vlm", "vla")  # 쓰임새 — 모델은 .env <PROVIDER>_<USE>_MODEL
REQUEST_EXAMPLE = {
    "llm": {"prompt": "캔과 페트병을 어떻게 나눠?", "system": "(선택) 시스템 프롬프트", "max_tokens": 1024,
            "_note": "prompt 대신 messages: [{role, content}, ...] 를 줘도 된다. 그 밖의 필드는 그대로 제공자 API 로 넘어간다."},
    "vlm": {"image": "<base64>", "media_type": "image/jpeg", "prompt": "이 사진에 무엇이 있어?", "system": "(선택)"},
    "vla": {"image": "<base64 jpeg>", "media_type": "image/jpeg", "category": "can", "width": 640, "height": 360},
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
    # User-Agent: 파이썬 기본 (Python-urllib) 은 OpenCode Zen 앞 Cloudflare 가 막는다 (Error 1010, 2026-12-11)
    return {"Content-Type": "application/json", "Accept": "application/json", "User-Agent": "cloude-ai-server/1.0", **h}


def clip(value, keep=160):
    """로그용: 긴 문자열 (base64 영상 등) 은 앞 · 뒤만 남기고 가운데를 ...(N chars)... 로. dict · list 는 안까지."""
    if isinstance(value, str):  # 글 (프롬프트 · 상태 JSON) 은 다 남긴다 — 줄이는 것은 빈칸 없는 덩어리 (base64) 만 (사용자 2026-12-11: 기본정보가 안 보였다)
        return value if len(value) <= 2 * keep + 40 or (" " in value and len(value) < 20000) else f"{value[:keep]}...({len(value)} chars)...{value[-keep // 2:]}"
    if isinstance(value, dict):
        return {k: clip(v, keep) for k, v in value.items()}
    if isinstance(value, list):
        return [clip(v, keep) for v in value]
    return value


def call(url, hdrs, payload=None, timeout=120.0):
    """제공자 API 호출. POST 는 보낸 본문 · 받은 본문을 서버 로그에 남긴다 (긴 문자열은 clip, 헤더 (키) 는 안 남긴다)."""
    data = None if payload is None else json.dumps(payload, ensure_ascii=False).encode("utf-8")
    req = urllib.request.Request(url, data=data, headers=hdrs, method="GET" if data is None else "POST")
    if data is not None:
        server_log.log("cloude_ai_server", "PROVIDER_REQUEST", url=url, bytes=len(data), body=clip(payload))
    t0 = time.perf_counter()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = json.loads(resp.read())
    except urllib.error.HTTPError as error:  # 본문을 여기서 읽어 로그에 남기고, 부른 쪽도 쓰게 붙여 둔다
        error.srf_body = error.read().decode("utf-8", "replace")
        if data is not None:
            server_log.log("cloude_ai_server", "PROVIDER_ERROR", url=url, status=error.code, ms=round((time.perf_counter() - t0) * 1000), body=clip(error.srf_body, 400))
        raise
    except (urllib.error.URLError, TimeoutError) as error:
        if data is not None:
            server_log.log("cloude_ai_server", "PROVIDER_ERROR", url=url, ms=round((time.perf_counter() - t0) * 1000), error=str(error))
        raise
    if data is not None:
        server_log.log("cloude_ai_server", "PROVIDER_RESPONSE", url=url, ms=round((time.perf_counter() - t0) * 1000), body=clip(raw, 2000))
    return raw


def list_models(provider):
    """(models, live, error). 실제 목록을 못 받으면 PROVIDERS 의 기본 목록."""
    key = os.environ.get(PROVIDERS[provider]["key"], "")
    if provider == "claude" and not key:
        return PROVIDERS[provider]["models"], False, "ANTHROPIC_API_KEY 없음 — 기본 목록"
    url = base_url(provider) + ("/v1/models?limit=1000" if provider == "claude" else PROVIDERS[provider]["list"])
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
    if provider == "opencode-go":  # Go 는 대화마다 세션 id 를 요구한다 (없으면 400 MissingSessionID) — 한 번 부르는 것이 한 대화
        hdrs["x-opencode-session"] = str(body.pop("session", None) or uuid.uuid4())
    raw = call(base_url(provider) + PROVIDERS[provider]["chat"], hdrs, body, timeout)
    choice = (raw.get("choices") or [{}])[0]
    return (choice.get("message") or {}).get("content") or "", choice.get("finish_reason"), raw


VLA_SYSTEM = (
    "You control the grasp of a small recycling robot: TurtleBot3 Waffle Pi base + OpenMANIPULATOR-X 4-DOF arm (no wrist roll). "
    "You get ONE wrist RealSense D435 color image and the robot state (JSON, all at the image time; state.camera says which camera, its field of view and pose). You answer ONCE with everything the robot needs; it will not ask again.\n"
    "Frames: base_link x forward, y left, z up (m). Camera optical frame: x right, y down, z forward. state.camera gives base_from_camera "
    "(translation + quaternion xyzw) and pinhole fx fy cx cy in image pixels, so pixel -> ray -> base_link is computable. state.floor_z is the floor height in base_link.\n"
    "Arm kinematics (exact, from the URDF). Let ry(x, z, t) = (x*cos t + z*sin t, -x*sin t + z*cos t). In the arm plane (r forward from the joint1 axis, z up): "
    "upper arm = ry(0.024, 0.128, q2); forearm = ry(0.124, 0, q2+q3); pitch p = q2+q3+q4; gripper tip = upper + forearm + ry(0.126, 0, p). "
    "In base_link: tip.x = -0.080 + r*cos(q1), tip.y = r*sin(q1), tip.z = 0.1775 + floor_z + z. "
    "q1 = 0 points straight forward (+ = left). +q2 leans the arm forward, +q3 bends the elbow down, +q4 pitches the gripper down; p is the gripper pitch below horizontal "
    "(lying items: p ~ 1.05 rad from the side-top; standing items: p ~ 1.54 rad from above). Limits: state.arm.joint_limits_rad. "
    "Gripper value = finger position: state.arm.gripper_open (open, 6.5 cm span) / state.arm.gripper_closed (closed). "
    "state.arm.named_poses_rad are poses tuned by hand on this robot (good references). state.joints_rad and state.gripper_tip are the current arm.\n"
    "The robot's own two black gripper fingers may appear at the image bottom: never the target. Pick the item at state.lockon_target (pixel_0_1000 / base_link) "
    "if it is visible, else the item of the given category closest to the image bottom center.\n"
    "Answer with ONE JSON object only, no prose, no code fence:\n"
    '{"bbox": [x0, y0, x1, y1], "pose": "standing" | "lying", "xyz": [x, y, z], "twist": {"turn_deg": 0.0, "forward_m": 0.0}, '
    '"joints": [[q1, q2, q3, q4, grip], ...], "what": "<short name>", "confidence": 0.0-1.0, "reason": "<one short sentence>"}\n'
    "bbox: tight box around the item, image coords normalized 0-1000 (x right, y down). xyz: item center in base_link (m) before the twist. "
    "twist runs first: turn in place about the base_link origin (+ = left), then straight forward (m, negative = back). Keep |turn_deg| <= 15 and |forward_m| <= 0.06; "
    "use 0 when the item is already reachable. joints run next, in order, for the body AFTER the twist: "
    "1) pre-grasp 4-6 cm above/behind the grasp point, gripper open; 2) descend to the grasp point (lying: item center height; standing: ~4 cm below its top), open; "
    "3) same arm joints, gripper closed; 4) lift ~5 cm, closed. The gripper tip must stay above floor_z + 0.008 at every step. "
    'If no item is visible, answer {"bbox": null, "pose": null, "xyz": null, "twist": null, "joints": [], "what": "none", "confidence": 0.0, "reason": "..."}.'
)


def env_model(provider, use):
    """.env <PROVIDER>_<USE>_MODEL → 모델 이름 ("" = 안 정했다). opencode-go → OPENCODE_GO_VLA_MODEL."""
    return os.environ.get(f"{provider.upper().replace('-', '_')}_{use.upper()}_MODEL", "").strip()


def configured(provider):
    """{"key_set", "llm", "vlm", "vla"} — 그 제공자에 .env 로 정한 것."""
    return {"key_set": bool(os.environ.get(PROVIDERS[provider]["key"])), **{use: env_model(provider, use) for use in USES}}


def image_messages(provider, image, media, text):
    """영상 한 장 + 글 → 제공자 형식 messages (claude: image 블록, opencode: image_url data URL)."""
    if not image:
        raise ValueError("image (base64) 가 없다")
    if provider == "claude":
        content = [{"type": "image", "source": {"type": "base64", "media_type": media, "data": image}}, {"type": "text", "text": text}]
    else:
        content = [{"type": "image_url", "image_url": {"url": f"data:{media};base64,{image}"}}, {"type": "text", "text": text}]
    return [{"role": "user", "content": content}]


def plan_messages(provider, payload):
    """엔진 본문 (image base64 · category · state) → 제공자 형식 messages. state (TF · 관절 · 카메라 · lock on 대상) 는 글로 붙인다."""
    text = f"Target category: {payload.get('category') or 'any'}. Image {payload.get('width', '?')}x{payload.get('height', '?')}."
    if isinstance(payload.get("state"), dict):
        text += "\nRobot state (JSON):\n" + json.dumps(payload["state"], ensure_ascii=False, separators=(",", ":"))
    return image_messages(provider, payload.get("image") or "", payload.get("media_type") or "image/jpeg", text)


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
    timeout_s = 300.0

    def _reply(self, status, obj):
        self._status, self._error = status, obj.get("error", "") if isinstance(obj, dict) else ""
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def _route(self):
        parts = self.path.split("?", 1)[0].strip("/").split("/", 1)
        provider, use = parts[0], (parts[1] if len(parts) > 1 else "")
        if provider and provider not in PROVIDERS:
            self._reply(404, {"ok": False, "error": f"모르는 제공자: {provider} ({' | '.join(PROVIDERS)})"})
            return None
        return provider, use

    def do_GET(self):
        if self.path.rstrip("/") == "/health":  # 로봇 vla_pilot 이 3 s 마다 본다 (밖으로 안 나간다)
            models = {p: {use: c[use] for use in USES} for p in PROVIDERS if (c := configured(p))["key_set"]}
            body = {"ok": any(any(m.values()) for m in models.values()), "name": "cloude_ai_server", "models": models}
            with CALLS_LOCK:
                body["stats"], body["last"] = dict(STATS), dict(LAST)
            if not body["ok"]:
                body["error"] = "키 · 모델 없음 — tools/cloude/.env (ANTHROPIC_API_KEY · CLAUDE_VLA_MODEL …)"
            self._reply(200, body)
            return
        if self.path.rstrip("/") == "/usage":  # 오늘 · 최근 1 시간 호출 수와 토큰 (usage 로그에서)
            self._reply(200, usage_summary())
            return
        route = self._route()
        if route is None:
            return
        provider, use = route
        if not provider:
            self._reply(200, {"ok": True, "providers": {p: configured(p) for p in PROVIDERS}})
        elif use:
            self._reply(405, {"ok": False, "error": f"POST /{provider}/{use} 로 보낸다 (형식은 GET /{provider})"})
        else:
            models, live, error = list_models(provider)
            self._reply(200, {"ok": True, "provider": provider, **configured(provider), "live": live, "note": error, "models": models,
                              "endpoints": {use: f"POST /{provider}/{use}" for use in USES}, "request": REQUEST_EXAMPLE})

    def do_POST(self):
        self._status, self._error, self._call, self._raw, self._text = 0, "", None, None, ""
        t0 = time.perf_counter()
        try:
            self._post()
        finally:
            if self._call:  # 제공자 · 쓰임새 · 모델까지 정해진 요청만 (경로 · 키 · 모델 오류는 안 센다)
                tin, tout = tokens(self._raw)
                with CALLS_LOCK:
                    hour = len(CALLS)
                record({"at": time.strftime("%Y-%m-%d %H:%M:%S"), **self._call, "status": self._status, "ms": round((time.perf_counter() - t0) * 1000),
                        "in_tokens": tin, "out_tokens": tout, "reply_chars": len(self._text or ""), "calls_last_hour": hour,
                        **({"error": str(self._error)[:300]} if self._error else {})}, self._text or "")

    def _post(self):
        route = self._route()
        if route is None:
            return
        provider, use = route
        if use not in USES:
            self._reply(404, {"ok": False, "error": f"POST /{provider or '{provider}'}/{{{' | '.join(USES)}}} 로 보낸다 — 모델은 tools/cloude/.env 로 정한다"})
            return
        key_name = PROVIDERS[provider]["key"]
        key = os.environ.get(key_name, "")
        if not key:
            self._reply(401, {"ok": False, "error": f"{key_name} 가 없다 — tools/cloude/.env 에 넣는다 (tools/cloude/.env.example 참고)"})
            return
        model = env_model(provider, use)
        if not model:
            self._reply(503, {"ok": False, "error": f"{provider.upper().replace('-', '_')}_{use.upper()}_MODEL 이 없다 — tools/cloude/.env 에 정한다"})
            return
        length = int(self.headers.get("Content-Length", "0"))
        self._call = {"provider": provider, "use": use, "model": model, "request_bytes": length}
        try:
            payload = json.loads(self.rfile.read(length) or b"{}")
            if not isinstance(payload, dict):
                raise ValueError("body 는 JSON object 여야 한다")
            payload.pop("model", None)  # 모델은 .env 로만
            if over := take_call():
                self._reply(429, {"ok": False, "error": over})
                return
            t0 = time.perf_counter()
            if use == "vla":  # 쥘 계획: 영상 한 장 → plan (raw 는 영상이 없어 작다)
                body = {"messages": plan_messages(provider, payload), "system": VLA_SYSTEM, "max_tokens": 32000}
                if provider != "claude":  # 추론 모델 (muse-spark) 은 생각에 토큰을 먼저 쓴다 — 8000 을 생각에 다 쓰고 답이 비었다 (72 s, 2026-12-11) → 생각을 짧게
                    body["reasoning_effort"] = os.environ.get("REASONING_EFFORT", "low")
                text, stop_reason, raw = chat(provider, model, body, key, self.timeout_s)
                self._raw, self._text = raw, text
                self._reply(200, {"ok": True, "provider": provider, "model": model, "plan": parse_plan(text), "text": text,
                                  "stop_reason": stop_reason, "ms": round((time.perf_counter() - t0) * 1000)})
                return
            if use == "vlm":  # 영상 + 글 → 글
                body = {"messages": image_messages(provider, payload.get("image") or "", payload.get("media_type") or "image/jpeg",
                                                   payload.get("prompt") or "Describe this image."),
                        "system": payload.get("system"), "max_tokens": payload.get("max_tokens", 2048)}
                text, stop_reason, raw = chat(provider, model, body, key, self.timeout_s)
                self._raw, self._text = raw, text
                self._reply(200, {"ok": True, "provider": provider, "model": model, "text": text, "stop_reason": stop_reason,
                                  "ms": round((time.perf_counter() - t0) * 1000)})
                return
            text, stop_reason, raw = chat(provider, model, payload, key, self.timeout_s)
            self._raw, self._text = raw, text
        except urllib.error.HTTPError as error:  # 제공자 오류는 상태 코드 그대로
            self._reply(error.code, {"ok": False, "error": getattr(error, "srf_body", None) or error.read().decode("utf-8", "replace")})
            return
        except (urllib.error.URLError, TimeoutError) as error:
            self._reply(502, {"ok": False, "error": f"{provider} 연결 실패: {error}"})
            return
        except Exception as error:  # noqa: BLE001
            self._reply(400, {"ok": False, "error": f"bad request: {error}"})
            return
        self._reply(200, {"ok": True, "provider": provider, "model": model, "text": text,
                          "stop_reason": stop_reason, "raw": raw, "ms": round((time.perf_counter() - t0) * 1000)})

    def log_message(self, fmt, *args):
        pass


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8769)
    parser.add_argument("--timeout", type=float, default=300.0)  # 추론 모델은 1분 넘게 생각한다
    parser.add_argument("--env", default=os.path.join(HERE, ".env"))
    args = parser.parse_args()
    load_env(args.env)
    Handler.timeout_s = max(1.0, args.timeout)
    for name, p in PROVIDERS.items():
        c = configured(name)
        print(f"[cloude_ai_server] {name}: key={'있음' if c['key_set'] else '없음'} " + " ".join(f"{u}={c[u] or '-'}" for u in USES) + f" base={base_url(name)}", flush=True)
    print(f"[cloude_ai_server] ready http://{args.host}:{args.port}/ — 호출 기록 {USAGE_LOG}", flush=True)
    ThreadingHTTPServer((args.host, args.port), Handler).serve_forever()


if __name__ == "__main__":
    main()
