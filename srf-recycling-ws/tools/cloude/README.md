# tools/cloude — AI API 게이트웨이 (Claude · OpenCode, :8769)

**목표**: 로봇이 "이 손목 사진에서 무엇을 어떻게 쥘까"를 큰 상용 AI 에 한 번 물어볼 수 있게 한다.
키는 PC 한 곳(`tools/cloude/.env`)에만 두고, 로봇은 이 서버만 안다 — 그래서 키가 로봇·저장소로 새지 않고, 모델·호출 횟수도 한 곳에서 막는다.
파일: `cloude_ai_server.py` (표준 라이브러리만), `test_cloude_ai_server.py` (키 없이, 밖으로 안 나가는 시험), `.env.example`.

## 켜기 · 끄기

```bash
cp tools/cloude/.env.example tools/cloude/.env    # 키 · 모델을 넣는다 (.env 는 git 에 안 올라간다)
./tools/run-cloude.sh                             # :8769 (SRF_RECYCLING_WS_CLOUDE_PORT), 정지 ./tools/stop-cloude.sh
python3 tools/cloude/test_cloude_ai_server.py     # 자체 시험
```

로그: `artifacts/logs/cloude_ai_server.log` (보낸·받은 본문, base64 는 앞뒤만), 호출 기록: `artifacts/logs/cloude_usage.jsonl` (한 줄 = 한 번: 시각 · 제공자/쓰임새 · 모델 · 상태 · ms · 입력/출력 토큰 · 최근 1 시간 호출 수).

## 제공자와 모델

| 경로의 provider | 어디로 | 키 |
|---|---|---|
| `claude` | Anthropic Messages API (`/v1/messages`) | `ANTHROPIC_API_KEY` |
| `opencode` | OpenCode Zen — OpenAI 호환 chat completions, 계정 잔액 과금 | `OPENCODE_API_KEY` |
| `opencode-go` | OpenCode Go 구독 (Go 모델만, 요청마다 `x-opencode-session` 을 붙인다) | `OPENCODE_API_KEY` |

모델은 **`.env` 의 `<PROVIDER>_<쓰임새>_MODEL` 로만** 정한다 (예: `CLAUDE_VLA_MODEL`, `OPENCODE_GO_VLA_MODEL`). 요청에 `model` 을 넣어도 지운다 — 로봇·패널이 비싼 모델로 바꾸지 못하게.
비어 있으면 그 경로는 503. `.env.example` 에는 DeepSeek (`deepseek-v4-pro` · `deepseek-v4.1-flash`) 가 주석으로 들어 있다 (영상 입력은 아직 시험 안 함).
**시간당 상한** `MAX_CALLS_PER_HOUR` (기본 30) — 넘으면 429 를 내고 로봇은 스크립트로 집는다.

## 경로

| 경로 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "name": "cloude_ai_server", "models": {provider: {llm, vlm, vla}} (키 있는 것만), "stats": {requests, responses, mean_ms}, "last": 마지막 호출}` — 엔진 `vla_pilot` 이 3 s 마다 보고 viz VLA 패널에 보인다 |
| `GET /usage` | 오늘 · 최근 1 시간 호출 수와 토큰 (usage 로그에서) |
| `GET /` · `GET /<provider>` | 제공자별 키 유무 · 쓰임새별 모델 / 그 제공자의 모델 목록 · 요청 예시 |
| `POST /<provider>/llm` | `{"prompt" 또는 "messages", "system"?, …}` → `{"ok", "model", "text", "stop_reason", "raw", "ms"}` |
| `POST /<provider>/vlm` | `{"image": base64, "media_type"?, "prompt", "system"?}` → `{"ok", "model", "text", "stop_reason", "ms"}` |
| `POST /<provider>/vla` | `{"image": base64 jpeg, "media_type", "category": can\|pet\|paper, "width", "height", "state": {…}}` → `{"ok", "model", "plan", "text", "stop_reason", "ms"}` |

`/vla` 의 `plan` 은 서버의 시스템 프롬프트(`VLA_SYSTEM`)가 정한 JSON 하나다:
`bbox` (0~1000) · `pose` (`standing|lying`) · `xyz` (base_link, m) · `twist` (`turn_deg` ≤15, `forward_m` ≤0.06) · `joints` (`[[q1,q2,q3,q4,grip], …]` 쥐기 전 → 내려가기 → 닫기 → 들기) · `what` · `confidence` · `reason`.
프롬프트에는 팔 기구학(URDF 값)과 좌표계가 들어 있고, `state` 에는 엔진이 카메라 내부값·TF·관절·lock on 대상을 넣는다.
엔진(`mission_manager`, 정책 `pick.planner.mode: claude`)은 범위·바닥 검사 뒤 이 관절을 밟아 쥐고, 못 쥐면 스크립트 집기로 돌아간다.
추론 모델은 오래 생각하므로 서버 제한 시간은 300 s, opencode 계열에는 `reasoning_effort` (기본 `low`, 환경변수 `REASONING_EFFORT`) 를 보낸다.
