# tools/cloude — AI API gateway (Claude · OpenCode, :8769)

**Goal**: let the robot ask a large commercial AI, once, "what in this wrist photo should I grasp, and how".
Keys live in one place on the PC (`tools/cloude/.env`) and the robot knows only this server — so keys never leak to the robot or the repo, and the model and call volume are capped in one place.
Files: `cloude_ai_server.py` (standard library only), `test_cloude_ai_server.py` (tests that need no key and make no outside calls), `.env.example`.

## Start · stop

```bash
cp tools/cloude/.env.example tools/cloude/.env    # fill in keys and models (.env is not committed to git)
./tools/run-cloude.sh                             # :8769 (SRF_RECYCLING_WS_CLOUDE_PORT), stop ./tools/stop-cloude.sh
python3 tools/cloude/test_cloude_ai_server.py     # self-test
```

Log: `artifacts/logs/cloude_ai_server.log` (sent and received bodies, base64 truncated to its ends). Call record: `artifacts/logs/cloude_usage.jsonl` (one line per call: time · provider/use · model · status · ms · input/output tokens · calls in the last hour).

## Providers and models

| provider in the route | Goes to | Key |
|---|---|---|
| `claude` | Anthropic Messages API (`/v1/messages`) | `ANTHROPIC_API_KEY` |
| `opencode` | OpenCode Zen — OpenAI-compatible chat completions, billed to account balance | `OPENCODE_API_KEY` |
| `opencode-go` | OpenCode Go subscription (Go models only; each request carries `x-opencode-session`) | `OPENCODE_API_KEY` |

Models are set **only via `<PROVIDER>_<USE>_MODEL` in `.env`** (e.g. `CLAUDE_VLA_MODEL`, `OPENCODE_GO_VLA_MODEL`). A `model` in the request is stripped — so the robot or panel cannot switch to an expensive model.
If empty, that route returns 503. `.env.example` includes DeepSeek (`deepseek-v4-pro` · `deepseek-v4.1-flash`) as comments (image input not tested yet).
**Hourly cap** `MAX_CALLS_PER_HOUR` (default 30) — beyond it the server returns 429 and the robot picks by script.

## Routes

| Route | What it does |
|---|---|
| `GET /health` | `{"ok", "name": "cloude_ai_server", "models": {provider: {llm, vlm, vla}} (only those with keys), "stats": {requests, responses, mean_ms}, "last": last call}` — the engine's `vla_pilot` polls it every 3 s and it shows in the viz VLA panel |
| `GET /usage` | Call counts and tokens for today and the last hour (from the usage log) |
| `GET /` · `GET /<provider>` | Key presence per provider · model per use / that provider's model list · request examples |
| `POST /<provider>/llm` | `{"prompt" or "messages", "system"?, …}` → `{"ok", "model", "text", "stop_reason", "raw", "ms"}` |
| `POST /<provider>/vlm` | `{"image": base64, "media_type"?, "prompt", "system"?}` → `{"ok", "model", "text", "stop_reason", "ms"}` |
| `POST /<provider>/vla` | `{"image": base64 jpeg, "media_type", "category": can\|pet\|paper, "width", "height", "state": {…}}` → `{"ok", "model", "plan", "text", "stop_reason", "ms"}` |

The `/vla` `plan` is a single JSON object defined by the server's system prompt (`VLA_SYSTEM`):
`bbox` (0~1000) · `pose` (`standing|lying`) · `xyz` (base_link, m) · `twist` (`turn_deg` ≤15, `forward_m` ≤0.06) · `joints` (`[[q1,q2,q3,q4,grip], …]` pre-grasp → descend → close → lift) · `what` · `confidence` · `reason`.
The prompt contains the arm kinematics (URDF values) and coordinate frames; the engine fills `state` with camera intrinsics · TF · joints · the lock-on target.
The engine (`mission_manager`, policy `pick.planner.mode: claude`) steps through these joints to grasp after range and floor checks, and falls back to the scripted pick on failure.
Reasoning models think for a long time, so the server timeout is 300 s, and opencode providers are sent `reasoning_effort` (default `low`, env var `REASONING_EFFORT`).
