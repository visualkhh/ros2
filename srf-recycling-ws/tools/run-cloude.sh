#!/usr/bin/env bash
# AI API 게이트웨이 (Claude · OpenCode, :8769 POST /<provider>/<llm|vlm|vla>) 를 띄운다 → tools/cloude/cloude_ai_server.py. 정지: ./tools/stop-cloude.sh
#   키 · 모델 · 시간당 상한은 tools/cloude/.env (tools/cloude/.env.example 참고)
#   로그 artifacts/logs/cloude_ai_server.log · 호출 기록 artifacts/logs/cloude_usage.jsonl (한 줄 = 한 번) · 합계 curl -s http://127.0.0.1:8769/usage
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$here/.venv/bin/python}"
[ -x "$python" ] || python="$(command -v python3)"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
port="${SRF_RECYCLING_WS_CLOUDE_PORT:-8769}"
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1 || curl -sS --max-time 2 "http://127.0.0.1:$port/health" 2>/dev/null | grep -q cloude_ai_server; }
if health; then
  echo "[cloude] 이미 실행 중 (:$port)"
else
  echo "[cloude] 시작 (:$port, log=$log_dir/cloude_ai_server.log)"
  nohup "$python" "$here/cloude/cloude_ai_server.py" --host "$bind" --port "$port" >>"$log_dir/cloude_ai_server.log" 2>&1 </dev/null &
  echo $! >"$run_dir/cloude.pid"
  for _ in $(seq 1 20); do
    health && break
    sleep 0.5
  done
  health || { echo "[cloude] 실패 — $log_dir/cloude_ai_server.log" >&2; exit 1; }
  echo "[cloude] ready (:$port)"
fi
echo "상태: curl -s http://127.0.0.1:$port/health  ·  호출 합계: curl -s http://127.0.0.1:$port/usage  ·  기록: tail -f $log_dir/cloude_usage.jsonl"
