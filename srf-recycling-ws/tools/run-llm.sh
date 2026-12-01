#!/usr/bin/env bash
# LLM 게이트웨이(:8767 → Ollama)만 띄운다. (자기 venv: tools/.venv)
#   ./tools/run-llm.sh      정지: ./tools/stop-llm.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$ws/tools/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
port=8767
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"
export SRF_RECYCLING_WS_LLM_MODEL="${SRF_RECYCLING_WS_LLM_MODEL:-gemma3:4b}"

[ -x "$python" ] || { echo "tools venv 없음: $python — ./tools/setting-venv.sh" >&2; exit 1; }

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; }
if health; then
  echo "[llm] 이미 실행 중 (:$port)"
else
  echo "[llm] 시작 (:$port, log=$log_dir/llm_server.log)"
  nohup "$python" "$here/llm_server.py" --host "$bind" --port "$port" >"$log_dir/llm_server.log" 2>&1 </dev/null &
  echo $! >"$run_dir/llm.pid"
  for _ in $(seq 1 180); do
    health && break
    sleep 1
  done
  health || { echo "[llm] 실패 — $log_dir/llm_server.log" >&2; exit 1; }
  echo "[llm] ready (:$port)"
fi
ip="$( (hostname -I 2>/dev/null || ipconfig getifaddr en0 2>/dev/null) | awk '{print $1}')"
echo
echo "로봇(Pi)에서:"
echo "  export SRF_RECYCLING_WS_OLLAMA_URL=http://${ip:-<PC-IP>}:$port"
echo "  export SRF_RECYCLING_WS_OLLAMA_MODEL=$SRF_RECYCLING_WS_LLM_MODEL"
