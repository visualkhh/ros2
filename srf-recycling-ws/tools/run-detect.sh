#!/usr/bin/env bash
# 물체 검출기 서버(:8768 /detect)만 띄운다. GPU(CUDA) 가 있으면 쓰고 없으면 CPU (자기 venv: tools/.venv, documents/setup.md). 정지: ./tools/stop-detect.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$ws/tools/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
port=8768
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"

[ -x "$python" ] || { echo "tools venv 없음: $python — ./tools/setting-venv.sh" >&2; exit 1; }

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; }
if health; then
  echo "[detect] 이미 실행 중 (:$port)"
else
  echo "[detect] 시작 (:$port, log=$log_dir/detect_server.log)"
  nohup "$python" "$here/detect_server.py" --host "$bind" --port "$port" >"$log_dir/detect_server.log" 2>&1 </dev/null &
  echo $! >"$run_dir/detect.pid"
  for _ in $(seq 1 60); do
    health && break
    sleep 1
  done
  health || { echo "[detect] 실패 — $log_dir/detect_server.log" >&2; exit 1; }
  echo "[detect] ready (:$port)"
fi
ip="$( (hostname -I 2>/dev/null || ipconfig getifaddr en0 2>/dev/null) | awk '{print $1}')"
echo
echo "로봇(Pi)에서:"
echo "  export SRF_RECYCLING_WS_DETECT_URL=http://${ip:-<PC-IP>}:$port/detect/<모델>   # 모델은 GET /models (안 주면 viz 분리수거 탭에서 고른다)"
