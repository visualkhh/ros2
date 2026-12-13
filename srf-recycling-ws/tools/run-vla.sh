#!/usr/bin/env bash
# VLA 서버 (SmolVLA, :8766 POST /act/<run>/<step>) 를 띄운다 → tools/vla_server.py (ml/vla/.venv — lerobot). 정지: ./tools/stop-vla.sh
#   ./tools/run-vla.sh [<run>/<step> 미리 올릴 모델]   (안 주면 엔진이 model.json 의 모델을 /load 로 올린다)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_VLA_PYTHON:-$ws/ml/vla/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
port="${SRF_RECYCLING_WS_VLA_PORT:-8766}"
preload="${1:-}"
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"
export HF_HOME="${HF_HOME:-$ws/artifacts/ml/hf-cache}"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"

[ -x "$python" ] || { echo "VLA venv 없음: $python — ./ml/vla/setting-venv.sh" >&2; exit 1; }

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; }
if health; then
  echo "[vla] 이미 실행 중 (:$port)"
else
  echo "[vla] 시작 (:$port, log=$log_dir/vla_server.log)"
  # 장치: 서버가 cuda → mps → cpu 중 되는 것을 고른다 (기본 auto). VLA_DEVICE 를 주면 그것 (2026-12-14 — cuda 고정이라 Mac 에서 모델을 못 올렸다)
  nohup "$python" "$here/vla_server.py" --host "$bind" --port "$port" ${VLA_DEVICE:+--device "$VLA_DEVICE"} ${preload:+--preload "$preload"} >"$log_dir/vla_server.log" 2>&1 </dev/null &
  echo $! >"$run_dir/vla.pid"
  for _ in $(seq 1 180); do
    health && break
    sleep 1
  done
  health || { echo "[vla] 실패 — $log_dir/vla_server.log" >&2; exit 1; }
  echo "[vla] ready (:$port)"
fi
echo "모델: curl -s http://127.0.0.1:$port/health  ·  요청: POST http://<이 PC>:$port/act/<run>/<step> (엔진은 model.json 의 vla)"
