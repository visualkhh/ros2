#!/usr/bin/env bash
# srf-recycling-ws AI 서버(PC)를 실행/정지한다. 로봇(라즈베리파이)은 모델을 돌리지 않고 HTTP 로만 붙는다.
#   LLM gateway :8767 → Ollama(:11434, gemma3:4b)   VLM :8766 (/query)   VLA :8765 (/act)
#
#   ./srf-recycling-ws/tools/ai-sidecars.sh start | status | stop
#
# 환경변수:
#   SRF_RECYCLING_WS_AI_BIND=0.0.0.0        바인딩 주소 (로봇이 붙으려면 0.0.0.0)
#   SRF_RECYCLING_WS_AI_THREADS=8           torch CPU 스레드 수
#   SRF_RECYCLING_WS_LLM_MODEL=gemma3:4b    Ollama 모델
#   SRF_RECYCLING_WS_VLM_MODEL=artifacts/models/vlm/runs/v1/merged   (또는 SRF_RECYCLING_WS_VLM_ONNX=폴더)
#   SRF_RECYCLING_WS_VLA_HEAD=artifacts/models/vla/runs/v1/head.pt  (없으면 VLA 는 건너뛴다)
set -euo pipefail

here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$ws/ml/vlm/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
threads="${SRF_RECYCLING_WS_AI_THREADS:-8}"
vlm_model="${SRF_RECYCLING_WS_VLM_MODEL:-$ws/artifacts/models/vlm/runs/v1/merged}"
vlm_onnx="${SRF_RECYCLING_WS_VLM_ONNX:-}"
vla_head="${SRF_RECYCLING_WS_VLA_HEAD:-$ws/artifacts/models/vla/runs/v1/head.pt}"
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"
export SRF_RECYCLING_WS_LLM_MODEL="${SRF_RECYCLING_WS_LLM_MODEL:-gemma3:4b}"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"

usage() { sed -n '2,/^set -/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; }

health() { curl -fsS --max-time 2 "http://127.0.0.1:$1/health" >/dev/null 2>&1; }

start_one() {
  local name="$1" port="$2"
  shift 2
  if health "$port"; then
    echo "[ai-sidecars] $name 이미 실행 중 (:$port)"
    return 0
  fi
  echo "[ai-sidecars] $name 시작 (:$port, log=$log_dir/$name.log)"
  nohup "$python" "$@" --host "$bind" --port "$port" >"$log_dir/$name.log" 2>&1 </dev/null &
  echo $! >"$run_dir/$name.pid"
}

wait_ready() {
  local name="$1" port="$2"
  for _ in $(seq 1 120); do
    health "$port" && { echo "[ai-sidecars] $name ready (:$port)"; return 0; }
    sleep 1
  done
  echo "[ai-sidecars] $name 실패 — $log_dir/$name.log" >&2
  return 1
}

stop_one() {
  local pid_file="$run_dir/$1.pid"
  [ -f "$pid_file" ] || { echo "[ai-sidecars] $1 PID 없음"; return 0; }
  local pid; pid="$(cat "$pid_file")"
  if kill -0 "$pid" 2>/dev/null; then
    kill -INT "$pid" 2>/dev/null || true
    for _ in $(seq 1 30); do kill -0 "$pid" 2>/dev/null || break; sleep 0.2; done
    kill -KILL "$pid" 2>/dev/null || true
    echo "[ai-sidecars] $1 정지 (PID $pid)"
  fi
  rm -f "$pid_file"
}

case "${1:-start}" in
  start)
    [ -x "$python" ] || { echo "venv 없음: $python (ml/vlm/README.md 의 uv venv)" >&2; exit 1; }
    start_one llm 8767 "$here/llm_server.py"
    if [ -n "$vlm_onnx" ]; then
      start_one vlm 8766 "$here/vlm_server.py" --onnx "$vlm_onnx" --threads "$threads"
    else
      start_one vlm 8766 "$here/vlm_server.py" --model "$vlm_model" --threads "$threads"
    fi
    if [ -f "$vla_head" ]; then
      start_one vla 8765 "$here/vla_server.py" --head "$vla_head" --vlm "$vlm_model" --threads "$threads"
    else
      echo "[ai-sidecars] vla 건너뜀: 행동 헤드 없음 ($vla_head) — ml/vla/README.md 로 학습"
    fi
    wait_ready llm 8767 || true
    wait_ready vlm 8766 || true
    [ -f "$vla_head" ] && { wait_ready vla 8765 || true; }
    ip="$( (hostname -I 2>/dev/null || ipconfig getifaddr en0 2>/dev/null) | awk '{print $1}')"
    echo
    echo "로봇(Pi)에서:"
    echo "  export SRF_RECYCLING_WS_OLLAMA_URL=http://${ip:-<PC-IP>}:8767"
    echo "  export SRF_RECYCLING_WS_OLLAMA_MODEL=$SRF_RECYCLING_WS_LLM_MODEL"
    echo "  export SRF_RECYCLING_WS_VLM_URL=http://${ip:-<PC-IP>}:8766/query"
    echo "  export SRF_RECYCLING_WS_VLA_URL=http://${ip:-<PC-IP>}:8765/act"
    ;;
  status)
    for pair in llm:8767 vlm:8766 vla:8765; do
      name="${pair%%:*}"; port="${pair##*:}"
      if health "$port"; then echo "$name :$port ok  $(curl -fsS --max-time 2 "http://127.0.0.1:$port/health")"; else echo "$name :$port 없음"; fi
    done
    ;;
  stop)
    stop_one vla; stop_one vlm; stop_one llm ;;
  *) usage; exit 2 ;;
esac
