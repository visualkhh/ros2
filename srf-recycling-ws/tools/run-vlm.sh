#!/usr/bin/env bash
# VLM sidecar(:8766 /query)만 띄운다. ONNX가 있으면 ONNX를 우선한다. (자기 venv: tools/.venv)
#   ./tools/run-vlm.sh      정지: ./tools/stop-vlm.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$ws/tools/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
threads="${SRF_RECYCLING_WS_AI_THREADS:-8}"
device="${SRF_RECYCLING_WS_AI_DEVICE:-auto}"
vlm_model="${SRF_RECYCLING_WS_VLM_MODEL:-$ws/artifacts/ml/vlm/runs/v3/merged}"
vlm_onnx="${SRF_RECYCLING_WS_VLM_ONNX:-}"
vlm_name="${SRF_RECYCLING_WS_VLM_NAME:-}"
models_root="$ws/artifacts/models/vlm"
if [ -z "$vlm_onnx" ] && [ -n "$vlm_name" ]; then
  vlm_onnx="$models_root/$vlm_name"
fi
if [ -z "$vlm_onnx" ]; then  # 이름을 안 주면 가장 최근에 넣은 ONNX 폴더
  newest="$(ls -dt "$models_root"/*/ 2>/dev/null | while read -r d; do [ -f "$d/decoder_model_merged.onnx" ] && { echo "${d%/}"; break; }; done)"
  [ -n "$newest" ] && vlm_onnx="$newest"
fi
if [ -z "$vlm_onnx" ] && [ -f "$(dirname "$vlm_model")/onnx/decoder_model_merged.onnx" ]; then
  vlm_onnx="$(dirname "$vlm_model")/onnx"
fi
port=8766
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"

[ -x "$python" ] || { echo "tools venv 없음: $python — ./tools/setting-venv.sh" >&2; exit 1; }

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; }
if health; then
  echo "[vlm] 이미 실행 중 (:$port)"
else
  echo "[vlm] 시작 (:$port, log=$log_dir/vlm_server.log)"
  if [ -n "$vlm_onnx" ]; then
    [ -f "$vlm_onnx/decoder_model_merged.onnx" ] || { echo "[vlm] ONNX 없음: $vlm_onnx" >&2; exit 1; }
    nohup "$python" "$here/vlm_server.py" --onnx "$vlm_onnx" --models-root "$models_root" \
      --threads "$threads" --device "$device" \
      --host "$bind" --port "$port" >"$log_dir/vlm_server.log" 2>&1 </dev/null &
  else
    nohup "$python" "$here/vlm_server.py" --model "$vlm_model" --models-root "$models_root" \
      --threads "$threads" --device "$device" \
      --host "$bind" --port "$port" >"$log_dir/vlm_server.log" 2>&1 </dev/null &
  fi
  echo $! >"$run_dir/vlm.pid"
  for _ in $(seq 1 180); do
    health && break
    sleep 1
  done
  health || { echo "[vlm] 실패 — $log_dir/vlm_server.log" >&2; exit 1; }
  echo "[vlm] ready (:$port)"
fi
ip="$( (hostname -I 2>/dev/null || ipconfig getifaddr en0 2>/dev/null) | awk '{print $1}')"
echo
echo "로봇(Pi)에서:"
echo "  export SRF_RECYCLING_WS_VLM_URL=http://${ip:-<PC-IP>}:$port/query"
