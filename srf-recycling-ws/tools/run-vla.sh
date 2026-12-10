#!/usr/bin/env bash
# VLA sidecar(:8765 /act)만 띄운다. head ONNX가 있으면 ONNX를 우선한다. (자기 venv: tools/.venv)
#   ./tools/run-vla.sh      정지: ./tools/stop-vla.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_RECYCLING_WS_AI_PYTHON:-$ws/tools/.venv/bin/python}"
bind="${SRF_RECYCLING_WS_AI_BIND:-0.0.0.0}"
threads="${SRF_RECYCLING_WS_AI_THREADS:-8}"
device="${SRF_RECYCLING_WS_AI_DEVICE:-auto}"
vlm_model="${SRF_RECYCLING_WS_VLM_MODEL:-}"
vla_head="${SRF_RECYCLING_WS_VLA_HEAD:-$ws/artifacts/ml/vla/runs/v3/head.pt}"
vla_onnx="${SRF_RECYCLING_WS_VLA_ONNX:-}"
vla_name="${SRF_RECYCLING_WS_VLA_NAME:-}"
models_root="$ws/artifacts/models/vla"
if [ -z "$vla_onnx" ] && [ -n "$vla_name" ]; then
  vla_onnx="$models_root/$vla_name"
fi
if [ -z "$vla_onnx" ] && newest="$(ls -dt "$models_root"/*/ "$models_root"/*/*/ 2>/dev/null | while read -r d; do [ -f "$d/vla_head.onnx" ] && { echo "${d%/}"; break; }; done)" && [ -n "$newest" ]; then
  vla_onnx="$newest"  # artifacts/models/vla/<이름>/ 또는 artifacts/models/vla/onnx/<이름>/ 의 가장 새 것
fi
if [ -z "$vla_onnx" ] && [ -f "$(dirname "$vla_head")/onnx/vla_head.onnx" ]; then
  vla_onnx="$(dirname "$vla_head")/onnx/vla_head.onnx"
fi
vla_dir="$vla_onnx"
[ -n "$vla_onnx" ] && [ -f "$vla_onnx" ] && vla_dir="$(dirname "$vla_onnx")"

# head/ONNX 옆 메타데이터에 기록된 VLM(특징 추출기)을 우선 사용한다.
# 직접 지정하려면 SRF_RECYCLING_WS_VLM_MODEL=... 로 덮어쓴다.
if [ -z "$vlm_model" ]; then
  vla_meta=""
  if [ -n "$vla_dir" ] && [ -f "$vla_dir/vla_head.json" ]; then
    vla_meta="$vla_dir/vla_head.json"
  elif [ -f "$(dirname "$vla_head")/config.json" ]; then
    vla_meta="$(dirname "$vla_head")/config.json"
  fi
  if [ -n "$vla_meta" ]; then
    vlm_model="$("$python" -c 'import json,sys; print(json.load(open(sys.argv[1])).get("vlm_model",""))' "$vla_meta" 2>/dev/null || true)"
    [ -n "$vlm_model" ] && echo "[vla] head 에 기록된 VLM 사용: $vlm_model"
  fi
fi
# 메타에 VLM 이 없으면 artifacts/models/vlm/runs/ 의 가장 새 merged (예전 artifacts/ml/vlm 자리는 옮겼다)
if [ -z "$vlm_model" ]; then
  vlm_model="$(ls -dt "$ws"/artifacts/models/vlm/runs/*/merged 2>/dev/null | head -1)"
fi
vlm_model="${vlm_model:-$ws/artifacts/models/vlm/runs/v4/merged}"
port=8765
log_dir="$ws/artifacts/logs"
run_dir="$ws/artifacts/run"
mkdir -p "$log_dir" "$run_dir"
export HF_HUB_OFFLINE="${HF_HUB_OFFLINE:-1}"

[ -x "$python" ] || { echo "tools venv 없음: $python — ./tools/setting-venv.sh" >&2; exit 1; }

if [ -n "$vla_onnx" ] && [ -e "$vla_onnx" ]; then
  head_args=(--onnx "$vla_onnx")
elif [ -f "$vla_head" ]; then
  head_args=(--head "$vla_head")
else
  echo "[vla] 건너뜀: head/ONNX 없음 ($vla_head) — ./ml/train-vla.sh"
  exit 0
fi

health() { curl -fsS --max-time 2 "http://127.0.0.1:$port/health" >/dev/null 2>&1; }
if health; then
  echo "[vla] 이미 실행 중 (:$port)"
else
  echo "[vla] 시작 (:$port, log=$log_dir/vla_server.log)"
  nohup "$python" "$here/vla_server.py" "${head_args[@]}" --vlm "$vlm_model" --models-root "$models_root" \
    --threads "$threads" --device "$device" \
    --host "$bind" --port "$port" >"$log_dir/vla_server.log" 2>&1 </dev/null &
  echo $! >"$run_dir/vla.pid"
  for _ in $(seq 1 180); do
    health && break
    sleep 1
  done
  health || { echo "[vla] 실패 — $log_dir/vla_server.log" >&2; exit 1; }
  echo "[vla] ready (:$port)"
fi
ip="$( (hostname -I 2>/dev/null || ipconfig getifaddr en0 2>/dev/null) | awk '{print $1}')"
echo
echo "로봇(Pi)에서:"
echo "  export SRF_RECYCLING_WS_VLA_URL=http://${ip:-<PC-IP>}:$port/act"
