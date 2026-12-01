#!/usr/bin/env bash
# VLM 학습/데이터 생성만 정지한다. (다른 터미널에서 실행)
#   ./ml/stop-vlm.sh
# 대상: ml/vlm/train.py, ml/train-vlm.sh, ml/vlm/train.sh, srf_recycling_ws_dataset
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
patterns=(
  'ml/vlm/train.py'
  'ml/train-vlm.sh'
  'ml/vlm/train.sh'
  'srf_recycling_ws_dataset'
)
found=0
for pattern in "${patterns[@]}"; do
  for pid in $(pgrep -f "$pattern" 2>/dev/null || true); do
    [ "$pid" = "$$" ] && continue
    kill -INT "$pid" 2>/dev/null && echo "[stop-vlm] $pid ($pattern)" && found=1
  done
done
[ "$found" = "1" ] || echo "[stop-vlm] 실행 중인 VLM 학습/데이터 생성 없음"
