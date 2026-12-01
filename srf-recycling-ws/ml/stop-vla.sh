#!/usr/bin/env bash
# VLA 학습/특징/데모 생성만 정지한다. (다른 터미널에서 실행)
#   ./ml/stop-vla.sh
# 대상: ml/vla/{train,features}.py, ml/train-vla.sh, ml/vla/train.sh, srf_recycling_ws_vla_demos
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
patterns=(
  'ml/vla/train.py'
  'ml/vla/features.py'
  'ml/train-vla.sh'
  'ml/vla/train.sh'
  'srf_recycling_ws_vla_demos'
)
found=0
for pattern in "${patterns[@]}"; do
  for pid in $(pgrep -f "$pattern" 2>/dev/null || true); do
    [ "$pid" = "$$" ] && continue
    kill -INT "$pid" 2>/dev/null && echo "[stop-vla] $pid ($pattern)" && found=1
  done
done
[ "$found" = "1" ] || echo "[stop-vla] 실행 중인 VLA 학습/데이터 생성 없음"
