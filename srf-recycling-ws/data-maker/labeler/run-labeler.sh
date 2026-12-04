#!/usr/bin/env bash
# data-maker 세션 bbox 라벨러 (Grounding DINO / YOLO / SAM) 를 띄운다.
#
#   ./data-maker/labeler/run-labeler.sh
#   ./data-maker/labeler/run-labeler.sh --port 7861 --root artifacts/data-maker
#
# 환경변수:
#   SRF_LABELER_PYTHON=data-maker/labeler/.venv/bin/python   (기본)
#   SAM2_CHECKPOINT=... SAM2_CONFIG=...                 (SAM2 박스 다듬기)
#   SAM_CHECKPOINT=...                                  (SAM1 fallback)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
python="${SRF_LABELER_PYTHON:-$here/.venv/bin/python}"
if [ ! -x "$python" ]; then
  echo "[labeler] Python 환경이 없다: $python" >&2
  echo "[labeler] 먼저 ./data-maker/labeler/setting-venv.sh 를 실행한다." >&2
  exit 1
fi
exec "$python" "$here/labeler.py" "$@"
