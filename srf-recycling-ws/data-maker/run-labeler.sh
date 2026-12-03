#!/usr/bin/env bash
# data-maker labeler: Grounding DINO 자동 라벨 + 손으로 bbox 수정 (브라우저 UI)
#   ./data-maker/run-labeler.sh
#   ./data-maker/run-labeler.sh --port 7860 --root artifacts/data-maker
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
python="${SRF_LABELER_PYTHON:-$ws/ml/vlm/.venv/bin/python}"
if [ ! -x "$python" ]; then
  echo "[labeler] Python venv가 없다: $python" >&2
  echo "[labeler] 먼저 ml/setting-venv.sh 로 ml/vlm/.venv 를 만들거나 SRF_LABELER_PYTHON=... 로 지정한다." >&2
  exit 1
fi
exec "$python" "$here/labeler/labeler.py" "$@"
