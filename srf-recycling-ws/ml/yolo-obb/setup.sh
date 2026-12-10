#!/usr/bin/env bash
# YOLO-OBB (회전 상자 검출) 학습 환경: ml/.venv 에 ultralytics 를 더한다.
#   torch(cu128) · torchvision · numpy 는 ml/setting-venv.sh 가 깐 그대로 둔다 (pip 가 바꾸지 못하게 지금 버전으로 묶는다)
#   ./ml/yolo-obb/setup.sh
set -euo pipefail
cd "$(dirname "$0")/../.."
PY=ml/.venv/bin/python
[ -x "$PY" ] || { echo "ml/.venv 없음 — ./ml/setting-venv.sh 먼저" >&2; exit 1; }
pins=$(mktemp)
trap 'rm -f "$pins"' EXIT
"$PY" -m pip freeze | grep -iE '^(torch|torchvision|numpy)==' > "$pins"
"$PY" -m pip install -c "$pins" ultralytics onnx onnxslim  # onnx · onnxslim: ONNX 내보내기 (없으면 ultralytics 가 export 중에 받아 numpy 까지 올린다)
"$PY" -c "import ultralytics, torch; print('ultralytics', ultralytics.__version__, '· torch', torch.__version__, '· cuda', torch.cuda.is_available())"
