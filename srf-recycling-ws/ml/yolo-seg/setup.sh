#!/usr/bin/env bash
# YOLO-seg 학습 환경: yolo-obb 와 같다 (ml/.venv 에 ultralytics).
#   ./ml/yolo-seg/setup.sh
exec "$(dirname "$0")/../yolo-obb/setup.sh"
