#!/usr/bin/env bash
# 이 폴더의 VLA 학습 정지 (ml/stop-vla.sh 로).
exec "$(cd "$(dirname "$0")/.." && pwd)/stop-vla.sh" "$@"
