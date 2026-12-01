#!/usr/bin/env bash
# 이 폴더의 VLM 학습 정지 (ml/stop-vlm.sh 로).
exec "$(cd "$(dirname "$0")/.." && pwd)/stop-vlm.sh" "$@"
