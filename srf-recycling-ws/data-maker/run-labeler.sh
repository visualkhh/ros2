#!/usr/bin/env bash
# 실제 라벨러는 data-maker/labeler/run-labeler.sh 이다.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
exec "$ws/data-maker/labeler/run-labeler.sh" "$@"
