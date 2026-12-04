#!/usr/bin/env bash
# data-maker 최소 엔진 실행 wrapper (Pi에서 사용)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec "$here/engine/run-engine.sh" "$@"
