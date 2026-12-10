#!/usr/bin/env bash
# data-maker 최소 엔진 정지 wrapper (Pi에서 사용)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec "$here/engines/engine-pi/stop-engine.sh" "$@"
