#!/usr/bin/env bash
# data-maker Qt 앱 정지 wrapper
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec "$here/maker/stop-maker.sh" "$@"
