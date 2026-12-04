#!/usr/bin/env bash
# data-maker Qt 앱 실행 wrapper (Pi data-engine에 접속)
#   ./data-maker/run-maker.sh
#   ROBOT=10.2.15.121:9000 ./data-maker/run-maker.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec "$here/maker/run-maker.sh" "$@"
