#!/usr/bin/env bash
# ML 학습/데이터 생성 전부 정지.
#   ./ml/stop-all.sh
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/stop-vla.sh"
"$here/stop-vlm.sh"
