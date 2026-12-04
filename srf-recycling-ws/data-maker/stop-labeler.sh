#!/usr/bin/env bash
# data-maker/labeler/stop-labeler.sh wrapper
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
exec "$here/labeler/stop-labeler.sh" "$@"
