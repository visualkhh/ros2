#!/usr/bin/env bash
# AI sidecar: 분리수거 미션(recycler)이 쓰는 검출기 서버 하나 (물체·회수통 bbox + AprilTag, :8768).
#   ./tools/run-all.sh        (= ./run-ai-servers.sh)
# 정지: ./tools/stop-all.sh   (= ./stop-ai-servers.sh)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/run-detect.sh"
echo
"$here/ai-sidecars.sh" status detect
