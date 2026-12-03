#!/usr/bin/env bash
# AI sidecar 전부: run-llm.sh → run-detect.sh → run-vlm.sh → run-vla.sh.
#   ./tools/run-all.sh        (= ./run-ai-servers.sh)
# 정지: ./tools/stop-all.sh   (= ./stop-ai-servers.sh)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/run-llm.sh"
"$here/run-detect.sh"
"$here/run-vlm.sh"
"$here/run-vla.sh"
echo
"$here/ai-sidecars.sh" status
