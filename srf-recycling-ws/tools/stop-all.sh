#!/usr/bin/env bash
# AI sidecar 전부 정지: VLA → VLM → LLM.
#   ./tools/stop-all.sh        (= ./stop-ai-servers.sh)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/stop-vla.sh"
"$here/stop-vlm.sh"
"$here/stop-detect.sh"
"$here/stop-llm.sh"
