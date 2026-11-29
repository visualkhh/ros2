#!/usr/bin/env bash
# AI 서버(LLM :8767 · VLM :8766 · VLA :8765)와 시뮬레이터 + 웹 Viz를 한 번에 띄운다.
#
#   ./run-simulator-vizweb-ai.sh
#   ./run-simulator-vizweb-ai.sh --seed 7 --scene multi --target can --port 9000
#
# 정지: ./stop-simulator-vizweb-ai.sh  (시뮬레이터·웹 Viz·AI 서버를 모두 정지)
# AI 서버는 백그라운드에 남는다. 이 스크립트를 Ctrl+C 해도 AI 서버는 계속 돈다.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
# shellcheck source=paths.sh
source "$here/paths.sh"

"$here/run-ai-servers.sh"

echo
echo "[run-simulator-vizweb-ai] AI 서버 상태:"
"$here/status-ai-servers.sh" || true
echo "[run-simulator-vizweb-ai] 시뮬레이터 + 웹 Viz 시작 (http://localhost:${SRF_RECYCLING_WS_VIZ_WEB_PORT:-8080}/)"
echo "[run-simulator-vizweb-ai] 정지: $here/stop-simulator-vizweb-ai.sh"

status=0
"$here/run-simulator-vizweb.sh" "$@" || status=$?

echo
echo "[run-simulator-vizweb-ai] 시뮬레이터·웹 Viz 종료. AI 서버는 이 스크립트가 정지시키지 않는다."
echo "[run-simulator-vizweb-ai] AI 서버까지 정지: $here/stop-simulator-vizweb-ai.sh"
exit "$status"
