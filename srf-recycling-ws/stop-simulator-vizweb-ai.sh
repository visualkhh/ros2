#!/usr/bin/env bash
# run-simulator-vizweb-ai.sh 로 띄운 시뮬레이터 · 웹 Viz · AI 서버(LLM/VLM/VLA)를 모두 정지한다.
#
#   ./stop-simulator-vizweb-ai.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"

# 시뮬레이터를 먼저 멈추고(웹 viz 포함), 그다음 AI 서버를 멈춘다.
"$here/stop-simulator.sh" || true
"$here/stop-ai-servers.sh" || true

echo "[stop-simulator-vizweb-ai] 완료"
