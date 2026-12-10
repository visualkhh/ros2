#!/usr/bin/env bash
# AI 서버(검출기 :8768 — 물체·회수통 bbox + AprilTag)를 PC 에서 띄운다.
#   ./run-ai-servers.sh            정지: ./stop-ai-servers.sh   상태: ./status-ai-servers.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/run-all.sh" "$@"
