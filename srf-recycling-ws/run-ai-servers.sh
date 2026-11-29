#!/usr/bin/env bash
# AI 서버 전부(LLM :8767 · VLM :8766 · VLA :8765)를 PC 에서 띄운다. 하나씩은 run-llm|vlm|vla-server.sh
#   ./run-ai-servers.sh            정지: ./stop-ai-servers.sh   상태: ./status-ai-servers.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" start "$@"
