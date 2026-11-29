#!/usr/bin/env bash
# AI 서버 전부를 정지한다. 하나씩은 stop-llm|vlm|vla-server.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" stop "$@"
