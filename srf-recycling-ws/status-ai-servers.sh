#!/usr/bin/env bash
# AI 서버 상태 (/health)
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" status "$@"
