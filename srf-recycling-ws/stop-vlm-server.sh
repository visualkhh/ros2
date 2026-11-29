#!/usr/bin/env bash
# VLM 서버 :8766 /query (SmolVLM2 미세조정) 를 정지한다.
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" stop vlm
