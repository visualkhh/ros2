#!/usr/bin/env bash
# LLM 게이트웨이 :8767 (→ Ollama gemma3:4b) 를 정지한다.
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" stop llm
