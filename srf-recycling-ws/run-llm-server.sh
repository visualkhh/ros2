#!/usr/bin/env bash
# LLM 게이트웨이 :8767 (→ Ollama gemma3:4b) 를 PC 에서 띄운다 → tools/llm_server.py. 로봇(Pi)은 HTTP 로 붙는다. 로그: artifacts/logs/llm.log
#   ./run-llm-server.sh      정지: ./stop-llm-server.sh   상태: ./status-ai-servers.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" start llm
