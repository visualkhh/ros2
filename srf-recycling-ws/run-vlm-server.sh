#!/usr/bin/env bash
# VLM 서버 :8766 /query (SmolVLM2 미세조정) 를 PC 에서 띄운다 → tools/vlm_server.py. 로봇(Pi)은 HTTP 로 붙는다. 로그: artifacts/logs/vlm.log
#   ./run-vlm-server.sh      정지: ./stop-vlm-server.sh   상태: ./status-ai-servers.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" start vlm
