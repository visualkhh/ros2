#!/usr/bin/env bash
# VLA 서버 :8765 /act (행동 헤드, 없으면 건너뜀) 를 PC 에서 띄운다 → tools/vla_server.py. 로봇(Pi)은 HTTP 로 붙는다. 로그: artifacts/logs/vla.log
#   ./run-vla-server.sh      정지: ./stop-vla-server.sh   상태: ./status-ai-servers.sh
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" start vla
