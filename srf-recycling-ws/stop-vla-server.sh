#!/usr/bin/env bash
# VLA 서버 :8765 /act (행동 헤드, 없으면 건너뜀) 를 정지한다.
exec "$(cd "$(dirname "$0")" && pwd)/tools/ai-sidecars.sh" stop vla
