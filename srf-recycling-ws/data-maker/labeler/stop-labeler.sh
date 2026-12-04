#!/usr/bin/env bash
# data-maker/labeler 서버를 정지한다.
#
#   ./data-maker/labeler/stop-labeler.sh
#   ./data-maker/labeler/stop-labeler.sh --port 7861
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
port=7860
while [ $# -gt 0 ]; do
  case "$1" in
    --port) port="${2:?--port N}"; shift 2 ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "모르는 인자: $1" >&2; exit 2 ;;
  esac
done

pattern='[/]data-maker/labeler/labeler.py'
pids="$(pgrep -f "$pattern" || true)"
if [ -z "$pids" ]; then
  # 경로가 다른 예전 프로세스도 포트로 찾는다.
  pid="$(ss -ltnp 2>/dev/null | awk -v p=":$port" '$4 ~ p {print}' | grep -o 'pid=[0-9]*' | head -1 | cut -d= -f2 || true)"
  if [ -n "$pid" ] && ps -o args= -p "$pid" 2>/dev/null | grep -q 'labeler.py'; then
    pids="$pid"
  fi
fi
if [ -z "$pids" ]; then
  echo "[labeler] 실행 중 아님"
  exit 0
fi

echo "[labeler] 종료 요청: $pids"
for pid in $pids; do kill -INT "$pid" 2>/dev/null || true; done
for _ in $(seq 1 30); do
  alive=0
  for pid in $pids; do kill -0 "$pid" 2>/dev/null && alive=1; done
  [ "$alive" = 0 ] && { echo "[labeler] 정지 완료"; exit 0; }
  sleep 0.2
done
echo "[labeler] 6초 내 종료 안 됨 → 강제 종료"
for pid in $pids; do kill -KILL "$pid" 2>/dev/null || true; done
sleep 0.3
for pid in $pids; do
  if kill -0 "$pid" 2>/dev/null; then echo "[labeler] FAIL: 아직 실행 중 ($pid)" >&2; exit 1; fi
done
echo "[labeler] 정지 완료 (강제)"
