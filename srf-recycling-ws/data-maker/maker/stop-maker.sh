#!/usr/bin/env bash
# data-maker Qt 앱(srf_recycling_ws_data_maker)을 정지한다.
#
#   ./data-maker/maker/stop-maker.sh
set -euo pipefail
pattern='[/]build/srf_recycling_ws_data_maker'
pids="$(pgrep -f "$pattern" || true)"
if [ -z "$pids" ]; then
  echo "[data-maker] 실행 중 아님"
  exit 0
fi

echo "[data-maker] 종료 요청: $pids"
for pid in $pids; do kill -TERM "$pid" 2>/dev/null || true; done
for _ in $(seq 1 30); do
  alive=0
  for pid in $pids; do kill -0 "$pid" 2>/dev/null && alive=1; done
  [ "$alive" = 0 ] && { echo "[data-maker] 정지 완료"; exit 0; }
  sleep 0.2
done
echo "[data-maker] 6초 내 종료 안 됨 → 강제 종료"
for pid in $pids; do kill -KILL "$pid" 2>/dev/null || true; done
sleep 0.3
for pid in $pids; do
  if kill -0 "$pid" 2>/dev/null; then echo "[data-maker] FAIL: 아직 실행 중 ($pid)" >&2; exit 1; fi
done
echo "[data-maker] 정지 완료 (강제)"
