#!/usr/bin/env bash
# data-maker용 최소 엔진(srf_recycling_ws_data_engine)을 정지한다.
#
#   ./data-maker/engines/engine-pi/stop-engine.sh
set -euo pipefail
pattern='[/]build/srf_recycling_ws_data_engine|[/]build/srf_recycling_ws_real.*--profile[= ]data-maker'
pids="$(pgrep -f "$pattern" || true)"
if [ -z "$pids" ]; then
  echo "[data-engine] 실행 중 아님"
  exit 0
fi

echo "[data-engine] 종료 요청: $pids"
for pid in $pids; do
  children="$(pgrep -P "$pid" 2>/dev/null || true)"
  for child in $children; do kill -TERM "$child" 2>/dev/null || true; done
  kill -TERM "$pid" 2>/dev/null || true
done
for _ in $(seq 1 30); do
  alive=0
  for pid in $pids; do kill -0 "$pid" 2>/dev/null && alive=1; done
  [ "$alive" = 0 ] && { echo "[data-engine] 정지 완료"; exit 0; }
  sleep 0.2
done
echo "[data-engine] 6초 내 종료 안 됨 → 강제 종료"
for pid in $pids; do
  for child in $(pgrep -P "$pid" 2>/dev/null || true); do kill -KILL "$child" 2>/dev/null || true; done
  kill -KILL "$pid" 2>/dev/null || true
done
sleep 0.3
for pid in $pids; do
  if kill -0 "$pid" 2>/dev/null; then echo "[data-engine] FAIL: 아직 실행 중 ($pid)" >&2; exit 1; fi
done
echo "[data-engine] 정지 완료 (강제)"
