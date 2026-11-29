#!/usr/bin/env bash
# 시뮬레이터를 정지한다 (run-simulator.sh · run-simulator-vizweb.sh 로 띄운 것, 같이 뜬 웹 viz 도).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
"$here/stop-viz-web.sh" >/dev/null 2>&1 || true
pids=$(pgrep -x srf_recycling_ws_simulator || true)
[ -z "$pids" ] && { echo "[stop-simulator] 실행 중 아님"; exit 0; }
# shellcheck disable=SC2086
kill -INT $pids
for _ in $(seq 1 50); do pgrep -x srf_recycling_ws_simulator >/dev/null || { echo "[stop-simulator] 정지"; exit 0; }; sleep 0.1; done
pkill -KILL -x srf_recycling_ws_simulator || true
echo "[stop-simulator] 정지 (강제)"
