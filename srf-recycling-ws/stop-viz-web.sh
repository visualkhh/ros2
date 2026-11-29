#!/usr/bin/env bash
# 웹 viz 게이트웨이를 정지한다 (run-viz-web.sh · run-simulator-vizweb.sh).
set -euo pipefail
pids=$(pgrep -x srf_recycling_ws_viz_web || true)
[ -z "$pids" ] && { echo "[stop-viz-web] 실행 중 아님"; exit 0; }
# shellcheck disable=SC2086
kill -INT $pids
for _ in $(seq 1 30); do pgrep -x srf_recycling_ws_viz_web >/dev/null || { echo "[stop-viz-web] 정지"; exit 0; }; sleep 0.1; done
pkill -KILL -x srf_recycling_ws_viz_web || true
echo "[stop-viz-web] 정지 (강제)"
