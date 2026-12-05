#!/usr/bin/env bash
# Pi에서 data-maker용 최소 엔진을 띄운다.
# 라이다·지도·SLAM·Nav2·MoveIt·AI(VLM/VLA/LLM)는 끄고,
# 주행(OpenCR)·매니플레이터·D435 만 켠다.
#
#   ./data-maker/engine/run-engine.sh
#   CAMERA_FPS=15 CAMERA_WIDTH=640 CAMERA_HEIGHT=480 ./data-maker/engine/run-engine.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
bin="$ws/build/srf_recycling_ws_real"
if ss -ltn 2>/dev/null | grep -qE '(:9000)[[:space:]]'; then
  echo "[data-engine] 포트 9000이 이미 사용 중이다. 기존 엔진을 먼저 멈춰라 (예: ./stop.sh)" >&2
  exit 1
fi
if [ ! -x "$bin" ]; then
  echo "[data-engine] 빌드: $bin"
  "$ws/build.sh" robot
fi
camera_fps="${CAMERA_FPS:-15}"
camera_width="${CAMERA_WIDTH:-424}"
camera_height="${CAMERA_HEIGHT:-240}"
camera_rate="${CAMERA_RATE:-2}"
depth_rate="${CAMERA_DEPTH_RATE:-2}"
args=(
  --profile data-maker
  --camera-fps "$camera_fps"
  --camera-width "$camera_width" --camera-height "$camera_height"
  --camera-color-width "$camera_width" --camera-color-height "$camera_height"
  --camera-rate "$camera_rate" --camera-depth-rate "$depth_rate"
  --executor-threads "${THREADS:-8}"
)
exec "$bin" "${args[@]}" "$@"
