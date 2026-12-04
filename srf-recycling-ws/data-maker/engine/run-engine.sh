#!/usr/bin/env bash
# Pi에서 data-maker용 최소 엔진을 띄운다.
# 라이다·지도·SLAM·Nav2·MoveIt·AI(VLM/VLA/LLM)는 끄고,
# 주행(OpenCR)·매니플레이터·D435·(옵션) Pi 카메라만 켠다.
#
#   ./data-maker/engine/run-engine.sh
#   PI_CAMERA=1 ./data-maker/engine/run-engine.sh   # Pi 카메라도 (D435와 libcamera 충돌 주의)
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
  --pi-camera-fps "${PI_CAMERA_FPS:-2}"
  --pi-camera-width "${PI_CAMERA_WIDTH:-400}" --pi-camera-height "${PI_CAMERA_HEIGHT:-300}"
  --executor-threads "${THREADS:-8}"
)
# 기본은 D435 만. Pi CSI 카메라는 rpicam/libcamera 가 D435 UVC 노드를 잡아
# D435 프레임이 멈추는 문제가 있어 기본 off. 필요하면 PI_CAMERA=1.
if [ "${PI_CAMERA:-1}" = "1" ]; then
  export SRF_RECYCLING_WS_PI_CAMERA_COMMAND="$ws/data-maker/pi_camera_rpicam.sh"
else
  args+=(--no-pi-camera)
fi
exec "$bin" "${args[@]}" "$@"
