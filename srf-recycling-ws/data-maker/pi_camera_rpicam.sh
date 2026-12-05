#!/usr/bin/env bash
# rpicam-vid 를 mount namespace 안에서 실행해, libcamera 가 D435 UVC(/dev/video0~5,
# /dev/media1~2)를 잡지 못하게 한다. Pi CSI 카메라는 그대로 보인다.
#
# engine 의 SRF_RECYCLING_WS_PI_CAMERA_COMMAND 로 지정한다.
#   rpicam-vid ... (engine 이 넘기는 인자)
set -euo pipefail
exec sudo -n unshare -m --propagation private bash -c '
  for v in /dev/video*; do
    name=$(cat "/sys/class/video4linux/$(basename "$v")/name" 2>/dev/null || true)
    case "$name" in *RealSense*|*Intel*) mount --bind /dev/null "$v" 2>/dev/null || true;; esac
  done
  for m in /dev/media*; do
    label=$(cat "/sys/class/media/$(basename "$m")/model" 2>/dev/null || cat "/sys/class/media/$(basename "$m")/name" 2>/dev/null || true)
    case "$label" in *RealSense*|*Intel*) mount --bind /dev/null "$m" 2>/dev/null || true;; esac
  done
  exec rpicam-vid "$@"
' bash "$@"
