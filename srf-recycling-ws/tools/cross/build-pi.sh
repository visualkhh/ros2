#!/usr/bin/env bash
# Pi (pak) 용 srf_recycling_ws_real 을 이 PC 에서 크로스 컴파일한다 (Docker, Ubuntu 26.04 arm64 multiarch).
#   ./tools/cross/build-pi.sh            → srf-recycling-ws/build-aarch64/srf_recycling_ws_real (strip 한 것: .../srf_recycling_ws_real.stripped)
#   PI_HOST=pak (기본) — librealsense2 (Pi 의 /usr/local, 소스 빌드) 를 처음 한 번 여기서 가져온다
#   PI_ROOT=/home/pak/srf-robot (기본) — Pi 에 놓을 자리. 바이너리에 박히는 기본 경로 (URDF · artifacts/maps · artifacts/models) 가
#     PI_ROOT/srf-recycling-ws/... 가 되도록 소스를 컨테이너 안 그 경로에 붙여 빌드한다 (deploy-pi.sh 가 같은 자리에 놓는다)
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
root="$(cd "$ws/.." && pwd)"
pi_host="${PI_HOST:-pak}"
pi_dir="${SRF_CROSS_PI_DIR:-$HOME/.cache/srf-cross/pi}"
image=srf-cross-aarch64
pi_root="${PI_ROOT:-/home/pak/srf-robot}"

if ! docker image inspect "$image" >/dev/null 2>&1 || [ "$here/Dockerfile" -nt "$here/.image-stamp" ] || [ "$here/aarch64.cmake" -nt "$here/.image-stamp" ]; then
  echo "[cross] 이미지 만들기: $image"
  docker build -q -t "$image" "$here"
  touch "$here/.image-stamp"
fi
if [ ! -f "$pi_dir/lib/pkgconfig/realsense2.pc" ]; then
  echo "[cross] $pi_host 의 librealsense2 를 $pi_dir 로"
  mkdir -p "$pi_dir/lib" "$pi_dir/include"
  rsync -a "$pi_host:/usr/local/include/librealsense2" "$pi_dir/include/"
  rsync -a "$pi_host:/usr/local/lib/librealsense2.so*" "$pi_host:/usr/local/lib/pkgconfig" "$pi_dir/lib/"
  rsync -a "$pi_host:/usr/local/lib/cmake" "$pi_dir/lib/" 2>/dev/null || true
  # .pc 의 prefix 는 Pi 경로 (/usr/local) — 컨테이너 안 자리 (/opt/pi) 로
  sed -i 's|^prefix=.*|prefix=/opt/pi|' "$pi_dir/lib/pkgconfig/"*.pc
fi

docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -e SRF_BUILD_DIR="$pi_root/srf/build-aarch64" -e SRF_RECYCLING_WS_BUILD_DIR="$pi_root/srf-recycling-ws/build-aarch64" \
  -e SRF_RECYCLING_WS_REALSENSE_ROOT=/opt/pi -e SRF_RECYCLING_WS_JOBS="${SRF_RECYCLING_WS_JOBS:-$(nproc)}" \
  -v "$root:$pi_root" -v "$pi_dir:/opt/pi:ro" -w "$pi_root/srf-recycling-ws" "$image" \
  bash -c './build.sh robot && ./build.sh tools && aarch64-linux-gnu-strip -o build-aarch64/srf_recycling_ws_real.stripped build-aarch64/srf_recycling_ws_real && aarch64-linux-gnu-strip -o build-aarch64/srf.stripped ../srf/build-aarch64/tools/srf/srf && file build-aarch64/*.stripped'
