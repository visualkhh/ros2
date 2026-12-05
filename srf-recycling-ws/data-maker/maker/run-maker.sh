#!/usr/bin/env bash
# PC에서 data-maker Qt 앱을 띄운다. Pi의 data-engine(기본 pak.local:9000)에 붙는다.
#
#   ./data-maker/maker/run.sh
#   ROBOT=10.2.15.121:9000 ./data-maker/maker/run.sh
#   ./data-maker/maker/run.sh --out artifacts/data-maker
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
robot="${ROBOT:-pak.local:9000}"
out="${OUT:-$ws/artifacts/data-maker}"
bin="$ws/build/srf_recycling_ws_data_maker"
if [ ! -x "$bin" ]; then
  echo "[data-maker] 빌드: $bin"
  "$ws/build.sh" data-maker
fi
mkdir -p "$out"
extra=()
if [ "${PI_CAMERA:-1}" != "1" ]; then
  extra+=(--no-pi)
fi
if [ -n "${SETTLE_SEC:-}" ]; then
  extra+=(--settle "$SETTLE_SEC")
fi
exec "$bin" --robot "$robot" --out "$out" "${extra[@]}" "$@"
