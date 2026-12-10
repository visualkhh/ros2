#!/usr/bin/env bash
# pak 에 한 번에 올린다: 배포용 작업 트리 (커밋된 코드만) 를 <ref> 로 → Pi 크로스 빌드 → 배포 → 엔진 다시 켜기 → 떴나 확인
#   ./tools/cross/ship-pak.sh [ref]      ref 기본 origin/main (먼저 push). 로컬의 커밋 안 한 수정은 안 간다
#   SRF_SHIP_WT  배포용 작업 트리 (기본 <repo>/../ros2-ship — 없으면 git worktree 로 만든다, 빌드 캐시가 남는다)
#   PI_HOST · PI_ROOT 는 build-pi.sh · deploy-pi.sh 와 같다
# viz (PC 의 run-viz-web.sh) 는 건드리지 않는다 — viz 가 바뀌었으면 끝에 알려 준다
set -euo pipefail
# 전역 submodule.recurse=true 면 worktree add · checkout 이 cartographer 등 서브모듈까지 건드리다 깨진다 (srf 만 아래에서 따로 받는다)
export GIT_CONFIG_COUNT=1 GIT_CONFIG_KEY_0=submodule.recurse GIT_CONFIG_VALUE_0=false
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/../../.." && pwd)"
wt="${SRF_SHIP_WT:-$(cd "$root/.." && pwd)/ros2-ship}"
ref="${1:-origin/main}"
pi_host="${PI_HOST:-pak}"
dst="${PI_ROOT:-/home/pak/srf-robot}/srf-recycling-ws"
log_dir="$root/srf-recycling-ws/artifacts/logs"
mkdir -p "$log_dir"

git -C "$root" fetch -q origin
[ -e "$wt/.git" ] || git -C "$root" worktree add -q --detach "$wt" "$ref"
git -C "$wt" checkout -q -- .  # 배포용 트리 — 여기서 고친 것은 없어야 한다
old="$(git -C "$wt" rev-parse HEAD)"
git -C "$wt" checkout -q --detach "$ref"
git -C "$wt" submodule update -q --init srf
new="$(git -C "$wt" rev-parse --short HEAD)"
echo "[ship] $new $(git -C "$wt" log -1 --format=%s | cut -c1-80)"

ws="$wt/srf-recycling-ws"
"$ws/tools/cross/build-pi.sh" >"$log_dir/ship-build.log" 2>&1 || { tail -20 "$log_dir/ship-build.log"; echo "[ship] 빌드 실패 — $log_dir/ship-build.log" >&2; exit 1; }
"$ws/tools/cross/deploy-pi.sh" >"$log_dir/ship-deploy.log" 2>&1 || { tail -20 "$log_dir/ship-deploy.log"; echo "[ship] 배포 실패 — $log_dir/ship-deploy.log" >&2; exit 1; }
echo "[ship] 배포됨 → 엔진 다시 켠다"
ssh "$pi_host" "cd '$dst' && for p in \$(pgrep -f 'build/srf_recycling_ws_rea[l]'); do kill \$p; done; sleep 4; (setsid ./run.sh > artifacts/logs/engine.log 2>&1 < /dev/null &)"
for _ in $(seq 1 30); do
  sleep 1
  ssh "$pi_host" "grep -q 'ObjectDetector: ready' '$dst/artifacts/logs/engine.log'" 2>/dev/null && break
done
if ssh "$pi_host" "pgrep -f 'build/srf_recycling_ws_rea[l]' >/dev/null && grep -q 'ObjectDetector: ready' '$dst/artifacts/logs/engine.log'"; then
  echo "[ship] 엔진 떴다 ($new) — $(ssh "$pi_host" "grep -o 'detect=.*' '$dst/artifacts/logs/engine.log' | tail -1")"
else
  ssh "$pi_host" "tail -15 '$dst/artifacts/logs/engine.log'"
  echo "[ship] 엔진이 안 떴다 — pak:$dst/artifacts/logs/engine.log" >&2
  exit 1
fi
if ! git -C "$wt" diff --quiet "$old" HEAD -- srf-recycling-ws/viz srf; then
  echo "[ship] viz 가 바뀌었다 — PC 의 viz 를 다시 켠다: cd $ws && ./run-viz-web.sh (화면만 바뀐 것은 새로고침으로 충분)"
fi
