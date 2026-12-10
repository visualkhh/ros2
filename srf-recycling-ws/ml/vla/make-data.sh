#!/usr/bin/env bash
# VLA 학습 시범(에피소드)을 시뮬레이터에서 만든다. (조교 행동 = 정답)
#
#   ./ml/vla/make-data.sh                                   # 집기만 (몸은 서 있다, --pick-only), CPU 코어 전부
#   VERSION=v12 VLA_EPISODES=1000 ./ml/vla/make-data.sh
#   VLA_PICK_ONLY=0 ./ml/vla/make-data.sh                   # 옛 회차 (다가가 집기)
#   VLA_DATA_JOBS=3 ./ml/vla/make-data.sh                   # 병렬 shard 수 (기본 nproc)
#   FORCE=1 ./ml/vla/make-data.sh
#
# 결과: artifacts/datasets/vla/<VERSION>/{episodes.jsonl,episodes/*}
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
cd "$ws"
source ./paths.sh

VERSION="${VERSION:-v11}"
V="${VLA_DATA:-artifacts/datasets/vla/$VERSION}"
EPISODES="${VLA_EPISODES:-200}"
TEACHER="${VLA_TEACHER:-ml/vla/teacher.json}"
FORCE="${FORCE:-0}"
JOBS="${VLA_DATA_JOBS:-$(nproc)}"
PICK_ONLY="${VLA_PICK_ONLY:-1}"
mode=()
[ "$PICK_ONLY" = "1" ] && mode=(--pick-only)
P="${PYTHON:-ml/.venv/bin/python}"
log() { echo "[make-vla-data $(date '+%m-%d %H:%M')] $*"; }

[ "$JOBS" -lt 1 ] && JOBS=1
[ "$EPISODES" -lt "$JOBS" ] && JOBS="$EPISODES"

have=0
[ -f "$V/episodes.jsonl" ] && have="$(wc -l < "$V/episodes.jsonl")"
if [ "$FORCE" != "1" ] && [ "$have" -ge "$EPISODES" ]; then
  log "이미 있음: $V ($have 회)"
  exit 0
fi

log "시뮬레이터 데모 도구 빌드"
./build.sh simulator >/dev/null
rm -rf "$V" "$V".part*
mkdir -p "$V/episodes"
log "VLA 시범 $EPISODES 회 → ${JOBS}개 shard 병렬 (teacher=$TEACHER)"
base=$((EPISODES / JOBS))
rem=$((EPISODES % JOBS))
pids=()
for j in $(seq 0 $((JOBS - 1))); do
  n="$base"
  [ "$j" -lt "$rem" ] && n=$((n + 1))
  [ "$n" -gt 0 ] || continue
  part="$V.part$j"
  "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos" --out "$part" --episodes "$n" \
    --teacher "$TEACHER" --seed "$((1000 + j))" ${mode[@]+"${mode[@]}"} >"$part.log" 2>&1 &
  pids+=("$!")
done
# shard 로그에서 진행률을 읽어 콘솔에 표시한다.
start_ts=$(date +%s)
while :; do
  alive=0
  xsum=0
  for j in $(seq 0 $((JOBS - 1))); do
    kill -0 "${pids[$j]}" 2>/dev/null && alive=1
    # 데모 도구는 끝에만 로그를 찍으므로, 생성된 회차 디렉터리 수를 직접 센다.
    n="$(find "$V.part$j/episodes" -mindepth 1 -maxdepth 1 -type d 2>/dev/null | wc -l || true)"
    xsum=$((xsum + n))
  done
  [ "$alive" = "0" ] && break
  elapsed=$(( $(date +%s) - start_ts ))
  pct=0
  [ "$EPISODES" -gt 0 ] && pct=$((100 * xsum / EPISODES))
  printf '\r[vla] %d/%d (%d%%) %dm%02ds' "$xsum" "$EPISODES" "$pct" \
    "$((elapsed / 60))" "$((elapsed % 60))"
  sleep 2
done
printf '\n'
ok=1
for pid in "${pids[@]}"; do
  wait "$pid" || ok=0
done
if [ "$ok" != "1" ]; then
  echo "[make-vla-data] shard 실패 — $V.part*.log" >&2
  exit 1
fi

"$P" - "$V" "$JOBS" <<'PY'
import json
import shutil
import sys
from pathlib import Path

root = Path(sys.argv[1])
jobs = int(sys.argv[2])
episodes_dir = root / "episodes"
episodes_dir.mkdir(parents=True, exist_ok=True)
rows = []
for j in range(jobs):
    shard = Path(str(root) + f".part{j}")
    index = shard / "episodes.jsonl"
    if not index.exists():
        continue
    for line in index.read_text().splitlines():
        if not line.strip():
            continue
        meta = json.loads(line)
        old = meta["episode"]
        new = f"s{j}_{old}"
        src = shard / "episodes" / old
        dst = episodes_dir / new
        if src.exists():
            shutil.move(str(src), str(dst))
        meta["episode"] = new
        rows.append(meta)
    shutil.rmtree(shard, ignore_errors=True)
(root / "episodes.jsonl").write_text(
    "\n".join(json.dumps(r, ensure_ascii=False) for r in rows) + "\n")
print(f"[merge] {root}: {len(rows)}회")
PY

log "완료: $(wc -l < "$V/episodes.jsonl") 회"
du -sh "$V" 2>/dev/null || true
