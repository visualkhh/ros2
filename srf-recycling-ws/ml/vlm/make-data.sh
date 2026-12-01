#!/usr/bin/env bash
# VLM 학습 데이터(train/val/test)를 시뮬레이터에서 만든다. (라벨은 vqa.py가 자동 생성)
#
#   ./ml/make-vlm-data.sh
#   VERSION=v4 VLM_TRAIN_COUNT=8000 ./ml/make-vlm-data.sh
#   VLM_DATA_JOBS=4 ./ml/make-vlm-data.sh       # CPU 병렬 생성
#   FORCE=1 ./ml/make-vlm-data.sh               # 기존 데이터 지우고 다시 생성
#
# 결과: artifacts/datasets/vlm/<VERSION>/{train,val,test}/ (images + labels.jsonl)
#       artifacts/datasets/vlm/<VERSION>/{train,val,test}.jsonl (질문·답)
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
cd "$ws"
source ./paths.sh

VERSION="${VERSION:-v3}"
D="${VLM_DATA:-artifacts/datasets/vlm/$VERSION}"
TRAIN_COUNT="${VLM_TRAIN_COUNT:-4000}"
VAL_COUNT="${VLM_VAL_COUNT:-300}"
TEST_COUNT="${VLM_TEST_COUNT:-300}"
FORCE="${FORCE:-0}"
P="${PYTHON:-ml/.venv/bin/python}"
NPROC="$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
DEFAULT_JOBS=$((NPROC / 8))
[ "$DEFAULT_JOBS" -lt 1 ] && DEFAULT_JOBS=1
[ "$DEFAULT_JOBS" -gt 4 ] && DEFAULT_JOBS=4
JOBS="${VLM_DATA_JOBS:-$DEFAULT_JOBS}"

[ -x "$P" ] || { echo "venv 없음: $P — ./ml/setting-venv.sh" >&2; exit 1; }
log() { echo "[make-vlm-data $(date '+%m-%d %H:%M')] $*"; }

need_build=0
for split in train val test; do
  if [ "$FORCE" = "1" ] || [ ! -f "$D/$split.jsonl" ] || [ ! -d "$D/$split/images" ]; then
    need_build=1
  fi
done
if [ "$need_build" = "1" ]; then
  log "시뮬레이터 데이터셋 도구 빌드"
  ./build.sh simulator >/dev/null
fi

merge_shards() {
  local split="$1" jobs="$2"
  "$P" - "$D/$split" "$jobs" <<'PY'
import json
import shutil
import sys
from pathlib import Path

root = Path(sys.argv[1])
jobs = int(sys.argv[2])
images = root / "images"
images.mkdir(parents=True, exist_ok=True)
rows = []
for j in range(jobs):
    shard = Path(str(root) + f".part{j}")
    labels = shard / "labels.jsonl"
    if not labels.exists():
        continue
    for line in labels.read_text().splitlines():
        if not line.strip():
            continue
        row = json.loads(line)
        src = Path(row["image"])
        if not src.is_absolute():
            src = shard / src
        dst = images / f"p{j}_{src.name}"
        shutil.copy2(src, dst)
        row["image"] = str(dst.relative_to(root))
        rows.append(row)
    shutil.rmtree(shard, ignore_errors=True)
(root / "labels.jsonl").write_text(
    "\n".join(json.dumps(r, ensure_ascii=False) for r in rows) + "\n")
print(f"[merge] {root}: {len(rows)}장")
PY
}

for spec in "train $TRAIN_COUNT 11 1" "val $VAL_COUNT 99 2" "test $TEST_COUNT 123 3"; do
  set -- $spec
  split=$1 count=$2 seed=$3 vqa_seed=$4
  if [ "$FORCE" = "1" ]; then
    rm -rf "$D/$split" "$D/$split.jsonl" "$D/$split".part*
  fi
  if [ -f "$D/$split.jsonl" ] && [ -d "$D/$split/images" ]; then
    log "$split: 이미 있음 ($(wc -l < "$D/$split.jsonl") 문항)"
    continue
  fi
  jobs="$JOBS"
  [ "$count" -lt "$jobs" ] && jobs="$count"
  [ "$jobs" -lt 1 ] && jobs=1
  log "$split: ${count}장 → ${jobs}개 shard 병렬 (scene seed=$seed, vqa seed=$vqa_seed)"
  rm -rf "$D/$split" "$D/$split.jsonl" "$D/$split".part*
  mkdir -p "$D/$split"
  base=$((count / jobs))
  rem=$((count % jobs))
  pids=()
  for j in $(seq 0 $((jobs - 1))); do
    n="$base"
    [ "$j" -lt "$rem" ] && n=$((n + 1))
    [ "$n" -gt 0 ] || continue
    part="$D/$split.part$j"
    "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_dataset" --out "$part" --count "$n" \
      --seed "$((seed * 1000 + j + 1))" >"$part.log" 2>&1 &
    pids+=("$!")
  done
  # shard 로그에서 진행률을 읽어 콘솔에 표시한다.
  start_ts=$(date +%s)
  while :; do
    alive=0
    xsum=0
    for j in $(seq 0 $((jobs - 1))); do
      kill -0 "${pids[$j]}" 2>/dev/null && alive=1
      # 데이터셋 도구는 끝에만 로그를 찍으므로, 생성된 이미지 수를 직접 센다.
      n="$(find "$D/$split.part$j/images" -maxdepth 1 -type f 2>/dev/null | wc -l || true)"
      xsum=$((xsum + n))
    done
    [ "$alive" = "0" ] && break
    elapsed=$(( $(date +%s) - start_ts ))
    pct=0
    [ "$count" -gt 0 ] && pct=$((100 * xsum / count))
    printf '\r[%s] %d/%d (%d%%) %dm%02ds' "$split" "$xsum" "$count" "$pct" \
      "$((elapsed / 60))" "$((elapsed % 60))"
    sleep 2
  done
  printf '\n'
  ok=1
  for pid in "${pids[@]}"; do
    wait "$pid" || ok=0
  done
  if [ "$ok" != "1" ]; then
    echo "[make-vlm-data] $split shard 실패 — $D/$split.part*.log" >&2
    exit 1
  fi
  merge_shards "$split" "$jobs"
  log "$split 라벨 생성 (vqa)"
  "$P" ml/vlm/vqa.py "$D/$split" --out "$D/$split.jsonl" --seed "$vqa_seed"
done

log "완료: $D (jobs=$JOBS)"
du -sh "$D" 2>/dev/null || true
for split in train val test; do
  [ -f "$D/$split.jsonl" ] && log "  $split: $(wc -l < "$D/$split.jsonl") 문항"
done
