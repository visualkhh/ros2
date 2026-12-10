#!/usr/bin/env bash
# 검출기(detector) 학습용 시뮬레이터 데이터를 **data-maker 세션 양식**으로 만든다.
# 생성기는 simulator/tools/dataset.cpp. labeler 가 그대로 읽고, export.py 로 학습 데이터셋을 만든다.
#
#   ./data-maker/engines/engine-simulator-detector/run.sh
#   VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
#   SESSION=sim_v13_custom JOBS=4 ./data-maker/engines/engine-simulator-detector/run.sh
#   FORCE=1 ./data-maker/engines/engine-simulator-detector/run.sh     # 기존 세션을 지우고 다시
#   DEPTH=0 ./data-maker/engines/engine-simulator-detector/run.sh     # 깊이 영상을 남기지 않는다 (기본 1)
#
# 결과: artifacts/data-maker/engines/<엔진 이름>/<SESSION>/
#   session.json · frames.jsonl · labels.jsonl
#   <phase>/rs_color/*.png | <phase>/pi_color/*.png     (phase 01~08 train, 09 val, 10 test)
#   <phase>/rs_depth/*.png                              (DEPTH=1: 16비트 mm, 0 = 없음 · 실기 D435 처럼 왼쪽 IR 자리 640x360 · 87° → color 와 픽셀이 안 맞는다)
#   <phase>/rs_depth_aligned/*.png                      (DEPTH=1: color 에 맞춘 깊이, ROS aligned_depth_to_color 처럼 · 빈 곳 0)
#     labels.jsonl "depth" · "depth_aligned" · "depth_camera" (fx·fy·cx·cy · color_from_depth t·r) / frames.jsonl "rs_depth" · "rs_depth_aligned"
#   labels.jsonl 물체마다 "polygon": 보이는 윤곽 [[x,y],...] (원본 픽셀) · 카메라 내부값은 "camera" (fx·fy·cx·cy)
#
# labeler:  ./data-maker/labeler/run-labeler.sh       (세션 목록에 뜬다)
# 학습셋:   data-maker/labeler/export.py --session artifacts/data-maker/engines/engine-simulator-detector/<SESSION> \
#             --out artifacts/datasets/data-maker/<이름> --all
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../../.." && pwd)"
cd "$ws"
source ./paths.sh

VERSION="${VERSION:-v1}"
SESSION="${SESSION:-sim_$VERSION}"
ENGINE="${ENGINE_NAME:-engine-simulator-detector}"
S="${DATA_MAKER_DIR:-artifacts/data-maker}/engines/$ENGINE/$SESSION"
TRAIN_COUNT="${TRAIN_COUNT:-4000}"
VAL_COUNT="${VAL_COUNT:-300}"
TEST_COUNT="${TEST_COUNT:-300}"
FORCE="${FORCE:-0}"
DEPTH="${DEPTH:-1}"
NPROC="$(nproc 2>/dev/null || getconf _NPROCESSORS_ONLN 2>/dev/null || echo 4)"
DEFAULT_JOBS=$((NPROC / 8))
[ "$DEFAULT_JOBS" -lt 1 ] && DEFAULT_JOBS=1
[ "$DEFAULT_JOBS" -gt 4 ] && DEFAULT_JOBS=4
JOBS="${JOBS:-$DEFAULT_JOBS}"
BIN="$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_dataset"
P="${PYTHON:-ml/.venv/bin/python}"

log() { echo "[engine-simulator-detector $(date '+%m-%d %H:%M')] $*"; }

[ -x "$P" ] || { echo "venv 없음: $P — ./ml/setting-venv.sh" >&2; exit 1; }
[ -x "$BIN" ] || { log "시뮬레이터 데이터셋 도구 빌드"; ./build.sh simulator >/dev/null; }

if [ -e "$S" ]; then
  [ "$FORCE" = "1" ] || { echo "이미 있다: $S (FORCE=1 로 다시 만든다)" >&2; exit 1; }
  log "기존 세션 지운다: $S"
  rm -rf "$S"
fi
mkdir -p "$S/.work"

# phase 이름은 export.py 의 스텝 분할 규칙을 따른다: 정렬된 phase 중 9번째(09) = val, 10번째(10) = test.
TRAIN_PHASES=(01_sim 02_sim 03_sim 04_sim 05_sim 06_sim 07_sim 08_sim)
VAL_PHASE=09_sim
TEST_PHASE=10_sim
depth_arg=()
[ "$DEPTH" = "1" ] && depth_arg=(--depth)

for spec in "train $TRAIN_COUNT 11" "val $VAL_COUNT 99" "test $TEST_COUNT 123"; do
  set -- $spec
  split=$1 count=$2 seed=$3
  jobs="$JOBS"
  [ "$count" -lt "$jobs" ] && jobs="$count"
  [ "$jobs" -lt 1 ] && jobs=1
  log "$split: ${count}장 → ${jobs}개 shard 병렬 (scene seed=$seed)"
  base=$((count / jobs))
  rem=$((count % jobs))
  pids=()
  for j in $(seq 0 $((jobs - 1))); do
    n="$base"
    [ "$j" -lt "$rem" ] && n=$((n + 1))
    [ "$n" -gt 0 ] || continue
    part="$S/.work/$split.part$j"
    "$BIN" --out "$part" --count "$n" --seed "$((seed * 1000 + j + 1))" ${depth_arg[@]+"${depth_arg[@]}"} >"$part.log" 2>&1 &
    pids+=("$!")
  done
  start_ts=$(date +%s)
  while :; do
    alive=0
    xsum=0
    for j in $(seq 0 $((jobs - 1))); do
      kill -0 "${pids[$j]}" 2>/dev/null && alive=1
      n="$(find "$S/.work/$split.part$j/images" -maxdepth 1 -type f 2>/dev/null | wc -l || true)"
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
    echo "[engine-simulator-detector] $split shard 실패 — $S/.work/$split.part*.log" >&2
    exit 1
  fi
done

log "세션 정리 (labels.jsonl · frames.jsonl · session.json)"
"$P" - "$S" "$VERSION" "$(date -Iseconds)" "$TRAIN_COUNT" "$VAL_COUNT" "$TEST_COUNT" "$JOBS" "$DEPTH" <<'PY'
import json
import math
import shutil
import sys
from datetime import datetime, timezone
from pathlib import Path

session, version, created, train_count, val_count, test_count, jobs, depth_on = sys.argv[1:9]
session = Path(session)
work = session / ".work"
specs = [
    ("train", [f"{i:02d}_sim" for i in range(1, 9)]),
    ("val", ["09_sim"]),
    ("test", ["10_sim"]),
]


def axis_vector(label, obj):
    """물체 긴 축(+yaw)을 화면 픽셀 벡터 (du, dv) 로 투영한다. 화면 +x 오른쪽, +y 아래."""
    cam = label.get("camera")
    if not cam or "world" not in obj or "yaw" not in obj or obj.get("world") is None:
        return None
    t = cam["world_from_optical"]["t"]
    r = cam["world_from_optical"]["r"]  # 3x3 행 우선 (world_from_optical)
    x, y, z = obj["world"]
    z += 0.025
    points = []
    for s in (-0.04, 0.04):
        p = (x + s * math.cos(obj["yaw"]) - t[0], y + s * math.sin(obj["yaw"]) - t[1], z - t[2])
        q = [r[0] * p[0] + r[3] * p[1] + r[6] * p[2],
             r[1] * p[0] + r[4] * p[1] + r[7] * p[2],
             r[2] * p[0] + r[5] * p[1] + r[8] * p[2]]  # Rᵀp
        if q[2] <= 0.02:
            return None
        points.append((cam["fx"] * q[0] / q[2] + cam["cx"], cam["fy"] * q[1] / q[2] + cam["cy"]))
    return points[1][0] - points[0][0], points[1][1] - points[0][1]


def axis_deg(label, obj):
    """누운 물체·박스의 화면 속 긴 축 (원본 픽셀, +x → +y, (-90, 90]). ml/detector/train.py 의 image_axis 와 같은 식."""
    vector = axis_vector(label, obj)
    if vector is None:
        return None
    du, dv = vector
    if math.hypot(du, dv) < 3.0:
        return None
    a = math.degrees(math.atan2(dv, du))
    return ((a + 90.0) % 180.0) - 90.0


def direction4(label, obj):
    """긴 축(+yaw)이 화면에서 향하는 쪽: R(오른쪽) · D(아래) · L(왼쪽) · U(위)."""
    vector = axis_vector(label, obj)
    if vector is None:
        return None
    du, dv = vector
    if math.hypot(du, dv) < 3.0:
        return None
    a = math.degrees(math.atan2(dv, du))
    if -45.0 <= a < 45.0:
        return "R"
    if 45.0 <= a < 135.0:
        return "D"
    if a >= 135.0 or a < -135.0:
        return "L"
    return "U"


labels, frames, steps, counts = [], [], [], {}
index = 0
for split, phases in specs:
    shards = sorted(work.glob(f"{split}.part*"))
    rows = []
    for shard in shards:
        path = shard / "labels.jsonl"
        if not path.exists():
            continue
        rows += [(json.loads(line), shard) for line in path.read_text().splitlines() if line.strip()]
    totals = {phase: sum(1 for i in range(len(rows)) if phases[i % len(phases)] == phase) for phase in phases}
    done = {phase: 0 for phase in phases}
    for i, (label, shard) in enumerate(rows):
        phase = phases[i % len(phases)]
        done[phase] += 1
        camera = "pi_color" if label.get("sensor") == "pi" else "rs_color"
        name = f"{i + 1:06d}.png"
        src = shard / label["image"]
        dst = session / phase / camera / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(src, dst)
        depths = {}  # --depth: depth → rs_depth/ (pi_depth/) · depth_aligned → rs_depth_aligned/, 같은 이름
        for key in ("depth", "depth_aligned"):
            if label.get(key):
                depths[key] = f"{phase}/{camera.replace('_color', '_' + key)}/{name}"
                (session / depths[key]).parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(shard / label[key], session / depths[key])

        objects = []
        for obj in label.get("objects", []):
            # data-maker labeler 양식: 보이고, bbox 가 있고, 30% 넘게 가려지지 않은 물체만.
            if not obj.get("visible") or not obj.get("bbox") or float(obj.get("visible_ratio", 0)) < 0.3:
                continue
            obj = dict(obj)
            obj.setdefault("category", str(obj.get("variant", "")).split("/", 1)[0])
            obj.setdefault("score", 1.0)
            # 누운 물체와 박스(장애물)는 화면 각도가 뜻이 있다. 서 있는 원기둥은 방향이 없다.
            want_axis = bool(obj.get("lying")) or str(obj.get("variant", "")).startswith("obstacle/")
            obj["axis_deg"] = axis_deg(label, obj) if want_axis else None
            direction = direction4(label, obj)
            if direction:
                obj["direction"] = direction
            objects.append(obj)
        row = {k: v for k, v in label.items() if k not in ("image", "depth", "depth_aligned")}
        row["image"] = f"{phase}/{camera}/{name}"
        row.update(depths)
        row["objects"] = objects
        row["source"] = "auto"  # 시뮬레이터 자동 라벨 — labeler 에서 미검수(주황)로 보인다
        labels.append(row)

        index += 1
        robot = label.get("robot", {})
        arm = list(robot.get("arm") or [])
        joints = {f"joint{i + 1}": arm[i] for i in range(min(4, len(arm)))}
        if len(arm) >= 5:  # maker 와 같은 이름 (그리퍼 한 값이 양쪽 손가락)
            joints["gripper_left_joint"] = arm[4]
            joints["gripper_right_joint"] = arm[4]
        frames.append({
            "index": index,
            "phase": phase,
            "phase_title": split,
            "phase_index": int(phase[:2]) - 1,
            "phase_step": done[phase],
            "phase_count": totals[phase],
            "time": created,
            camera: row["image"],
            **{camera.replace("_color", "_" + key): path for key, path in depths.items()},
            "size": {camera: [label.get("width"), label.get("height")]},
            "odom": {"x": robot.get("x"), "y": robot.get("y"), "yaw": robot.get("yaw")},
            "joints": joints,
            "scene": label.get("scene"),
            "source": "engine-simulator-detector",
        })
    counts[split] = len(rows)
    for phase in phases:
        n = sum(1 for r in labels if r["image"].startswith(phase + "/"))
        if n:
            steps.append({"dir": phase, "title": f"{split} {phase[:2]}", "count": n})

(session / "labels.jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in labels))
(session / "frames.jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in frames))
meta = {
    "app": "srf_recycling_ws_engine_detector",
    "created_at": created,
    "source": "simulator",
    "version": version,
    "topics": {"color": "camera/color/image_raw", "pi": "pi_camera/image_raw"},
    "steps": steps,
    "settings": {"train": train_count, "val": val_count, "test": test_count, "jobs": jobs, "depth": depth_on == "1"},
    "counts": counts,
}
(session / "session.json").write_text(json.dumps(meta, ensure_ascii=False, indent=2) + "\n")
shutil.rmtree(work, ignore_errors=True)
print(f"[session] {session}: train {counts.get('train', 0)} · val {counts.get('val', 0)} · test {counts.get('test', 0)} 장")
PY

log "완료: $S"
du -sh "$S" 2>/dev/null || true
log "labeler:  ./data-maker/labeler/run-labeler.sh"
log "학습셋:   data-maker/labeler/export.py --session $S --out artifacts/datasets/data-maker/$SESSION --all"
