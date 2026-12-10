#!/usr/bin/env bash
# 조교 시험장: vla_demos --pick-only --eval (영상 없이) 를 코어 전부로 돌려 구간별 성공률 표 (ml/vla/teacher_report.py).
#   ./ml/vla/teacher-eval.sh                      # 2400 회
#   N=600 OUT=/tmp/te ./ml/vla/teacher-eval.sh    # teacher=ml/vla/teacher.json (VLA_TEACHER 로 바꾼다)
#   WALL_RATIO=1 N=960 OUT=/tmp/tw ./ml/vla/teacher-eval.sh   # 벽 옆 회차만 (teacher 의 pick_wall_ratio 를 바꿔 $OUT/teacher.json 으로)
#   VLA_POLICY=http://127.0.0.1:8767/act/smolvla-pick-v1/015000 N=480 JOBS=8 OUT=/tmp/pe ./ml/vla/teacher-eval.sh   # 조교 대신 pick 모델 (tools/vla_server.py, 먼저 POST /load/<run>/<step>) — 같은 자리 뽑기 · 같은 표
set -euo pipefail
cd "$(dirname "$0")/../.."
source ./paths.sh
N="${N:-2400}"
JOBS="${JOBS:-$(nproc)}"
OUT="${OUT:-artifacts/datasets/vla/teacher-eval}"
TEACHER="${VLA_TEACHER:-ml/vla/teacher.json}"
rm -rf "$OUT" "$OUT".part*
mkdir -p "$OUT/logs"
if [ -n "${WALL_RATIO:-}" ]; then
  python3 -c 'import json, sys; t = json.load(open(sys.argv[1])); t["pick_wall_ratio"] = float(sys.argv[2]); json.dump(t, open(sys.argv[3], "w"), indent=1)' \
    "$TEACHER" "$WALL_RATIO" "$OUT/teacher.json"
  TEACHER="$OUT/teacher.json"
fi
for j in $(seq 0 $((JOBS - 1))); do
  n=$((N / JOBS + (j < N % JOBS ? 1 : 0)))
  [ "$n" -gt 0 ] || continue
  "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos" --pick-only ${VLA_POLICY:+--policy "$VLA_POLICY"} $([ -z "${VLA_POLICY:-}" ] && echo --eval) --out "$OUT.part$j" --episodes "$n" \
    --teacher "$TEACHER" --seed "$((2000 + j))" >"$OUT/logs/$j.log" 2>&1 &
done
wait
cat "$OUT".part*/episodes.jsonl >"$OUT/episodes.jsonl"
rm -rf "$OUT".part*
python3 ml/vla/teacher_report.py "$OUT/episodes.jsonl" | tee "$OUT/report.md"
