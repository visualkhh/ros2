#!/usr/bin/env bash
# labeler 로 만든 학습 데이터셋(train/val/test) → VLM 학습 질문·답(jsonl).
#
#   ./data-maker/make-vlm-data.sh artifacts/datasets/data-maker/v1
#   SEED=3 ./data-maker/make-vlm-data.sh artifacts/datasets/data-maker/v1
#   FORCE=1 ./data-maker/make-vlm-data.sh ...      # 이미 있으면 지우고 다시
#
# 1) srf_recycling_ws_real_steps: 라벨의 보이는 물체 → 엔진과 같은 step_prompt / rule_steps 로 step 샘플
# 2) ml/vlm/vqa.py: step 샘플 + detect 샘플 → {train,val,test}.jsonl
# 결과: <데이터셋>-vlm/{train,val,test}.jsonl  (ml/vlm/train.py --data 로 쓴다)
# 데이터셋은 labeler 의 "학습 데이터 만들기" 버튼(또는 data-maker/labeler/export.py)이 만든 것.
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
cd "$ws"
source ./paths.sh

src="${1:?사용: $0 <데이터셋 폴더, 예: artifacts/datasets/data-maker/v1>}"
src="${src%/}"
out="${src}-vlm"
seed="${SEED:-1}"
bin="${SRF_RECYCLING_WS_BUILD_DIR}/srf_recycling_ws_real_steps"
py="${PYTHON:-ml/.venv/bin/python}"

[ -d "$src/train" ] || { echo "데이터셋이 아니다 (train/ 없음): $src" >&2; exit 1; }
[ -x "$py" ] || { echo "venv 없음: $py — ./ml/setting-venv.sh" >&2; exit 1; }
if [ ! -x "$bin" ]; then
  echo "[make-vlm-data] 변환 도구 빌드"
  cmake -S . -B "$SRF_RECYCLING_WS_BUILD_DIR" >/dev/null
  cmake --build "$SRF_RECYCLING_WS_BUILD_DIR" --target srf_recycling_ws_real_steps -j "$(nproc 2>/dev/null || echo 2)" >/dev/null
fi
if [ -e "$out/train.jsonl" ]; then
  [ "${FORCE:-0}" = "1" ] || { echo "이미 있다: $out (FORCE=1 로 다시 만든다)" >&2; exit 1; }
  rm -rf "$out"
fi
for split in train val test; do
  mkdir -p "$out/$split"
  "$bin" --in "$src/$split/labels.jsonl" --out "$out/$split/labels.jsonl" --seed "$seed"
  "$py" ml/vlm/vqa.py "$out/$split" --out "$out/$split.jsonl" --seed "$seed"
done
echo
echo "완료: $out/{train,val,test}.jsonl"
echo "학습 (시뮬 데이터 없이 실사진만, 기존 VLM 에서 이어서): ml/vlm/train.py --data $out/train.jsonl --val $out/val.jsonl --model <기존 runs/.../merged> --out artifacts/ml/vlm/runs/<이름>"
