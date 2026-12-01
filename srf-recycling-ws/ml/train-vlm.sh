#!/usr/bin/env bash
# VLM만 학습·평가·ONNX export 한다. (VLA는 train-vla.sh)
#
#   ./ml/train-vlm.sh
#   VERSION=v4 VLM_TRAIN_COUNT=8000 VLM_EPOCHS=4 ./ml/train-vlm.sh
#   VLM_DEVICE=cpu ./ml/train-vlm.sh
#
# 데이터가 없으면 시뮬레이터 데이터셋 생성기로 만든다 (train/val/test 시드 분리).
# 장치 auto: CUDA → MPS(Apple) → CPU. ONNX는 runs/<VERSION>/onnx 에 낸다.
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
cd "$ws"
source ./paths.sh

export PYTORCH_CUDA_ALLOC_CONF="${PYTORCH_CUDA_ALLOC_CONF:-expandable_segments:True}"

VERSION="${VERSION:-v3}"
VLM_DEVICE="${VLM_DEVICE:-auto}"
VLM_WORKERS="${VLM_WORKERS:-8}"
VLM_EPOCHS="${VLM_EPOCHS:-4}"
VLM_ACCUM="${VLM_ACCUM:-1}"
VLM_BATCH="${VLM_BATCH:-6}"
VLM_AMP="${VLM_AMP:-auto}"
VLM_RANK="${VLM_RANK:-16}"
VLM_TRAIN_COUNT="${VLM_TRAIN_COUNT:-4000}"
VLM_VAL_COUNT="${VLM_VAL_COUNT:-300}"
VLM_TEST_COUNT="${VLM_TEST_COUNT:-300}"
VLM_LIMIT="${VLM_LIMIT:-0}"
VLM_SAVE_EVERY="${VLM_SAVE_EVERY:-100}"
VLM_KEEP_CHECKPOINTS="${VLM_KEEP_CHECKPOINTS:-30}"
VLM_RESUME="${VLM_RESUME:-auto}"
VLM_BASE_MODEL="${VLM_BASE_MODEL:-HuggingFaceTB/SmolVLM2-256M-Video-Instruct}"
P="${PYTHON:-ml/.venv/bin/python}"
D="${VLM_DATA:-artifacts/datasets/vlm/$VERSION}"
R="${VLM_OUT:-artifacts/ml/vlm/runs/$VERSION}"

usage() {
  cat <<EOF
사용법: ./ml/train-vlm.sh [--help]
       (환경변수로 설정한다. 괄호 안은 기본값, = 뒤는 지금 적용값)

  VERSION (기본 v3) = $VERSION
  VLM_DEVICE (기본 auto) = $VLM_DEVICE        auto|cuda|cpu|mps (auto: CUDA→MPS→CPU)
  VLM_WORKERS (기본 8) = $VLM_WORKERS         이미지 전처리 worker 수 (0=메인 프로세스)
  VLM_BATCH (기본 6) = $VLM_BATCH             GPU로 한 번에 보내는 샘플 수
  VLM_AMP (기본 auto) = $VLM_AMP              auto|bf16|none (CUDA autocast)
  VLM_EPOCHS (기본 4) = $VLM_EPOCHS
  VLM_ACCUM (기본 1) = $VLM_ACCUM             기울기 누적 (batch × accum)
  VLM_RANK (기본 16) = $VLM_RANK              LoRA rank
  VLM_LIMIT (기본 0=전체) = $VLM_LIMIT        앞에서 N문항만 (빠른 확인)
  VLM_SAVE_EVERY (기본 100) = $VLM_SAVE_EVERY  optimizer step마다 체크포인트 (0=끄기)
  VLM_KEEP_CHECKPOINTS (기본 30) = $VLM_KEEP_CHECKPOINTS  최근 N개만 유지 (0=전부)
  VLM_RESUME (기본 auto) = $VLM_RESUME        auto|step|epoch|none
  VLM_TRAIN_COUNT (기본 4000) = $VLM_TRAIN_COUNT   데이터가 없을 때만 사용
  VLM_VAL_COUNT (기본 300) = $VLM_VAL_COUNT
  VLM_TEST_COUNT (기본 300) = $VLM_TEST_COUNT
  VLM_DATA = $D
  VLM_OUT = $R
  VLM_BASE_MODEL = $VLM_BASE_MODEL
  FORCE (기본 0) = ${FORCE:-0}               1이면 데이터를 지우고 다시 생성
  PYTHON = $P

예:
  ./ml/train-vlm.sh
  VLM_EPOCHS=2 ./ml/train-vlm.sh
  VLM_LIMIT=8000 VLM_EPOCHS=2 ./ml/train-vlm.sh
  VLM_DEVICE=cpu ./ml/train-vlm.sh
EOF
}

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    *) echo "알 수 없는 인자: $arg — 환경변수로 설정하세요. (--help 참고)" >&2; exit 2 ;;
  esac
done

[ -x "$P" ] || { echo "venv 없음: $P — ./ml/setting-venv.sh" >&2; exit 1; }
log() { echo "[train-vlm $(date '+%m-%d %H:%M')] $*"; }

# 1) 데이터 (없을 때만 생성)
"$ws/ml/make-vlm-data.sh"

# 2) VLM LoRA 학습 (adapter/epoch.txt 가 있으면 이어서)
if [ ! -f "$R/merged/config.json" ]; then
  log "VLM 학습 ${VLM_EPOCHS}에폭 → $R (device=$VLM_DEVICE)"
  log "진행: tail -f $R/metrics.csv  ·  $R/report.html (브라우저 자동 새로고침)"
  "$P" ml/vlm/train.py --data "$D/train.jsonl" --val "$D/val.jsonl" --out "$R" \
    --model "$VLM_BASE_MODEL" --epochs "$VLM_EPOCHS" --batch "$VLM_BATCH" --accum "$VLM_ACCUM" --rank "$VLM_RANK" \
    --limit "$VLM_LIMIT" --save-every "$VLM_SAVE_EVERY" --keep-checkpoints "$VLM_KEEP_CHECKPOINTS" \
    --resume "$VLM_RESUME" --workers "$VLM_WORKERS" --amp "$VLM_AMP" --device "$VLM_DEVICE"
fi

# 3) test 채점 (최종 점수)
if [ ! -f "$R/test.txt" ]; then
  log "VLM test 채점 → $R/test.txt"
  "$P" ml/vlm/evaluate.py --data "$D/test.jsonl" --model "$R/merged" --device "$VLM_DEVICE" \
    --records "$R/test.jsonl" 2>&1 | grep -v "transformers\]" | tee "$R/test.txt"
fi

# 4) ONNX (서버·배포용)
if [ ! -f "$R/onnx/decoder_model_merged.onnx" ]; then
  log "VLM ONNX export → $R/onnx"
  "$P" ml/vlm/export_onnx.py --model "$R/merged" --out "$R/onnx"
fi

log "끝: VLM=$R/merged ONNX=$R/onnx"
log "서버: SRF_RECYCLING_WS_VLM_MODEL=$PWD/$R/merged (또는 SRF_RECYCLING_WS_VLM_ONNX=$PWD/$R/onnx)"
