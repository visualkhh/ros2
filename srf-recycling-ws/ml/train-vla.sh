#!/usr/bin/env bash
# VLA head만 학습·평가·ONNX export 한다. (VLM은 train-vlm.sh 산출물의 merged 사용)
#
#   ./ml/train-vla.sh
#   VERSION=v4 VLA_EPISODES=400 VLA_EPOCHS=60 ./ml/train-vla.sh
#   VLA_DEVICE=cpu ./ml/train-vla.sh
#
# 시범이 없으면 시뮬레이터 데모 생성기로 만든다. 특징 추출은 VLM(auto: CUDA→MPS→CPU),
# 헤드 학습은 같은 장치. 평가는 회차 단위 test split(없으면 val fallback).
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
cd "$ws"
source ./paths.sh

VERSION="${VERSION:-v3}"
VLA_DEVICE="${VLA_DEVICE:-auto}"
VLA_EPISODES="${VLA_EPISODES:-200}"
VLA_EPOCHS="${VLA_EPOCHS:-40}"
VLA_BATCH="${VLA_BATCH:-256}"
VLA_LR="${VLA_LR:-1e-3}"
VLA_VAL_RATIO="${VLA_VAL_RATIO:-0.1}"
VLA_TEST_RATIO="${VLA_TEST_RATIO:-0.1}"
# 특징 추출 프로세스 수. auto = 남은 GPU 메모리 / 1.8GB (1~4), GPU 가 없으면 1
VLA_FEATURE_JOBS="${VLA_FEATURE_JOBS:-auto}"
VLM_MODEL="${VLM_MODEL:-artifacts/ml/vlm/runs/$VERSION/merged}"
V="${VLA_DATA:-artifacts/datasets/vla/$VERSION}"
H="${VLA_OUT:-artifacts/ml/vla/runs/$VERSION}"
P="${PYTHON:-ml/.venv/bin/python}"

usage() {
  cat <<EOF
사용법: ./ml/train-vla.sh [--help]
       (환경변수로 설정한다. 괄호 안은 기본값, = 뒤는 지금 적용값)

  VERSION (기본 v3) = $VERSION
  VLA_DEVICE (기본 auto) = $VLA_DEVICE        auto|cuda|cpu|mps (auto: CUDA→MPS→CPU)
  VLA_EPISODES (기본 200) = $VLA_EPISODES      시범(데모) 회차 수 (없을 때만 생성)
  VLA_EPOCHS (기본 40) = $VLA_EPOCHS
  VLA_BATCH (기본 256) = $VLA_BATCH
  VLA_LR (기본 1e-3) = $VLA_LR
  VLA_FEATURE_JOBS (기본 auto) = $VLA_FEATURE_JOBS   특징 추출 병렬 수 (auto: 남은 GPU 메모리 / 1.8GB, 1~4)
  VLA_VAL_RATIO (기본 0.1) = $VLA_VAL_RATIO
  VLA_TEST_RATIO (기본 0.1) = $VLA_TEST_RATIO
  VLA_DATA_JOBS (기본 2) = ${VLA_DATA_JOBS:-2}   데모 생성 프로세스 수
  VLM_MODEL = $VLM_MODEL   # feature 추출기 (바뀌면 features.npz 자동 재계산)
  VLA_DATA = $V
  VLA_OUT = $H
  FORCE (기본 0) = ${FORCE:-0}               1이면 데모를 지우고 다시 생성
  PYTHON = $P

예:
  ./ml/train-vla.sh
  VLA_EPOCHS=20 VLA_BATCH=512 ./ml/train-vla.sh
  VLA_EPISODES=400 VLA_DATA_JOBS=3 ./ml/train-vla.sh
  VLA_DEVICE=cpu ./ml/train-vla.sh
EOF
}

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    *) echo "알 수 없는 인자: $arg — 환경변수로 설정하세요. (--help 참고)" >&2; exit 2 ;;
  esac
done

[ -x "$P" ] || { echo "venv 없음: $P — ./ml/setting-venv.sh" >&2; exit 1; }
[ -f "$VLM_MODEL/config.json" ] || { echo "VLM merged 없음: $VLM_MODEL — 먼저 ./ml/train-vlm.sh" >&2; exit 1; }
log() { echo "[train-vla $(date '+%m-%d %H:%M')] $*"; }

# 1) VLA 시범 (없거나 부족할 때만 생성)
"$ws/ml/make-vla-data.sh"

# 2) VLM 특징 (회차 features.npz, 있으면 건너뛴다)
log "VLA 특징 (VLM $VLM_MODEL, device=$VLA_DEVICE)"
jobs="$VLA_FEATURE_JOBS"
if [ "$jobs" = auto ]; then
  free_mb="$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits 2>/dev/null | head -1 || true)"
  [[ "$free_mb" =~ ^[0-9]+$ ]] || free_mb=0
  jobs=$(( ${free_mb:-0} / 1800 )); [ "$jobs" -lt 1 ] && jobs=1; [ "$jobs" -gt 4 ] && jobs=4
fi
log "특징 프로세스 $jobs 개 (--shard K/$jobs)"
pids=()
for ((k = 0; k < jobs; k++)); do
  "$P" ml/vla/features.py "$V" --vlm "$VLM_MODEL" --device "$VLA_DEVICE" --shard "$k/$jobs" &
  pids+=($!)
done
for pid in "${pids[@]}"; do wait "$pid"; done  # 하나라도 실패하면 set -e 로 멈춘다

# 3) 헤드 학습
if [ ! -f "$H/head.pt" ]; then
  log "VLA 학습 ${VLA_EPOCHS}에폭 → $H (device=$VLA_DEVICE)"
  "$P" ml/vla/train.py "$V" --out "$H" --epochs "$VLA_EPOCHS" --batch "$VLA_BATCH" --lr "$VLA_LR" \
    --val-ratio "$VLA_VAL_RATIO" --test-ratio "$VLA_TEST_RATIO" --device "$VLA_DEVICE"
fi

# 4) test 채점 (test 가 비면 val 로 명시)
if [ ! -f "$H/test.txt" ]; then
  log "VLA test 채점"
  if ! "$P" ml/vla/evaluate.py "$V" --head "$H/head.pt" --split test --device "$VLA_DEVICE" > "$H/test.txt" 2>&1; then
    log "test 회차 없음/실패 → val 로 채점 (test 점수 아님)"
    "$P" ml/vla/evaluate.py "$V" --head "$H/head.pt" --split val --device "$VLA_DEVICE" | tee -a "$H/test.txt"
  else
    tail -8 "$H/test.txt"
  fi
fi

# 5) head ONNX (서버·배포용, pt 대신)
if [ ! -f "$H/onnx/vla_head.onnx" ]; then
  log "VLA ONNX export → $H/onnx"
  "$P" ml/vla/export_onnx.py --head "$H/head.pt" --out "$H/onnx"
fi

log "끝: VLA=$H/head.pt ONNX=$H/onnx/vla_head.onnx"
log "서버: SRF_RECYCLING_WS_VLA_HEAD=$PWD/$H/head.pt (또는 SRF_RECYCLING_WS_VLA_ONNX=$PWD/$H/onnx/vla_head.onnx)"
