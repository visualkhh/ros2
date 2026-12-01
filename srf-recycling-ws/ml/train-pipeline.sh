#!/usr/bin/env bash
# VLM → VLA 전체를 순서대로 학습한다. 각 단계는 개별 스크립트로도 돌릴 수 있다.
#
#   ./ml/train-pipeline.sh
#   VERSION=v4 VLM_DEVICE=auto VLA_DEVICE=auto VLA_EPISODES=400 ./ml/train-pipeline.sh
#   FORCE=1 VERSION=v4 ./ml/train-pipeline.sh      # 데이터도 새로 생성
#
# 개별 실행:
#   ./ml/make-vlm-data.sh   ./ml/train-vlm.sh
#   ./ml/make-vla-data.sh   ./ml/train-vla.sh
#
# 공통: ml/.venv (./ml/setting-venv.sh), 장치 auto = CUDA → MPS → CPU
# 산출물: artifacts/ml/{vlm,vla}/runs/<VERSION>/{merged 또는 head.pt, onnx/, test.txt, report.html}
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
cd "$ws"

VERSION="${VERSION:-v3}"
VLM_DEVICE="${VLM_DEVICE:-auto}"
VLA_DEVICE="${VLA_DEVICE:-auto}"
VLA_EPISODES="${VLA_EPISODES:-200}"
export VERSION VLM_DEVICE VLA_DEVICE VLA_EPISODES

usage() {
  cat <<EOF
사용법: ./ml/train-pipeline.sh [--help]
       VLM 학습 → VLA 학습을 순서대로 실행한다. (괄호는 기본값, = 뒤는 지금 적용값)

  VERSION (기본 v3) = $VERSION
  VLM_DEVICE (기본 auto) = $VLM_DEVICE
  VLA_DEVICE (기본 auto) = $VLA_DEVICE
  VLA_EPISODES (기본 200) = $VLA_EPISODES
  FORCE (기본 0) = ${FORCE:-0}   1이면 데이터/데모를 다시 생성

그 밖의 값은 개별 스크립트와 같다:
  VLM_EPOCHS, VLM_LIMIT, VLM_ACCUM, VLM_RANK
  VLA_EPOCHS, VLA_BATCH, VLA_LR, VLA_VAL_RATIO, VLA_TEST_RATIO

예:
  ./ml/train-pipeline.sh
  VLM_EPOCHS=2 ./ml/train-pipeline.sh
  VERSION=v4 VLA_EPISODES=400 ./ml/train-pipeline.sh
EOF
}

for arg in "$@"; do
  case "$arg" in
    -h|--help) usage; exit 0 ;;
    *) echo "알 수 없는 인자: $arg — 환경변수로 설정하세요. (--help 참고)" >&2; exit 2 ;;
  esac
done

log() { echo "[train-pipeline $(date '+%m-%d %H:%M')] $*"; }
log "1/2 VLM (data → train → test → ONNX)"
"$ws/ml/train-vlm.sh"
log "2/2 VLA (demos → features → head → test → ONNX)"
"$ws/ml/train-vla.sh"
log "끝. AI 서버는 ONNX가 있으면 자동으로 ONNX를 쓴다 (없으면 pt/CUDA)."
