#!/usr/bin/env bash
# VLM → VLA 를 처음부터 다시 학습한다 (오래 걸린다. VLM_DEVICE=mps 면 애플 GPU). 이미 끝난 단계는 건너뛴다 → 멈춰도 다시 돌리면 이어서.
#
#   ./ml/train-pipeline.sh            (srf-recycling-ws 에서)
#   VERSION=v4 VLA_EPISODES=200 ./ml/train-pipeline.sh
#
# 단계 (진행·결과는 각 폴더의 report.html, 로그는 artifacts/logs/train-pipeline.log):
#   1) 데이터  artifacts/datasets/$VERSION/{train,val,test}  시드 11 · 99 · 123 (장면·화소 잡음이 안 겹친다)
#              vqa.py 로 질문에 맥락 한 줄 (화면 안 지도 마커) — 엔진 vlm 노드와 같은 형식
#   2) VLM    artifacts/models/vlm/runs/$VERSION  (LoRA attention+MLP, val 로 지켜봄)
#   3) VLM test 채점 → runs/$VERSION/test.txt (최종 점수)
#   4) VLA 시범 artifacts/datasets/vla/$VERSION  (pick·place·press, DART)
#   5) VLA 특징 (얼린 VLM = 2) 의 merged)
#   6) VLA 헤드 artifacts/models/vla/runs/$VERSION  (회차 80/10/10, val 로 고름) → 7) test 채점 → test.txt
# 끝나면 AI 서버가 새 모델을 쓰게: SRF_RECYCLING_WS_VLM_MODEL=… SRF_RECYCLING_WS_VLA_HEAD=… ./run-ai-servers.sh
set -euo pipefail
cd "$(dirname "$0")/.."
source ./paths.sh
VERSION="${VERSION:-v3}"
VLM_EPOCHS="${VLM_EPOCHS:-4}"
VLM_DEVICE="${VLM_DEVICE:-cpu}"  # 애플 실리콘은 mps 가 2배쯤 빠르다
VLA_DEVICE="${VLA_DEVICE:-cpu}"  # VLA 특징(얼린 VLM)도 mps 로 돌릴 수 있다
VLA_EPISODES="${VLA_EPISODES:-200}"
P=ml/vlm/.venv/bin/python
D=artifacts/datasets/$VERSION
R=artifacts/models/vlm/runs/$VERSION
V=artifacts/datasets/vla/$VERSION
H=artifacts/models/vla/runs/$VERSION
mkdir -p artifacts/logs
log() { echo "[train-pipeline $(date '+%m-%d %H:%M')] $*"; }

./build.sh simulator >/dev/null

# 1) 데이터
for split in "train 4000 11 1" "val 300 99 2" "test 300 123 3"; do
  set -- $split
  if [ ! -f "$D/$1.jsonl" ]; then
    log "데이터 $1 ($2장, 시드 $3)"
    "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_dataset" --out "$D/$1" --count "$2" --seed "$3"
    $P ml/vlm/vqa.py "$D/$1" --out "$D/$1.jsonl" --seed "$4"
  fi
done

# 2) VLM
if [ ! -f "$R/merged/config.json" ]; then
  log "VLM 학습 ($VLM_EPOCHS 에폭) → $R/report.html"
  $P ml/vlm/train.py --data "$D/train.jsonl" --val "$D/val.jsonl" --out "$R" --epochs "$VLM_EPOCHS" --device "$VLM_DEVICE"
fi

# 3) VLM test
if [ ! -f "$R/test.txt" ]; then
  log "VLM test 채점"
  $P ml/vlm/evaluate.py --data "$D/test.jsonl" --model "$R/merged" --records "$R/test.jsonl" 2>&1 \
    | grep -v "transformers\]" > "$R/test.txt"
  tail -12 "$R/test.txt"
fi

# 4) VLA 시범
if [ ! -f "$V/episodes.jsonl" ] || [ "$(wc -l < "$V/episodes.jsonl")" -lt "$VLA_EPISODES" ]; then
  rm -rf "$V"
  log "VLA 시범 $VLA_EPISODES 회"
  "$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos" --out "$V" --episodes "$VLA_EPISODES" --seed 1
fi

# 5) VLA 특징 (회차마다 features.npz, 있으면 건너뛴다)
log "VLA 특징 (VLM $R/merged)"
$P ml/vla/features.py "$V" --vlm "$R/merged" --device "$VLA_DEVICE"

# 6) VLA 헤드 → 7) test
if [ ! -f "$H/head.pt" ]; then
  log "VLA 학습 → $H/report.html"
  $P ml/vla/train.py "$V" --out "$H"
fi
if [ ! -f "$H/test.txt" ]; then
  log "VLA test 채점"
  $P ml/vla/evaluate.py "$V" --head "$H/head.pt" | tee "$H/test.txt"
fi
log "끝. AI 서버: SRF_RECYCLING_WS_VLM_MODEL=$PWD/$R/merged SRF_RECYCLING_WS_VLA_HEAD=$PWD/$H/head.pt ./run-ai-servers.sh"
