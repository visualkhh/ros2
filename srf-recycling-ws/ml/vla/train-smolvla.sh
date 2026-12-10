#!/usr/bin/env bash
# SmolVLA 학습 파이프라인 (pa200): 시범 → LeRobot 변환 → 추가 학습. tmux 안에서 돌린다 (연결이 끊겨도 계속).
#   VERSION=v11 STEPS=20000 ./ml/vla/train-smolvla.sh                      # pick (집기만, vla_demos --pick-only 시범), BATCH=auto (남은 GPU 메모리로)
#   VERSION=v10 FORMAT=v10 ./ml/vla/train-smolvla.sh                       # 옛 꼴 (카메라 3 · state 13 · action 8)
set -euo pipefail
cd "$(dirname "$0")/../.."
VERSION="${VERSION:-v11}"
FORMAT="${FORMAT:-pick}"
STEPS="${STEPS:-20000}"
BATCH="${BATCH:-auto}"
if [ "$BATCH" = "auto" ]; then
  # 잰 값 (pa200 RTX 5060 8 GB, pick 꼴 카메라 2 장 640x360): torch 1.35 GB + 0.2 GB/샘플 (16 → 4.6 GB · 24 → 6.2 GB, 둘 다 ~21 샘플/s).
  # 남은 GPU 메모리 (검출 서버 등이 쓰는 것 뺀) 에서 CUDA 문맥 · 여유 1.2 GB 를 빼고. shortcut: v10 꼴 (카메라 3) 은 샘플이 더 크다 — 그때는 BATCH 를 손으로
  free_mb=$(nvidia-smi --query-gpu=memory.free --format=csv,noheader,nounits | head -1)
  BATCH=$(( (free_mb - 1200 - 1350) / 200 ))
  [ "$BATCH" -gt 64 ] && BATCH=64
  [ "$BATCH" -lt 4 ] && { echo "GPU 메모리가 모자란다 (남은 ${free_mb} MB)" >&2; exit 1; }
  echo "[train-smolvla] BATCH=auto → $BATCH (남은 GPU ${free_mb} MB)"
fi
SRC="artifacts/datasets/vla/$VERSION"
DST="artifacts/datasets/vla/$VERSION-lerobot"
RUN="artifacts/ml/vla/runs/smolvla-$VERSION"
P=ml/vla/.venv/bin
# 데이터 읽기 일꾼: 코어 수까지, 단 RAM 으로 (일꾼 하나 ~0.75 GB — 24 개면 30 GB 중 26 GB 를 써 검출 서버까지 위험했다). 8 GB 는 남긴다
WORKERS="${WORKERS:-$(awk -v n="$(nproc)" '/MemAvailable/ {w = int(($2 / 1024 - 8192) / 1024); print (w > n ? n : (w < 2 ? 2 : w))}' /proc/meminfo)}"
echo "[train-smolvla] WORKERS=$WORKERS"
export HF_HOME="$PWD/artifacts/ml/hf-cache"
[ -f "$DST/meta/info.json" ] || { rm -rf "$DST"; $P/python ml/vla/to_lerobot.py "$SRC" --out "$DST" --format "$FORMAT"; }
# 카메라 이름 → smolvla_base 의 camera1~3 (serve_smolvla.RENAMES 와 같게): realsense = 손목, depth = 깊이 (v10 은 pi = 차체 도)
if [ "$FORMAT" = "v10" ]; then
  RENAME='{"observation.images.realsense": "observation.images.camera1", "observation.images.pi": "observation.images.camera2", "observation.images.depth": "observation.images.camera3"}'
else
  RENAME='{"observation.images.realsense": "observation.images.camera1", "observation.images.depth": "observation.images.camera2"}'
fi
$P/lerobot-train --policy.path=lerobot/smolvla_base --policy.push_to_hub=false --policy.device=cuda \
  --dataset.repo_id=local/srf_pick --dataset.root="$DST" \
  --rename_map="$RENAME" \
  --batch_size="$BATCH" --steps="$STEPS" --save_freq=2000 --log_freq=100 --num_workers="$WORKERS" \
  --output_dir="$RUN" --job_name="smolvla-$VERSION"
