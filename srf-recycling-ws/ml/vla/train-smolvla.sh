#!/usr/bin/env bash
# SmolVLA 학습 파이프라인 (pa200): 시범 → LeRobot 변환 → 추가 학습. tmux 안에서 돌린다 (연결이 끊겨도 계속).
#   VERSION=v11 STEPS=20000 BATCH=16 ./ml/vla/train-smolvla.sh            # pick (집기만, vla_demos --pick-only 시범)
#   VERSION=v10 FORMAT=v10 ./ml/vla/train-smolvla.sh                       # 옛 꼴 (카메라 3 · state 13 · action 8)
set -euo pipefail
cd "$(dirname "$0")/../.."
VERSION="${VERSION:-v11}"
FORMAT="${FORMAT:-pick}"
STEPS="${STEPS:-20000}"
BATCH="${BATCH:-16}"
SRC="artifacts/datasets/vla/$VERSION"
DST="artifacts/datasets/vla/$VERSION-lerobot"
RUN="artifacts/ml/vla/runs/smolvla-$VERSION"
P=ml/vla/.venv/bin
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
  --batch_size="$BATCH" --steps="$STEPS" --save_freq=2000 --log_freq=100 --num_workers="$(nproc)" \
  --output_dir="$RUN" --job_name="smolvla-$VERSION"
