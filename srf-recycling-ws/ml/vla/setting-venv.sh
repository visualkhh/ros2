#!/usr/bin/env bash
# SmolVLA 학습 · 추론 서버 전용 venv (ml/vla/.venv). lerobot 이 torch 를 묶어 ml/.venv 와 따로 둔다. uv 필요.
#   ./ml/vla/setting-venv.sh
# 쓰는 곳: ml/vla/train-smolvla.sh (pa200 학습), ml/vla/serve_smolvla.py (:8766 /act). 설치 안내: documents/setup.md
set -euo pipefail
cd "$(dirname "$0")/../.."
command -v uv >/dev/null || { echo "uv 가 없다: curl -LsSf https://astral.sh/uv/install.sh | sh" >&2; exit 1; }
uv venv ml/vla/.venv --python 3.12
uv pip install --python ml/vla/.venv/bin/python "lerobot[smolvla]==0.7.0" "torch==2.15.0" "torchvision==0.29.2" \
  --extra-index-url https://download.pytorch.org/whl/cu128 --index-strategy unsafe-best-match
ml/vla/.venv/bin/python -c "import torch, lerobot; print('[vla venv] torch', torch.__version__, 'cuda', torch.cuda.is_available(), 'lerobot', lerobot.__version__)"
