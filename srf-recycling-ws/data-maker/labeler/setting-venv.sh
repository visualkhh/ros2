#!/usr/bin/env bash
# data-maker/labeler 전용 Python 환경을 만든다.
#
#   ./data-maker/labeler/setting-venv.sh                 # auto: NVIDIA 있으면 CUDA, 없으면 CPU
#   ./data-maker/labeler/setting-venv.sh --cpu
#   ./data-maker/labeler/setting-venv.sh --cuda
#   ./data-maker/labeler/setting-venv.sh --with-sam      # SAM1(segment-anything) 추가
#   ./data-maker/labeler/setting-venv.sh --with-sam2     # SAM2(facebookresearch/sam2) 추가
#
# torch/transformers 는 ml/.venv 것을 .pth 로 재사용한다 (디스크 절약).
# ml/.venv 가 없으면 labeler venv 안에 torch/transformers 까지 설치한다.
#
# 설치 후:
#   ./data-maker/labeler/run-labeler.sh
#   SAM2_CHECKPOINT=... SAM2_CONFIG=... ./data-maker/labeler/run-labeler.sh
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
venv="${SRF_LABELER_VENV:-$here/.venv}"
ml_venv="$ws/ml/.venv"
python="${PYTHON:-python3.12}"
mode="auto"
with_sam=0
with_sam2=0

while [ $# -gt 0 ]; do
  case "$1" in
    --cpu) mode="cpu" ;;
    --cuda) mode="cuda" ;;
    --auto) mode="auto" ;;
    --with-sam) with_sam=1 ;;
    --with-sam2) with_sam2=1; with_sam=1 ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "모르는 인자: $1 (--auto|--cuda|--cpu|--with-sam|--with-sam2)" >&2; exit 2 ;;
  esac
  shift
done

if [ "$mode" = "auto" ]; then
  if [ "$(uname -s)" = "Linux" ] && command -v nvidia-smi >/dev/null 2>&1 && nvidia-smi >/dev/null 2>&1; then
    mode="cuda"
  else
    mode="cpu"
  fi
fi
if [ "$mode" = "cuda" ] && ! command -v nvidia-smi >/dev/null 2>&1; then
  echo "[labeler] NVIDIA/CUDA 없음 → CPU fallback"
  mode="cpu"
fi

if [ ! -x "$python" ] && ! command -v "$python" >/dev/null 2>&1; then
  echo "[labeler] $python 이 없다. PYTHON=python3 로 지정하거나 3.12를 설치한다." >&2
  exit 1
fi

free_gb=$(df -Pk "$ws" | awk 'NR==2 {printf "%.1f", $4/1024/1024}')
echo "[labeler] venv: $venv"
echo "[labeler] 남은 디스크: ${free_gb} GB"
if awk "BEGIN {exit !($free_gb < 2.0)}"; then
  echo "[labeler] 경고: 디스크가 2GB 미만이다. SAM2 모델(수백 MB)을 받기 전에 정리하라." >&2
fi

if [ ! -x "$venv/bin/python" ]; then
  "$python" -m venv "$venv"
fi
"$venv/bin/python" -m pip install --upgrade pip >/dev/null
pip_install() { "$venv/bin/python" -m pip install "$@"; }
pyver="$("$venv/bin/python" -c 'import sys; print(f"python{sys.version_info.major}.{sys.version_info.minor}")')"
site="$venv/lib/$pyver/site-packages"
mkdir -p "$site"

if [ -d "$ml_venv/lib/$pyver/site-packages" ]; then
  echo "[labeler] ml/.venv 재사용: $ml_venv/lib/$pyver/site-packages"
  echo "$ml_venv/lib/$pyver/site-packages" > "$site/_ml_venv.pth"
else
  echo "[labeler] ml/.venv 가 없다 → torch/transformers 도 labeler venv 에 설치한다"
  if [ "$mode" = "cuda" ]; then
    index="${TORCH_INDEX_URL:-https://download.pytorch.org/whl/cu128}"
    pip_install torch torchvision --index-url "$index"
  elif [ "$(uname -s)" = "Linux" ]; then
    pip_install torch torchvision --index-url https://download.pytorch.org/whl/cpu
  else
    pip_install torch torchvision
  fi
  pip_install "transformers>=4.38" pillow numpy tqdm pyyaml
fi

echo "[labeler] YOLO (ultralytics) — torch 는 ml/.venv 것을 쓴다 (.pth)"
pip_install ultralytics

if [ "$with_sam" = 1 ]; then
  echo "[labeler] SAM1 (segment-anything)"
  pip_install segment-anything
fi
if [ "$with_sam2" = 1 ]; then
  echo "[labeler] SAM2 (facebookresearch/sam2) — 실패하면 SAM1 로 쓸 수 있다"
  pip_install hydra-core iopath
  tmp_sam2="$(mktemp -d)"
  if command -v git >/dev/null 2>&1 && git clone --depth 1 --quiet https://github.com/facebookresearch/sam2.git "$tmp_sam2/sam2"; then
    # build isolation 을 끄고 --no-deps 로 설치한다 (torch 는 .pth/venv 것을 쓴다).
    if ! pip_install --no-build-isolation --no-deps "$tmp_sam2/sam2"; then
      echo "[labeler] SAM2 설치 실패. 수동: git clone ... && $venv/bin/python -m pip install --no-build-isolation --no-deps <clone>" >&2
    fi
  else
    echo "[labeler] SAM2 git clone 실패 (git/네트워크 확인)" >&2
  fi
  rm -rf "$tmp_sam2"
fi

"$venv/bin/python" - <<'PY'
import sys
try:
    import torch
    print(f"[labeler] torch {torch.__version__} cuda={torch.cuda.is_available()}")
except Exception as error:
    print(f"[labeler] torch 없음: {error}")
try:
    import transformers
    print(f"[labeler] transformers {transformers.__version__}")
except Exception as error:
    print(f"[labeler] transformers 없음: {error}")
try:
    import ultralytics
    print(f"[labeler] ultralytics {ultralytics.__version__}")
except Exception as error:
    print(f"[labeler] ultralytics 없음: {error}")
for name in ("sam2", "segment_anything"):
    try:
        __import__(name)
        print(f"[labeler] {name} 사용 가능")
    except Exception:
        pass
PY

echo
echo "완료."
echo "  ./data-maker/labeler/run-labeler.sh"
echo "  SAM2_CHECKPOINT=artifacts/models/sam2/sam2.1_hiera_tiny.pt \\"
echo "  SAM2_CONFIG=configs/sam2.1/sam2.1_hiera_t.yaml ./data-maker/labeler/run-labeler.sh"
echo
echo "체크포인트 예:"
echo "  SAM2 tiny: https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt"
echo "  SAM1 vit_b: https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth"
