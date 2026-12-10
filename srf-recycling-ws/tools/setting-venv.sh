#!/usr/bin/env bash
# tools AI sidecar 서버 전용 venv(tools/.venv)를 만든다. ml/.venv 는 건드리지 않는다.
#
#   ./tools/setting-venv.sh            # auto: NVIDIA(CUDA) 있으면 cu128, 없으면 CPU
#   ./tools/setting-venv.sh --cuda     # CUDA 강제 (없으면 CPU fallback)
#   ./tools/setting-venv.sh --cpu      # CPU 강제
#
# 환경변수:
#   PYTHON=python3.12                  # 기본 python3.12
#   TORCH_INDEX_URL=...                # CUDA wheel index (기본 cu128)
#   UV=0                               # uv 대신 python -m venv/pip 사용
#
# 설치 후: source tools/.venv/bin/activate
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
venv="$ws/tools/.venv"
requirements="$ws/tools/requirements.txt"
python="${PYTHON:-python3.12}"
mode="auto"

while [ $# -gt 0 ]; do
  case "$1" in
    --cpu) mode="cpu" ;;
    --cuda) mode="cuda" ;;
    --auto) mode="auto" ;;
    -h|--help) sed -n '2,/^set -euo/p' "$0" | sed '$d' | sed 's/^# \{0,1\}//'; exit 0 ;;
    *) echo "모르는 인자: $1 (--auto|--cuda|--cpu)" >&2; exit 2 ;;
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
  echo "[tools venv] NVIDIA/CUDA 없음 → CPU fallback"
  mode="cpu"
fi

if [ ! -x "$python" ] && ! command -v "$python" >/dev/null 2>&1; then
  echo "[tools venv] $python 이 없다. PYTHON=python3 로 지정하거나 3.12를 설치한다." >&2
  exit 1
fi

use_uv=1
if [ "${UV:-1}" = "0" ] || ! command -v uv >/dev/null 2>&1; then
  use_uv=0
fi

if [ "$use_uv" = "1" ]; then
  echo "[tools venv] uv venv $venv ($python)"
  uv venv "$venv" --python "$python"
  pip_install() { uv pip install --python "$venv/bin/python" "$@"; }
else
  echo "[tools venv] python -m venv $venv ($python)"
  "$python" -m venv "$venv"
  "$venv/bin/python" -m pip install --upgrade pip
  pip_install() { "$venv/bin/python" -m pip install "$@"; }
fi

if [ "$mode" = "cuda" ]; then
  index="${TORCH_INDEX_URL:-https://download.pytorch.org/whl/cu128}"
  echo "[tools venv] torch CUDA wheel ($index)"
  pip_install torch torchvision --index-url "$index"
  echo "[tools venv] onnxruntime-gpu"
  pip_install onnxruntime-gpu
  # 최신 onnxruntime-gpu 는 CUDA 13 을 요구하는데 torch 는 CUDA 12 라 CPU 로 내려간다 → CUDA 12 빌드를 따로 둔다
  # (ml/common/devices.py use_cuda12_onnxruntime 이 있으면 먼저 쓴다. git 에 없다 — 장비마다 이 스크립트로 깐다)
  echo "[tools venv] onnxruntime-gpu 1.26.0 (CUDA 12) → tools/.ort-cuda12"
  pip_install --target "$ws/tools/.ort-cuda12" --no-deps onnxruntime-gpu==1.26.0
else
  if [ "$(uname -s)" = "Linux" ]; then
    echo "[tools venv] torch CPU wheel (download.pytorch.org/whl/cpu)"
    pip_install torch torchvision --index-url https://download.pytorch.org/whl/cpu
  else
    echo "[tools venv] torch PyPI wheel (macOS/MPS 포함)"
    pip_install torch torchvision
  fi
  echo "[tools venv] onnxruntime (CPU)"
  pip_install onnxruntime
fi

echo "[tools venv] tools/requirements.txt"
pip_install -r "$requirements"

"$venv/bin/python" - <<'PY'
import torch
try:
    import transformers
    tv = transformers.__version__
except Exception:
    tv = "?"
print(f"[tools venv] torch {torch.__version__}  cuda={torch.cuda.is_available()}"
      + (f"  gpu={torch.cuda.get_device_name(0)}" if torch.cuda.is_available() else "")
      + f"  transformers={tv}")
PY
echo
echo "완료. 활성화: source tools/.venv/bin/activate"
echo "AI 서버: ./run-ai-servers.sh"
