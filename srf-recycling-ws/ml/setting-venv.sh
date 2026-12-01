#!/usr/bin/env bash
# ml 공통 Python venv(ml/.venv)를 만든다. VLM/VLA/서버 sidecar가 같이 쓴다.
#
#   ./ml/setting-venv.sh            # auto: NVIDIA(CUDA) 있으면 cu128, 없으면 CPU
#   ./ml/setting-venv.sh --cuda     # CUDA 강제 (없으면 CPU fallback)
#   ./ml/setting-venv.sh --cpu      # CPU 강제
#
# 환경변수:
#   PYTHON=python3.12                  # 기본 python3.12
#   TORCH_INDEX_URL=...                # CUDA wheel index (기본 cu128)
#   UV=0                               # uv 대신 python -m venv/pip 사용
#
# 설치 후: source ml/.venv/bin/activate
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/.." && pwd)"
venv="$ws/ml/.venv"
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
  echo "[venv] NVIDIA/CUDA 없음 → CPU fallback"
  mode="cpu"
fi

if [ ! -x "$python" ] && ! command -v "$python" >/dev/null 2>&1; then
  echo "[venv] $python 이 없다. PYTHON=python3 로 지정하거나 3.12를 설치한다." >&2
  exit 1
fi

use_uv=1
if [ "${UV:-1}" = "0" ] || ! command -v uv >/dev/null 2>&1; then
  use_uv=0
fi

if [ "$use_uv" = "1" ]; then
  echo "[venv] uv venv $venv ($python)"
  uv venv "$venv" --python "$python"
  pip_install() { uv pip install --python "$venv/bin/python" "$@"; }
else
  echo "[venv] python -m venv $venv ($python)"
  "$python" -m venv "$venv"
  "$venv/bin/python" -m pip install --upgrade pip
  pip_install() { "$venv/bin/python" -m pip install "$@"; }
fi

if [ "$mode" = "cuda" ]; then
  index="${TORCH_INDEX_URL:-https://download.pytorch.org/whl/cu128}"
  echo "[venv] torch CUDA wheel ($index)"
  pip_install torch torchvision --index-url "$index"
  echo "[venv] onnxruntime-gpu"
  pip_install onnxruntime-gpu
else
  if [ "$(uname -s)" = "Linux" ]; then
    echo "[venv] torch CPU wheel (download.pytorch.org/whl/cpu)"
    pip_install torch torchvision --index-url https://download.pytorch.org/whl/cpu
  else
    echo "[venv] torch PyPI wheel (macOS/MPS 포함)"
    pip_install torch torchvision
  fi
  echo "[venv] onnxruntime (CPU)"
  pip_install onnxruntime
fi

echo "[venv] ml/requirements.txt"
pip_install -r "$ws/ml/requirements.txt"

"$venv/bin/python" - <<'PY'
import torch
try:
    import transformers
    tv = transformers.__version__
except Exception:
    tv = "?"
print(f"[venv] torch {torch.__version__}  cuda={torch.cuda.is_available()}"
      + (f"  gpu={torch.cuda.get_device_name(0)}" if torch.cuda.is_available() else "")
      + f"  transformers={tv}")
PY
echo
echo "완료. 활성화: source ml/.venv/bin/activate"
echo "AI 서버: ./run-ai-servers.sh"
