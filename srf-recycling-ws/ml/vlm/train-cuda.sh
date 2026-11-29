#!/usr/bin/env bash
# Ubuntu + NVIDIA CUDA 에서 VLM만 빠르게 학습한다 (Mac 에서 만든 데이터셋을 그대로 복사해서).
#
#   # Mac: 데이터셋 복사 (751MB)
#   rsync -av --progress srf-recycling-ws/artifacts/datasets/v3 \
#       work:~/ros2/srf-recycling-ws/artifacts/datasets/
#
#   # Ubuntu:
#   cd ~/ros2/srf-recycling-ws
#   python3 -m venv ml/vlm/.venv && source ml/vlm/.venv/bin/activate
#   pip install --upgrade pip
#   pip install torch==2.15.0 torchvision --index-url https://download.pytorch.org/whl/cu128
#   pip install -r ml/vlm/requirements.txt
#   ./ml/vlm/train-cuda.sh
#
# 환경변수:
#   VLM_DATA=artifacts/datasets/v3       데이터 폴더
#   VLM_OUT=artifacts/models/vlm/runs/v3-cuda
#   VLM_EPOCHS=4  VLM_ACCUM=8  VLM_RANK=16
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
cd "$ws"
P="${PYTHON:-ml/vlm/.venv/bin/python}"
D="${VLM_DATA:-artifacts/datasets/v3}"
R="${VLM_OUT:-artifacts/models/vlm/runs/v3-cuda}"
EPOCHS="${VLM_EPOCHS:-4}"
ACCUM="${VLM_ACCUM:-8}"
RANK="${VLM_RANK:-16}"

[ -x "$P" ] || { echo "venv 없음: $P — CUDA.md 참고" >&2; exit 1; }
[ -f "$D/train.jsonl" ] || { echo "데이터 없음: $D/train.jsonl — Mac에서 artifacts/datasets/v3 를 복사해라" >&2; exit 1; }

"$P" - <<'PY'
import torch, sys
if not torch.cuda.is_available():
    print("CUDA를 못 쓴다. NVIDIA 드라이버 + CUDA PyTorch(cu128) 확인:", flush=True)
    print("  python -c 'import torch; print(torch.__version__, torch.version.cuda)'", flush=True)
    sys.exit(1)
print("CUDA", torch.cuda.get_device_name(0),
      f"{torch.cuda.get_device_properties(0).total_memory / 1e9:.1f} GB", flush=True)
PY

# Mac 에서 만든 절대 경로(/Users/...)를 이 머신의 데이터 경로로 바꾼다.
"$P" - <<'PY'
import json, os, pathlib
data = pathlib.Path(os.environ.get("VLM_DATA", "artifacts/datasets/v3")).resolve()
for name in ("train", "val", "test"):
    path = data / f"{name}.jsonl"
    if not path.exists():
        continue
    rows = []
    for line in path.read_text().splitlines():
        row = json.loads(line)
        image = str(row.get("image", ""))
        for marker in (f"/artifacts/datasets/{data.name}/", f"/{data.name}/"):
            if marker in image:
                row["image"] = str(data / image.split(marker, 1)[1])
                break
        rows.append(json.dumps(row, ensure_ascii=False))
    path.write_text("\n".join(rows) + "\n")
print("dataset:", data, flush=True)
PY

mkdir -p "$R"
"$P" ml/vlm/train.py --data "$D/train.jsonl" --val "$D/val.jsonl" --out "$R" \
    --epochs "$EPOCHS" --device cuda --accum "$ACCUM" --rank "$RANK"
"$P" ml/vlm/evaluate.py --data "$D/test.jsonl" --model "$R/merged" --records "$R/test.jsonl" | tee "$R/test.txt"

echo
echo "끝. 모델: $R/merged"
echo "서버:  SRF_RECYCLING_WS_VLM_MODEL=$PWD/$R/merged ./run-vlm-server.sh"
