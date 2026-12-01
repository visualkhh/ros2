#!/usr/bin/env bash
# Ubuntu + NVIDIA CUDA 에서 VLM만 빠르게 학습한다 (Mac 에서 만든 데이터셋을 그대로 복사해서).
#
#   # Mac: 데이터셋 복사 (751MB)
#   rsync -av --progress srf-recycling-ws/artifacts/datasets/vlm/v3 \
#       work:~/ros2/srf-recycling-ws/artifacts/datasets/vlm/
#
#   # Ubuntu:
#   cd ~/ros2/srf-recycling-ws
#   ./ml/setting-venv.sh --cuda       # ml/.venv + torch cu128 + ml/requirements.txt
#   source ml/.venv/bin/activate
#   ./ml/vlm/train-cuda.sh
#
# 환경변수:
#   VLM_DATA=artifacts/datasets/vlm/v3       데이터 폴더
#   VLM_OUT=artifacts/ml/vlm/runs/v3-cuda
#   VLM_EPOCHS=4  VLM_ACCUM=8  VLM_RANK=16
# sh(dash)로 실행하면 bash로 다시 실행한다 (pipefail 등 bash 문법).
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ws="$(cd "$here/../.." && pwd)"
cd "$ws"
P="${PYTHON:-ml/.venv/bin/python}"
D="${VLM_DATA:-artifacts/datasets/vlm/v3}"
R="${VLM_OUT:-artifacts/ml/vlm/runs/v3-cuda}"
EPOCHS="${VLM_EPOCHS:-4}"
ACCUM="${VLM_ACCUM:-8}"
RANK="${VLM_RANK:-16}"

[ -x "$P" ] || { echo "venv 없음: $P — ./ml/setting-venv.sh 참고" >&2; exit 1; }
[ -f "$D/train.jsonl" ] || { echo "데이터 없음: $D/train.jsonl — Mac에서 artifacts/datasets/vlm/v3 를 복사해라" >&2; exit 1; }

"$P" - <<'PY'
import torch, sys
if not torch.cuda.is_available():
    print("CUDA를 못 쓴다 → train.py --device auto 가 CPU로 fallback한다.", flush=True)
    print("  GPU를 쓰려면 NVIDIA 드라이버 + torch cu128 (./ml/setting-venv.sh --cuda)", flush=True)
else:
    print("CUDA", torch.cuda.get_device_name(0),
          f"{torch.cuda.get_device_properties(0).total_memory / 1e9:.1f} GB", flush=True)
PY

# Mac 에서 만든 절대 경로(/Users/...)를 이 머신의 데이터 경로로 바꾼다.
"$P" - <<'PY'
import json, os, pathlib
data = pathlib.Path(os.environ.get("VLM_DATA", "artifacts/datasets/vlm/v3")).resolve()
for name in ("train", "val", "test"):
    path = data / f"{name}.jsonl"
    if not path.exists():
        continue
    rows = []
    for line in path.read_text().splitlines():
        row = json.loads(line)
        image = str(row.get("image", ""))
        for marker in (f"/artifacts/datasets/vlm/{data.name}/", f"/{data.name}/"):
            if marker in image:
                row["image"] = str(data / image.split(marker, 1)[1])
                break
        rows.append(json.dumps(row, ensure_ascii=False))
    path.write_text("\n".join(rows) + "\n")
print("dataset:", data, flush=True)
PY

mkdir -p "$R"
"$P" ml/vlm/train.py --data "$D/train.jsonl" --val "$D/val.jsonl" --out "$R" \
    --epochs "$EPOCHS" --device "${VLM_DEVICE:-auto}" --accum "$ACCUM" --rank "$RANK"
"$P" ml/vlm/evaluate.py --data "$D/test.jsonl" --model "$R/merged" --records "$R/test.jsonl" | tee "$R/test.txt"

echo
echo "끝. 모델: $R/merged"
echo "서버:  SRF_RECYCLING_WS_VLM_MODEL=$PWD/$R/merged ./run-vlm-server.sh"
