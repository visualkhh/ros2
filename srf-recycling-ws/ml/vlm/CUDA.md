# Training the VLM on an NVIDIA GPU (Ubuntu)

**Goal**: generate data on any PC, then move only the training to a CUDA PC to finish quickly. (A job that takes hours on CPU becomes much shorter on GPU.)

## 1. Environment (CUDA PC)

```bash
cd ~/ros2/srf-recycling-ws
./ml/setting-venv.sh --cuda      # ml/.venv + torch cu128 (override with TORCH_INDEX_URL) + onnxruntime-gpu + ml/requirements.txt
ml/.venv/bin/python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

Without `nvidia-smi` the script falls back to CPU (same as `--cpu`).

## 2. Moving the data

```bash
rsync -av srf-recycling-ws/artifacts/datasets/vlm/v3 <CUDA-PC>:~/ros2/srf-recycling-ws/artifacts/datasets/vlm/
```

Image paths inside the jsonl are absolute paths on the PC that generated them. On start, `train-cuda.sh` keeps only the part after `…/artifacts/datasets/vlm/<folder>/` and **rewrites them to this PC's paths**.

## 3. Training

```bash
./ml/vlm/train-cuda.sh
#   VLM_DATA=artifacts/datasets/vlm/v3   VLM_OUT=artifacts/ml/vlm/runs/v3-cuda
#   VLM_EPOCHS=4  VLM_ACCUM=8  VLM_RANK=16  VLM_DEVICE=auto
```

What it does: check CUDA → fix paths → `train.py` → `evaluate.py` (test) → `<VLM_OUT>/{adapter,merged,metrics.csv,report.html,test.txt}`.
It does not build ONNX — if needed: `ml/.venv/bin/python ml/vlm/export_onnx.py --model <VLM_OUT>/merged --out <VLM_OUT>/onnx`.

## 4. Serving

```bash
SRF_RECYCLING_WS_VLM_MODEL=$PWD/artifacts/ml/vlm/runs/v3-cuda/merged ./run-vlm-server.sh    # :8766, curl http://127.0.0.1:8766/health
```

If `artifacts/models/vlm/` contains any ONNX folder, `run-vlm.sh` uses it first → to use the torch model, that folder must not exist, or `SRF_RECYCLING_WS_VLM_ONNX` must be empty and no name given.
