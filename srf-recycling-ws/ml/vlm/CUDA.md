# VLM 을 NVIDIA GPU (Ubuntu) 에서 학습하기

**목표**: 데이터는 어느 PC 에서 만들든, 학습만 CUDA PC 로 옮겨 빨리 끝낸다. (CPU 로는 수 시간 걸리는 일을 GPU 로 줄인다.)

## 1. 환경 (CUDA PC)

```bash
cd ~/ros2/srf-recycling-ws
./ml/setting-venv.sh --cuda      # ml/.venv + torch cu128 (TORCH_INDEX_URL 로 바꾼다) + onnxruntime-gpu + ml/requirements.txt
ml/.venv/bin/python -c "import torch; print(torch.__version__, torch.cuda.is_available())"
```

`nvidia-smi` 가 없으면 스크립트가 CPU 로 내려간다 (`--cpu` 와 같다).

## 2. 데이터 옮기기

```bash
rsync -av srf-recycling-ws/artifacts/datasets/vlm/v3 <CUDA-PC>:~/ros2/srf-recycling-ws/artifacts/datasets/vlm/
```

jsonl 안의 이미지 경로는 만든 PC 의 절대 경로다. `train-cuda.sh` 가 시작할 때 `…/artifacts/datasets/vlm/<폴더>/` 뒤 부분만 남겨 **이 PC 의 경로로 고쳐 쓴다**.

## 3. 학습

```bash
./ml/vlm/train-cuda.sh
#   VLM_DATA=artifacts/datasets/vlm/v3   VLM_OUT=artifacts/ml/vlm/runs/v3-cuda
#   VLM_EPOCHS=4  VLM_ACCUM=8  VLM_RANK=16  VLM_DEVICE=auto
```

하는 일: CUDA 확인 → 경로 고치기 → `train.py` → `evaluate.py` (test) → `<VLM_OUT>/{adapter,merged,metrics.csv,report.html,test.txt}`.
ONNX 는 만들지 않는다 — 필요하면 `ml/.venv/bin/python ml/vlm/export_onnx.py --model <VLM_OUT>/merged --out <VLM_OUT>/onnx`.

## 4. 서버로

```bash
SRF_RECYCLING_WS_VLM_MODEL=$PWD/artifacts/ml/vlm/runs/v3-cuda/merged ./run-vlm-server.sh    # :8766, curl http://127.0.0.1:8766/health
```

`artifacts/models/vlm/` 에 ONNX 폴더가 하나라도 있으면 `run-vlm.sh` 는 그것을 먼저 쓴다 → torch 모델을 쓰려면 그 폴더가 없거나 `SRF_RECYCLING_WS_VLM_ONNX` 를 비워 두고 이름도 주지 않아야 한다.
