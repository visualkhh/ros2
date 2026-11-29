# Ubuntu + NVIDIA GPU 로 VLM 학습

Mac CPU 학습은 8,000장 × 4 epoch 에 약 8시간 걸린다. **RTX 5060(CUDA)** 에서는 같은 데이터를 훨씬 빠르게 돌린다.

## 0. 준비물
- Ubuntu + NVIDIA 드라이버 (`nvidia-smi` 정상)
- Python 3.12
- Mac에서 만든 데이터셋 `srf-recycling-ws/artifacts/datasets/v3` (751MB, 8000 train / 400 val / 100 test)

## 1. 데이터 복사 (Mac에서)
```bash
rsync -av --progress srf-recycling-ws/artifacts/datasets/v3 \
    work:~/ros2/srf-recycling-ws/artifacts/datasets/
```
USB/클라우드면 `artifacts/datasets/v3` 폴더를 같은 위치에 두면 된다.
JSONL 안의 이미지 경로는 Mac 절대 경로라서, 학습 스크립트가 **현재 머신 경로로 자동 수정**한다.

## 2. CUDA PyTorch + venv (Ubuntu)
```bash
cd ~/ros2/srf-recycling-ws
git pull
python3 -m venv ml/vlm/.venv
source ml/vlm/.venv/bin/activate
pip install --upgrade pip
# RTX 50 시리즈(Blackwell, sm_120)는 CUDA 12.8 빌드가 필요하다.
pip install torch==2.15.0 torchvision --index-url https://download.pytorch.org/whl/cu128
pip install -r ml/vlm/requirements.txt

python -c "import torch; print(torch.__version__, torch.version.cuda, torch.cuda.is_available(), torch.cuda.get_device_name(0))"
```
`torch.cuda.is_available()`가 False거나 커널 이미지 오류가 나면:
```bash
pip install --pre torch torchvision --index-url https://download.pytorch.org/whl/nightly/cu128
```

## 3. 학습
```bash
cd ~/ros2/srf-recycling-ws
./ml/vlm/train-cuda.sh
```
- 결과: `artifacts/models/vlm/runs/v3-cuda/{adapter,merged,report.html,metrics.csv,test.txt}`
- 진행 로그: `s/샘플`, epoch 마다 `판단 정답률 (select/hold)`.
- 8,000장 × 4 epoch, RTX 5060이면 보통 **20~40분** (CPU 이미지 전처리가 일부 병목).

## 4. 서버로 띄우기
```bash
SRF_RECYCLING_WS_VLM_MODEL=$PWD/artifacts/models/vlm/runs/v3-cuda/merged ./run-vlm-server.sh
# 상태: curl http://127.0.0.1:8766/health
```
로봇/Mac이 이 PC의 VLM을 쓰게 하려면:
```bash
export SRF_RECYCLING_WS_VLM_URL=http://<이-PC-IP>:8766/query
```

## 5. 모델을 Mac으로 가져오기
```bash
# Ubuntu → Mac
rsync -av artifacts/models/vlm/runs/v3-cuda/merged \
    mac:~/ros2/srf-recycling-ws/artifacts/models/vlm/runs/v3-cuda/
```
Mac에서:
```bash
SRF_RECYCLING_WS_VLM_MODEL=$PWD/artifacts/models/vlm/runs/v3-cuda/merged ./run-vlm-server.sh
```

## 참고
- `--device cuda`는 `ml/vlm/train.py` 기본 지원이다. 스크립트가 자동으로 넘긴다.
- 학습 데이터/모델은 git에 올리지 않는다 (`artifacts/datasets`, `artifacts/models` ignore).
- select가 여전히 `absent`로 쏠리면 속도가 아니라 **데이터/프롬프트/라벨** 문제다. `test.txt`의 유형별 판단 정답률과 bbox IoU를 먼저 본다.
