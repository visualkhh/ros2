# ml/vlm — SmolVLM2 LoRA 미세조정

개념·서버·한계는 **[VLM.md](VLM.md)**, NVIDIA GPU 에서 학습하는 법은 [CUDA.md](CUDA.md). 여기는 파일과 실행법만.
**지금 엔진은 VLM 을 부르지 않는다** (물체 찾기는 검출기 `ml/yolo-obb` 가 한다). 학습 코드와 서버(`tools/vlm_server.py`)는 남아 있다.

| 파일 | 하는 일 |
|---|---|
| `make-data.sh` | 시뮬레이터 `srf_recycling_ws_dataset` 로 train/val/test 이미지 + `labels.jsonl` 을 만들고 `vqa.py` 로 질문·답 jsonl 로 바꾼다 |
| `vqa.py` | `labels.jsonl` → `{"image", "task", "question", "answer", "expect", "context"}` 한 줄씩 (detect 과제 + 라벨에 `steps` 가 있으면 step 과제) |
| `train.py` | LoRA 학습 (`ml/common/smol.py` 의 베이스 `HuggingFaceTB/SmolVLM2-500M-Video-Instruct`). 체크포인트 · 이어 학습 · `metrics.csv` · `report.html`, 끝나면 `<out>/merged` |
| `merge.py` | `<run>/adapter` 를 베이스에 합쳐 `<run>/merged` 를 다시 만든다 |
| `evaluate.py` | test 채점 (detect 정밀도·재현율 IoU≥0.5, step 이 있으면 첫 step 정답률). torch `--model` 또는 ONNX `--onnx` |
| `export_onnx.py` | `vision_encoder.onnx` · `embed_tokens.onnx` · `decoder_model_merged.onnx` + 프로세서 (공식 SmolVLM2 ONNX 와 같은 이름), `--check IMAGE` 로 torch 답과 비교 |
| `train.sh` | 데이터(없으면) → 학습 → test → ONNX 를 차례로. `--help` 에 환경변수 |
| `train-cuda.sh` | 다른 PC(CUDA)로 옮긴 데이터셋으로 학습만 ([CUDA.md](CUDA.md)) |
| `test_vqa.py` | `vqa.py` 시험 |
| `smol.py` · `report.py` | `ml/common/` 의 것을 가져오는 얇은 껍데기 |
| `stop.sh` | 학습 · 데이터 생성 멈추기 (`ml/stop-vlm.sh`) |

```bash
./ml/setting-venv.sh                       # ml/.venv
VERSION=v3 ./ml/vlm/train.sh               # artifacts/datasets/vlm/v3 → artifacts/ml/vlm/runs/v3/{merged,onnx,test.txt,report.html}
```

주요 환경변수 (`train.sh`): `VERSION`(v3) · `VLM_EPOCHS`(4) · `VLM_BATCH`(6) · `VLM_ACCUM`(1) · `VLM_RANK`(16) · `VLM_TRAIN_COUNT`(4000) · `VLM_VAL_COUNT` · `VLM_TEST_COUNT`(300) · `VLM_DEVICE`(auto) · `VLM_BASE_MODEL` · `FORCE`(데이터 다시).

단계별로:

```bash
P=ml/.venv/bin/python; D=artifacts/datasets/vlm/v3; R=artifacts/ml/vlm/runs/v3
$P ml/vlm/vqa.py $D/train --out $D/train.jsonl --seed 1
$P ml/vlm/train.py --data $D/train.jsonl --val $D/val.jsonl --out $R --epochs 4
$P ml/vlm/evaluate.py --data $D/test.jsonl --model $R/merged --records $R/test.jsonl
$P ml/vlm/export_onnx.py --model $R/merged --out $R/onnx
```

서버가 고를 수 있게 하려면 ONNX 폴더를 `artifacts/models/vlm/<이름>/` 에 둔다 (링크도 된다) → [VLM.md](VLM.md) §3.
