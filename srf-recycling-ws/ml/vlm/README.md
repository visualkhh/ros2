# ml/vlm — SmolVLM2 LoRA 학습

개념·결과·한계는 **[VLM.md](VLM.md)**. 여기는 파일과 실행법만 적는다.

| 파일 | 하는 일 |
|---|---|
| `vqa.py` | 데이터 공장 `labels.jsonl` → 질문·답 jsonl (step · detect · where). step 의 질문·정답은 공장이 C++ 로 이미 만들었고 여기서는 맥락 한 줄을 붙인다 |
| `train.py` | LoRA 학습 (비전 얼림, 언어 모델 attention, 답 토큰 손실). 체크포인트·이어 학습·`metrics.csv`·`report.html` |
| `evaluate.py` | 첫 step 정답률(유형별) · pick IoU · detect 정밀도/재현율 · where. torch(`--model`) 또는 ONNX(`--onnx`) |
| `export_onnx.py` | 공식 SmolVLM2 와 같은 3개 ONNX (+ torch 와 답 일치 확인 `--check`) |
| `test_vqa.py` | vqa 단위 시험 |
| `../common/smol.py` | 모델 로드·생성 (캐시 `artifacts/ml/vlm/hf-cache`) |

```bash
./ml/setting-venv.sh                 # ml/.venv (CUDA 면 cu128, 아니면 CPU)
./ml/make-vlm-data.sh                # artifacts/datasets/vlm/<VERSION>/  (없을 때만, FORCE=1 이면 다시)
VERSION=v7 ./ml/train-vlm.sh         # 학습 → test.txt → ONNX    (환경변수는 --help)
```

수동으로 단계별로 돌릴 때:

```bash
P=ml/.venv/bin/python; D=artifacts/datasets/vlm/v6; R=artifacts/ml/vlm/runs/v6
$P ml/vlm/vqa.py $D/train --out $D/train.jsonl --seed 1      # val(seed 2) · test(seed 3) 도 같게
$P ml/vlm/train.py --data $D/train.jsonl --val $D/val.jsonl --out $R --epochs 4
$P ml/vlm/evaluate.py --data $D/test.jsonl --model $R/merged --records $R/test.jsonl     # 최종 점수 = test
$P ml/vlm/export_onnx.py --model $R/merged --out $R/onnx
```

학습이 끝난 ONNX 는 `artifacts/models/vlm/<이름>/` 에 링크한다. 서버는 `SRF_RECYCLING_WS_VLM_NAME=<이름> ./run-ai-servers.sh` 로 고르거나 실행 중에 viz AI 패널의 "VLM model" 로 바꾼다.
`CUDA.md` 는 CUDA wheel 설치 메모다.
