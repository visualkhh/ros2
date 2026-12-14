# ml/vlm — SmolVLM2 LoRA fine-tuning

Concepts, server and limits are in **[VLM.md](VLM.md)**; training on an NVIDIA GPU is in [CUDA.md](CUDA.md). This page covers only files and how to run them.
**The engine does not call the VLM today** (object finding is done by the detector `ml/yolo-obb`). The training code and server (`tools/vlm_server.py`) remain.

| File | What it does |
|---|---|
| `make-data.sh` | Generates train/val/test images + `labels.jsonl` with the simulator `srf_recycling_ws_dataset`, then converts them to Q&A jsonl with `vqa.py` |
| `vqa.py` | `labels.jsonl` → one `{"image", "task", "question", "answer", "expect", "context"}` per line (detect task, plus a step task if labels have `steps`) |
| `train.py` | LoRA training (base `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` from `ml/common/smol.py`). Checkpoints · resume · `metrics.csv` · `report.html`; ends with `<out>/merged` |
| `merge.py` | Merges `<run>/adapter` into the base to rebuild `<run>/merged` |
| `evaluate.py` | Scores the test set (detect precision/recall at IoU≥0.5, first-step accuracy if steps exist). torch `--model` or ONNX `--onnx` |
| `export_onnx.py` | `vision_encoder.onnx` · `embed_tokens.onnx` · `decoder_model_merged.onnx` + processor (same names as the official SmolVLM2 ONNX); `--check IMAGE` compares with the torch answer |
| `train.sh` | Data (if missing) → training → test → ONNX in sequence. Env vars in `--help` |
| `train-cuda.sh` | Training only, on a dataset moved to another (CUDA) PC ([CUDA.md](CUDA.md)) |
| `test_vqa.py` | Tests for `vqa.py` |
| `smol.py` · `report.py` | Thin wrappers importing from `ml/common/` |
| `stop.sh` | Stops training and data generation (`ml/stop-vlm.sh`) |

```bash
./ml/setting-venv.sh                       # ml/.venv
VERSION=v3 ./ml/vlm/train.sh               # artifacts/datasets/vlm/v3 → artifacts/ml/vlm/runs/v3/{merged,onnx,test.txt,report.html}
```

Main environment variables (`train.sh`): `VERSION` (v3) · `VLM_EPOCHS` (4) · `VLM_BATCH` (6) · `VLM_ACCUM` (1) · `VLM_RANK` (16) · `VLM_TRAIN_COUNT` (4000) · `VLM_VAL_COUNT` · `VLM_TEST_COUNT` (300) · `VLM_DEVICE` (auto) · `VLM_BASE_MODEL` · `FORCE` (regenerate data).

Step by step:

```bash
P=ml/.venv/bin/python; D=artifacts/datasets/vlm/v3; R=artifacts/ml/vlm/runs/v3
$P ml/vlm/vqa.py $D/train --out $D/train.jsonl --seed 1
$P ml/vlm/train.py --data $D/train.jsonl --val $D/val.jsonl --out $R --epochs 4
$P ml/vlm/evaluate.py --data $D/test.jsonl --model $R/merged --records $R/test.jsonl
$P ml/vlm/export_onnx.py --model $R/merged --out $R/onnx
```

To make it selectable by the server, put the ONNX folder in `artifacts/models/vlm/<name>/` (a symlink works) → [VLM.md](VLM.md) §3.
