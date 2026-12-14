# VLM — image + question → text (JSON)

**Goal**: a small vision-language model that takes one photo and an English question and answers "what is visible where" as JSON text.
Instead of building a model from scratch, it lightly fine-tunes (LoRA) a small open model (SmolVLM2-500M) on answers the simulator generates automatically, so it recognizes our items.

## 0. Current status

- **The engine does not call the VLM.** The engine nodes are `engine/nodes/{detect,mission,nav,status,vla}` and no code calls `/query`.
- Object finding is done by the **detector** (`ml/yolo-obb`, `tools/detect_server.py`). Why: bboxes the VLM emits as text have low IoU and are hard to use as positions (comment in `ml/detector/train.py`: IoU 2~6 %), while the detector is small and fast enough to run on CPU.
- So this folder is training and server code kept for when "image + text" questions are needed again. There is a separate path for asking large commercial models about images: `POST /<provider>/vlm` in `tools/cloude`.

## 1. Training method

| Item | Value (source) |
|---|---|
| Base | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` (`ml/common/smol.py BASE_MODEL`) |
| What is tuned | LoRA on the language model's q/k/v/o · gate/up/down (rank 16, alpha 32, dropout 0.05). Vision encoder frozen (`train.py:159-162`) |
| Loss | Answer tokens only — the question side is masked with `-100` |
| Report | Appended to `<out>/metrics.csv`; `<out>/report.html` is rewritten continuously (`ml/common/report.py`) |
| Resume | `--resume auto`: from the latest checkpoint · the epoch after the last finished one |

## 2. Data and tasks

`simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) renders scenes with randomized scene, robot pose, camera and lighting and attaches answers (`labels.jsonl`: object bbox · polygon · visible ratio · map marker boxes).
`vqa.py` turns these into questions and answers.

| Task | Question | Answer |
|---|---|---|
| **detect** | A `Map markers in view: …` line + `List every object you can see on the work mat in JSON.` | `[{"category","label","bbox":[x0,y0,x1,y1]}]` (left to right, integers 0~1000) |
| step | Only when labels have `steps` | The current `dataset.cpp` writes no `steps` → **only the detect task is produced** (`vqa.py` prints a warning) |

- Objects with visible ratio below 0.3 do not count as "visible" (`MIN_RATIO`).
- The context line `Map markers in view:` is replaced with `none` 40 % of the time — so the model sees objects even without a map.
- Why bboxes are integers 0~1000: so they become the same tokens regardless of resolution.

## 3. Server — `tools/vlm_server.py` (:8766, `tools/.venv`)

| Route | What it does |
|---|---|
| `GET /health` | `{"ok", "model": label, "name", "models": [selectable ONNX folders]}` |
| `GET /models` · `GET /` | List JSON · selection page |
| `POST /query` | `{"image_b64", "encoding": jpeg\|png\|rgb8\|bgr8, "width", "height", "question"}` → `{"ok", "answer"}` |
| `POST /model` | `{"name"}` → switches to the ONNX in `artifacts/models/vlm/<name>` |

- If the question contains `List every object you can see`, the **detector** answers instead of the VLM (the most recent folder in `artifacts/models/detector/`; off with `SRF_RECYCLING_WS_DETECTOR=0`, set with `SRF_RECYCLING_WS_DETECTOR_DIR`).
- Start: `./run-vlm-server.sh`. Model selection order (`tools/run-vlm.sh`): `SRF_RECYCLING_WS_VLM_ONNX` → `SRF_RECYCLING_WS_VLM_NAME` (= `artifacts/models/vlm/<name>`) → the most recent ONNX folder in `artifacts/models/vlm/` → `artifacts/ml/vlm/runs/v3/onnx` → torch `artifacts/ml/vlm/runs/v3/merged` (`SRF_RECYCLING_WS_VLM_MODEL`).
- Uses the same 8766 as the VLA server — they cannot run together on one PC.

## 4. Limitations

- Trained on simulator images only. There is no real-photo evaluation set.
- Bboxes emitted as text are hard to trust as positions (§0).
- The data path that produced step tasks (`ai::step_prompt` · `ai::rule_steps`, `srf_recycling_ws_real_steps` in `data-maker/make-vlm-data.sh`) is no longer in the build.
