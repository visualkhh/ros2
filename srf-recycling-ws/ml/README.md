# ml — where the robot's AI models are built

**Goal**: from the wrist camera alone, the robot (Pi) should ① find cans, PET bottles, paper and the recycling bins, and ② pick them up with the arm.
The models are heavy, so they run on an **HTTP server on the PC (GPU)**, not on the robot; the robot engine sends images and only receives answers.
This folder is the side that **builds** those models (data conversion → training → evaluation → ONNX). The servers live in `tools/`.
For the concepts (why it is split this way), see [CONCEPTS.md](CONCEPTS.md).

## At a glance — models and current use

| Model | Input → output | Training code | Server (port) | Called from the engine by |
|---|---|---|---|---|
| **Detector** (YOLO-OBB · YOLO-seg · CenterNet) | One image → object boxes `[{category, label, bbox 0~1000, angle?}]` + AprilTags | `ml/yolo-obb/` · `ml/yolo-seg/` · `ml/detector/` | `tools/detect_server.py` (:8768) | `object_detector` node (always) |
| **VLA** (SmolVLA) | Wrist color + depth + 9 arm state values + instruction → action chunk `[v, w, j1~4, grip, done] × 50` | `ml/vla/` (lerobot) | `tools/vla_server.py` (:8766) | `vla_pilot` node (when policy `pick.vla.enabled`) |
| **AI API grasp point** (Claude · OpenCode) | Wrist image + state JSON → grasp plan JSON | No training | `tools/cloude/cloude_ai_server.py` (:8769) | `mission_manager` (when policy `pick.planner.mode: claude`) |
| VLM (SmolVLM2 LoRA) | Image + question → text (JSON) | `ml/vlm/` | `tools/vlm_server.py` (:8766) | None (only the server and training code remain) |
| LLM (Ollama gateway) | Chat → text | No training | `tools/llm_server.py` (:8767) | None |

- Evidence: the engine nodes are only `engine/nodes/{detect,mission,nav,status,vla}`, and no code in engine, viz or tests calls `:8767` or `/query`.
- The default pick is the **scripted pick** (`pick.vla.enabled: false`, `pick.planner.mode: script` in `artifacts/configs/policy/mission/default.yaml`). VLA and the AI API are selectable alternatives; on failure they fall back to the scripted pick (`pick.vla.fallback: true`).
- Model names to use are in `artifacts/configs/ml/model.json` (`{"detector": {"model": …}, "vla": {"model": "<run>/<step>"}}`) — selecting one in viz makes the node rewrite this file (`engine/nodes/model_config.hpp`).

## Folders

| Folder | Contents |
|---|---|
| `common/` | `devices.py` (cuda → gpu (mps·rocm·directml) → cpu fallback, onnxruntime providers), `smol.py` (SmolVLM2 loading and generation), `report.py` (training `metrics.csv` · `report.html`) |
| `detector/` | `train.py` — a hand-written CenterNet-style detector. **The canonical class list `CLASSES`** (the YOLO conversion uses it too) |
| `yolo-obb/` | Rotated-box YOLO (current default detector) — [README](yolo-obb/README.md) |
| `yolo-seg/` | Outline (polygon) YOLO — `convert.py` · `train.py` (on completion it writes straight into `artifacts/models/detector/yolo_seg_<name>/`) |
| `vla/` | SmolVLA pick training (demos → LeRobot → lerobot-train) + old action-head code — [README](vla/README.md) · [VLA.md](vla/VLA.md) · [teacher.md](vla/teacher.md) |
| `vlm/` | SmolVLM2 LoRA training — [README](vlm/README.md) · [VLM.md](vlm/VLM.md) · [CUDA.md](vlm/CUDA.md) |
| `llm/` | Docs only — [README](llm/README.md) |
| `*.sh` (directly in this folder) | `make-vlm-data.sh` · `train-vlm.sh` · `make-vla-data.sh` · `train-vla.sh` · `train-pipeline.sh` · `stop-*.sh` — **old copies** of the scripts in `vlm/` · `vla/`. E.g. `ml/make-vla-data.sh` defaults to `v3` and lacks `--pick-only`. For new runs use `ml/vla/*.sh` · `ml/vlm/*.sh` |

## Where training data comes from

`ml/` does not link simulator code; it reads **only the output files**.

| Data | Produced by | Format | Used by |
|---|---|---|---|
| Detection data | `simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) · data-maker labeler (`data-maker/README.md`) | `<folder>/{train,val,test}/labels.jsonl` + images (object `bbox` · `polygon` · `visible_ratio` · map markers `bin_*` · `tag_*`) | `ml/detector` · `ml/yolo-*/convert.py` · `ml/vlm/vqa.py` |
| VLA demos | `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`; a teacher picks using ground truth) | `episodes.jsonl` + `episodes/<index>/{rgb,depth_aligned}/*`, `steps.jsonl` (10 Hz) | `ml/vla/to_lerobot.py` |

## Python environments (3 venvs)

| venv | How to create | For |
|---|---|---|
| `ml/.venv` | `./ml/setting-venv.sh [--cuda\|--cpu]` (+ for YOLO, add ultralytics with `./ml/yolo-obb/setup.sh`) | Detector and VLM training, `ml/vla/train.sh` (old head) |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv, `lerobot[smolvla]==0.7.0`, torch 2.15.0 cu128) | SmolVLA conversion and training, **VLA server** |
| `tools/.venv` | `./tools/setting-venv.sh [--cuda\|--cpu]` (with CUDA, also onnxruntime-gpu for CUDA 12 in `tools/.ort-cuda12`) | Detection, VLM and LLM servers |

Why VLA has its own: lerobot pins the torch version, so it cannot share an environment with the other training code (see the comments in `ml/vla/setting-venv.sh`).
The AI API server (`tools/cloude`) uses only the standard library — without `tools/.venv` it runs on `python3` (`tools/run-cloude.sh:8-9`).

## Starting and stopping servers

| Server | Port · main routes | Start / stop | Log |
|---|---|---|---|
| Detection | :8768 `POST /detect/<model>` | `./run-ai-servers.sh` (= `./run-detect-server.sh`) / `./stop-detect-server.sh` | `artifacts/logs/detect_server.log` |
| VLA | :8766 `POST /act/<run>/<step>` · `/load/<run>/<step>` | `./run-vla-server.sh [<run>/<step>]` / `./stop-vla-server.sh` | `artifacts/logs/vla_server.log` |
| AI API | :8769 `POST /<provider>/{llm,vlm,vla}` | `./tools/run-cloude.sh` / `./tools/stop-cloude.sh` (no top-level wrapper) | `artifacts/logs/cloude_ai_server.log` · `cloude_usage.jsonl` |
| VLM | :8766 `POST /query` | `./run-vlm-server.sh` / `./stop-vlm-server.sh` | `artifacts/logs/vlm_server.log` |
| LLM | :8767 `POST /api/chat` | `./run-llm-server.sh` / `./stop-llm-server.sh` | `artifacts/logs/llm_server.log` |

- `./run-ai-servers.sh` starts **only the detection server** (the one the recycling mission always uses). `./stop-ai-servers.sh` stops VLA → VLM → detection → LLM (not the AI API).
- `./status-ai-servers.sh [llm] [detect] [vlm] [vla]` — with no names, detect only; shows each server's `GET /health`.
- **VLM and VLA both use 8766**, so they cannot run together on one PC. The VLA port can be changed with `SRF_RECYCLING_WS_VLA_PORT`.
- Start scripts launch with `nohup` and write the PID to `artifacts/run/<name>.pid`. Stop scripts use the PID file, or, if it is missing, find and stop the process listening on that port.
- Common environment variables: `SRF_RECYCLING_WS_AI_BIND` (default `0.0.0.0` — the robot connects over the LAN), `SRF_RECYCLING_WS_AI_DEVICE` (`auto|cuda|gpu|mps|cpu`), `SRF_RECYCLING_WS_AI_PYTHON`.
- Server log line format, from `tools/server_log.py`: `time [server] REQUEST|RESPONSE|ERROR|EVENT {json}`; image base64 is logged as its length only.
- Other tools: `tools/gripper-mask/` — measures where the gripper appears in the wrist image and produces the detection ignore-mask JSON (`artifacts/configs/detector/{real,sim}_realsense_gripper_ignore_mask.json`) (steps in the header comment of `make_mask.py`).

## Output locations

| Folder | What |
|---|---|
| `artifacts/datasets/…` | Training data (detection · VLA demos · LeRobot conversions · VLM Q&A) |
| `artifacts/ml/<detector\|yolo-obb\|yolo-seg\|vla\|vlm>/runs/<name>/` | Training results (checkpoints · plots · `test.txt` · ONNX) |
| `artifacts/models/detector/<name>/` | **Models the detection server reads**: `detector.onnx` + `classes.json` (`classes` · `width` · `height` · `format` · `description`) + `test.txt` |
| `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/` | **Models the VLA server reads** (only those with `model.safetensors` are listed) |
| `artifacts/models/vlm/<name>/` | ONNX folders the VLM server can choose from (those with `decoder_model_merged.onnx`) |
| `artifacts/ml/hf-cache` · `artifacts/ml/vlm/hf-cache` | Hugging Face caches (VLA · VLM) |

Only the PC servers read model files. They are not copied to the robot (Pi) — the engine just asks over HTTP.
**Stop servers that share the GPU before training** (`./stop-ai-servers.sh`).
