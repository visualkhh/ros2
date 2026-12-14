# labeler — bbox labels for session images

Goal: quickly put **detector ground-truth boxes** on images from data-maker sessions (real-robot maker · simulator engine-simulator-detector)
and export them as a training dataset that `ml/detector/train.py` reads.

Why: drawing boxes from scratch is slow. A model (Grounding DINO · YOLO · our detector) drafts them,
and a person corrects them and just marks them **reviewed**. Images within one step are nearly identical, so copying the previous image's labels is mostly right.

- Server: `data-maker/labeler/labeler.py` (standard library `http.server`) · UI: `data-maker/labeler/labeler.html`
- Address: `http://127.0.0.1:7860/` (default `--host 127.0.0.1` — use `--host 0.0.0.0` to open it from another computer)
- Storage: `<session>/labels.jsonl`

## Install (once)

```bash
./data-maker/labeler/setting-venv.sh              # auto: CUDA if NVIDIA is present, otherwise CPU (--cpu · --cuda)
./data-maker/labeler/setting-venv.sh --with-sam   # adds SAM1 (segment-anything)
./data-maker/labeler/setting-venv.sh --with-sam2  # adds SAM2 (facebookresearch/sam2, git clone)
```

- venv: `data-maker/labeler/.venv` (change with `SRF_LABELER_VENV`). Python defaults to `python3.12` (`PYTHON=`).
- If `ml/.venv` exists, torch · transformers are used from it via a `.pth` file (saves disk). Otherwise they are installed into this venv.
- Installed into this venv: `ultralytics` (+ optional SAM). See `requirements.txt`.
- SAM checkpoints placed at these paths work without environment variables (they are not in git):
  - `artifacts/models/sam2/sam2.1_hiera_tiny.pt` (<https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt>)
  - `artifacts/models/sam/sam_vit_b_01ec64.pth` (<https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth>)

## Run · stop

```bash
./data-maker/run-labeler.sh                                 # = data-maker/labeler/run-labeler.sh
./data-maker/labeler/run-labeler.sh --port 7861 --root artifacts/data-maker
./data-maker/stop-labeler.sh                                # also accepts --port N
```

| Argument / environment variable | Default | Meaning |
|---|---|---|
| `--host` · `--port` | `127.0.0.1` · `7860` | Server address |
| `--root` | `artifacts/data-maker` | Parent folder of sessions (also changeable in the UI's "루트" (Root) field) |
| `--yolo-model` / `SRF_LABELER_YOLO` | `yolo11n.pt` | Default YOLO model (name or `.pt`/`.onnx` path) |
| `--sam2-checkpoint` · `--sam2-config` / `SAM2_CHECKPOINT` · `SAM2_CONFIG` | default path above · `configs/sam2.1/sam2.1_hiera_t.yaml` | SAM2 |
| `--sam-checkpoint` / `SAM_CHECKPOINT` | default path above | SAM1 |
| `SRF_LABELER_PYTHON` | `data-maker/labeler/.venv/bin/python` | Python used by run-labeler.sh |
| `SRF_LABELER_INCLUDE` | `can, pet, paper, bin, tag, cardboard` | What to keep from auto-labeling |
| `SRF_LABELER_EXCLUDE` | `round box` | What to drop from auto-labeling |
| `SRF_LABELER_GRIPPER_DETECT` | `1` | Add a fixed `obstacle/gripper` box to D435 images |
| `SRF_LABELER_MATCHA_GREEN_RATIO` | `0.5` | Green ratio at which a choco paper carton is switched to matcha |

## Which sessions show up — only working copies in `labeling/`

```text
artifacts/data-maker/
├── engines/<engine>/<session>/     engine originals — the labeler neither opens nor writes them
└── labeling/<session>/             working copies the labeler opens
```

Goal: human-reviewed labels must survive even if an engine is rerun and overwrites its originals. That's why originals and working copies are separate.

- Session list = folders under `<root>/labeling/` (up to three levels deep) that contain `session.json` or `frames.jsonl`.
- **가져오기** (Import): pick a session under `<root>/engines/` and copy it whole to `labeling/<name>`. Refused if the name already exists (never overwrites). The copy records the original's location in `imported_from.txt`.
- **원본 복구 · 전체 원본 복구** (Restore original · Restore all originals): revert an imported session's labels to the original `labels.jsonl` (some images or all).
- Real-photo maker sessions can't be imported (only sessions under `engines/` are accepted) → run maker with `--out artifacts/data-maker/labeling` or move the session folder into `labeling/`.

## Auto-label models

| Choice | Use | Notes |
|---|---|---|
| **Grounding DINO** | Box drafts from a text prompt | `IDEA-Research/grounding-dino-tiny`, downloaded on first use |
| **YOLO** | Box drafts | Ultralytics. If names are our classes (`can/coca_cola_250ml` form) they are used as is; COCO names are mapped for a few and the rest dropped |
| **Our detector** | Emits our variants directly | `artifacts/models/detector/<version>/detector.onnx` (reuses `tools/detector.py`) |
| **SAM2 / SAM1** | Refines a selected box into a mask (not an auto-detector) | `SAM로 다듬기` (Refine with SAM) · `R`. With the install + checkpoint, it also fills an outline (polygon) for every auto-labeled box |

Device order is CUDA → MPS → CPU. The class list is read as-is from `CLASSES` in `ml/detector/train.py` (falls back to a built-in list if it can't be read).
Model status: `backends` in `GET /api/health`.

### Cleanup after auto-labeling (server)

- **Include / exclude lists**: if an include list is set, only matches are kept; anything matching the exclude list is dropped (substring match on `variant` · `category` · original word).
- **Box inside box**: when a large box encloses a smaller one, the large one is dropped (turn off with a checkbox).
- **Duplicates in the same spot**: of nearly identical boxes, only the highest-scoring one is kept.
- **Remove gripper-finger false positives** (D435 `rs_color` only): drops boxes stuck to the gripper area at the bottom of the image.
- **Add gripper box** (D435 `rs_color` only): adds one fixed `obstacle/gripper` box (normalized 0.28,0.46 ~ 1.0,1.0).
- **Choco/matcha**: decided by the green ratio inside the paper-carton box.
- Filtered-out boxes are shown as gray dashed lines (not saved). Right-click → `이 박스 쓰기` (Use this box) · `포함 목록에 추가` (Add to include list).

## Workflow

1. Choose the session · camera (RealSense color / Pi color) · step · view (all / unlabeled / unreviewed / reviewed).
2. Set `새 사진` (New image) to `이전 라벨 복사 (없으면 자동)` (Copy previous labels, else auto).
3. First image: **자동 라벨 (A)** (Auto-label) → fix boxes and classes → **Enter** (save as reviewed + next unreviewed image).
4. Next image: the previous labels are already copied. Drag only the boxes that shifted, or nudge with `Shift+arrow` (1px) → **Enter**.
5. When a list is done, **전체 검수완료** (Mark all reviewed) marks the current filter's unreviewed images as reviewed with their boxes as is.
6. For many images, **미라벨·미검수 전체 자동 (Shift+A)** (Auto-label all unlabeled/unreviewed) — skips reviewed and hand-edited (`edited`) images.

Saving: auto and copy results and manual edits are saved immediately (review state unchanged). `S` · save · `Enter` · `✓ 검수·다음` (Review · next) save as **reviewed**.
List dots: green = reviewed, orange = auto/copy untouched, gray = no labels.

Keys: `Enter` review · next unreviewed · `Shift+Enter` review · immediately next · `←/p` `→/n` previous · next · `a` auto · `Shift+A` auto all · `c` copy previous · `s` save ·
`r` SAM · `Delete` delete box · `Tab` next box · `1~9,0` class · `Ctrl+Z` undo · `L` lying/upright · `[` `]` long axis ∓5° · `Shift+L` clear angle ·
wheel zoom · middle button/Space+drag pan · `f` original size · `Esc` deselect · right-click a box = class menu.

### Orientation (lying · long axis)

Lying objects have a grasp direction, so each box carries `lying` · `axis_deg` (pink line).
When refining with SAM it is set from the mask shape (PCA); it can also be changed by hand (`L` · `[` `]` · drag the line end). Auto-labeling leaves orientation empty when there is no mask.
The **방향 자동** (Auto orientation) button fills the default facing (front/top) based on the long axis.

### Face display (simulator sessions)

If a label has a 3D pose (`world` · `yaw` · `roll` · `camera`), the object's faces (front/back/left/right/top/bottom) are drawn in color.
Real-photo labels don't have these values, so only the face display is missing. When a person saves, `direction` · `world` · `yaw` · `roll` · `camera_xyz` of the same box (IoU ≥ 0.5) are kept.

## Storage format — `<session>/labels.jsonl`

```json
{"image":"01_forward/rs_color/0001.jpg","width":640,"height":360,
 "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[120,210,178,290],
             "visible":true,"visible_ratio":1.0,"score":0.42,"lying":true,"axis_deg":30.0,
             "polygon":[[x,y],...]}],
 "source":"labeler"}
```

- `bbox`: original pixels `[x0,y0,x1,y1]`. `polygon`: visible outline (original pixels, optional).
- `source`: `labeler` = reviewed by a person, `auto` = auto/copy untouched. `edited: true` = edited by hand.
- `axis_deg`: long axis measured from screen +x toward +y (down), `(-90, 90]`. `null` if upright or unknown.
- Before saving, the existing file is kept as `labels.jsonl.bak`. A corrupt file is moved to `labels.jsonl.broken` and a fresh one is started.

## Exporting training data

**학습 데이터 만들기** (Build training data) at the top of the screen: pick sessions, set a name (default: next free `vN`) and **내보내기** (Export) →
produces `artifacts/datasets/data-maker/<name>/{train,val,test}/labels.jsonl`, box counts per class, and the training command (**학습 명령 복사**, Copy training command).
By default only reviewed images are included; turn on the include-unreviewed option to include all. An existing name is never overwritten.

Same thing from a terminal:

```bash
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/labeling/session_A artifacts/data-maker/labeling/sim_v13 \
  --out artifacts/datasets/data-maker/v1          # --all: also include unreviewed (source=auto)

ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/v1 \
  --out artifacts/ml/detector/runs/dm-v1 --epochs 40
```

- The split is **by step (folder)**: steps in a session are counted in name order; `index % 10 == 8` → val, `== 9` → test, the rest train.
  Images within one step are nearly identical, so splitting per image would let val/test copy train.
- Labels whose image file was deleted are dropped. `image` is written as an absolute path.
- The gripper (`obstacle/gripper`) is a training class. Every D435 image needs a gripper box, or the model wrongly learns it as "not a gripper".

To make a trained model available to the detection server and labeler, put `detector.onnx` etc. in `artifacts/models/detector/<version>/` (`tools/detector.py` treats any folder with a `detector.onnx` as a model).

## Limitations

- Auto-labels are drafts. Small AprilTags and occluded objects get missed.
- Only the session's `*/rs_color` · `*/pi_color` images are read. Depth is only shown alongside, from `rs_depth_vis`.
