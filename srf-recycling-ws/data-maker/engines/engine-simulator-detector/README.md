# engine-simulator-detector — detector training data from the simulator

Goal: generate **images + ground-truth boxes** in bulk without a robot. The simulator knows where every object is, so labels are free.
Output uses the **data-maker session format**, so it goes through the same labeler and the same `export.py` as real-robot photos.

- Script: `data-maker/engines/engine-simulator-detector/run.sh`
- Generator: `simulator/tools/dataset.cpp` → `srf_recycling_ws_dataset` (headless; if missing, the script builds it with `./build.sh simulator`)
- Session assembly (collecting into the format below) is done by the `ml/.venv` Python (stops if missing — `./ml/setting-venv.sh`).

```bash
./data-maker/engines/engine-simulator-detector/run.sh
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
SESSION=sim_v13_custom JOBS=4 ./data-maker/engines/engine-simulator-detector/run.sh
FORCE=1 ./data-maker/engines/engine-simulator-detector/run.sh     # delete an existing session of the same name and redo
DEPTH=0 ./data-maker/engines/engine-simulator-detector/run.sh     # don't keep depth images
```

## How it works

1. For each of train · val · test, the image count is split into `JOBS` shards and `srf_recycling_ws_dataset` runs them in parallel (scene seeds based on train 11 · val 99 · test 123, different per shard → the three sets never overlap).
2. Shard outputs are merged into one session. The phase name determines the split:
   train is spread over `01_sim` ~ `08_sim`, val → `09_sim`, test → `10_sim`.
   Why: `export.py` splits by "step index % 10 == 8 → val, == 9 → test". The folders were chosen to match that rule.
3. Only objects that are visible, have a box, and are no more than 30 % occluded are kept. Every row is `source: auto` (unreviewed in the labeler = orange).

The only camera is the wrist D435 (640x360). The script does not pass `--sensor`, so no Pi camera images are generated.

## Output

`artifacts/data-maker/engines/<ENGINE_NAME>/<SESSION>/` (default `artifacts/data-maker/engines/engine-simulator-detector/sim_v1/`)

```text
session.json                       app · version · steps · settings · counts
frames.jsonl                       per image: phase · odom · joints · scene
labels.jsonl                       per image: objects[] · markers[] · camera …
01_sim/rs_color/000001.png         color (PNG)
01_sim/rs_depth/000001.png         DEPTH=1: 16-bit mm, from the left IR position like a real D435 (pixels don't line up with color)
01_sim/rs_depth_aligned/000001.png DEPTH=1: depth aligned to color (holes are 0)
…
09_sim/…  (val)   10_sim/…  (test)
```

Object fields in `labels.jsonl`: `category` · `variant` · `bbox` · `visible` · `visible_ratio` · `score` · `lying` · `axis_deg` · `direction` (U/D/L/R) · `polygon` (visible outline) ·
3D values (`world` · `yaw` · `roll` …). Per row: `camera` (fx · fy · cx · cy · world_from_optical), `markers[]` (bins · AprilTag ground truth), and with DEPTH=1 `depth` · `depth_aligned` · `depth_camera`.
`axis_deg` is set only for lying objects and boxes (`obstacle/…`) — an upright cylinder has no orientation.

## Environment variables

| Name | Default | Meaning |
|---|---|---|
| `VERSION` | `v1` | Default for the session name (`sim_<VERSION>`) |
| `SESSION` | `sim_$VERSION` | Session folder name |
| `ENGINE_NAME` | `engine-simulator-detector` | Engine name in the path |
| `DATA_MAKER_DIR` | `artifacts/data-maker` | Parent folder |
| `TRAIN_COUNT` / `VAL_COUNT` / `TEST_COUNT` | 4000 / 300 / 300 | Image counts |
| `JOBS` | All cores | Number of shards run in parallel |
| `DEPTH` | `1` | Keep depth images |
| `FORCE` | `0` | If 1, delete an existing session of the same name and redo |
| `PYTHON` | `ml/.venv/bin/python` | Python used for session assembly |

## On to the labeler · training

```bash
./data-maker/labeler/run-labeler.sh     # http://127.0.0.1:7860/ → use "가져오기" (Import) at the top to copy into labeling/ and open
```

The labeler never opens the `engines/` originals directly. **가져오기** (Import) copies a session to `artifacts/data-maker/labeling/<name>` for editing.
Since the ground truth is already correct, you can also run `export.py --all` straight on the original to use it for training as is:

```bash
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/engines/engine-simulator-detector/sim_v13 \
  --out artifacts/datasets/data-maker/sim_v13 --all          # --all because source=auto

ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/sim_v13 \
  --out artifacts/ml/detector/runs/v13 --epochs 40
```

It uses the same format as real-photo sessions (`data-maker/maker`), so both can be passed together to `--session`.
