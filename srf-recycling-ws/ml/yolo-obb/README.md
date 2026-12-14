# ml/yolo-obb — oriented-box detector (current default detector)

**Goal**: from one wrist camera image, find cans · PET bottles · paper · boxes · bins · AprilTags, and for **items lying down, which way they lie** (long-axis angle).
Grasping a lying bottle from the side requires its direction → we use a YOLO that outputs oriented boxes (OBB) instead of upright boxes.
Rather than training from scratch, we fine-tune `yolo11s-obb`, pretrained on aerial imagery (DOTA), on our classes.

## Classes (17; `CLASSES` in `ml/detector/train.py` is canonical)

`can/coca_cola_250ml` · `can/crushed_coca_cola_250ml` · `pet/monster_ball_soda_220ml` · `pet/monster_ball_soda_220ml_bare` ·
`paper/choco_emong_190ml` · `paper/matcha_emong_190ml` · `obstacle/cardboard_box` · `bin/can` · `bin/pet` · `bin/paper` ·
`tag/30` · `tag/31` · `tag/32` · `obstacle/gripper` · `paper/crushed_choco_emong_190ml` · `paper/crushed_matcha_emong_190ml` · `pet/crushed_monster_ball_soda_220ml`

Do not reorder — append new classes at the end (so older models' indices still match).

## How to

```bash
./ml/yolo-obb/setup.sh     # ultralytics · onnx · onnxslim into ml/.venv (torch · numpy versions stay pinned)
ml/.venv/bin/python ml/yolo-obb/convert.py --data artifacts/datasets/data-maker/sim_v3 --out artifacts/datasets/yolo-obb/sim_v3
ml/.venv/bin/python ml/yolo-obb/train.py --data artifacts/datasets/yolo-obb/sim_v3/data.yaml --name sim_v3
```

| Step | What it does |
|---|---|
| `convert.py` | `{train,val,test}/labels.jsonl` → Ultralytics OBB labels (class + four corners 0~1). Filtering (visible ratio ≥ 0.3) and angles reuse `ml/detector/train.py`. Standing items, bins and tags get upright boxes; lying items get a rectangle rotated by the long axis θ. Images are symlinked |
| `train.py` | `--model yolo11s-obb.pt` · `--epochs 40` · `--imgsz 640` · `--batch -1` (fit to GPU memory) · `patience=10`. **Horizontal flip off** (`fliplr=0`: flipping mirrors AprilTags so their IDs cannot be read). At the end it prints test mAP50 and exports `best.onnx` |

Output: `artifacts/ml/yolo-obb/runs/<name>/weights/{best.pt,best.onnx}`.

## Installing into the detection server

`train.py` does not create the server folder (the YOLO-seg `train.py` does). Lay it out by hand:

```
artifacts/models/detector/<name>/        (currently used: yolo_obb_sim_v3 — artifacts/configs/ml/model.json)
  detector.onnx    ← runs/<name>/weights/best.onnx
  classes.json     {"classes": [the 17 above], "width": 640, "height": 640, "format": "yolo-obb", "description": "…"}
  test.txt         (optional) key=value lines — shown as metrics in /models
```

The server (`tools/detector.py` `_answer_obb`) letterboxes the input (keeps aspect ratio + gray bars), keeps scores ≥ 0.4, and removes same-class overlaps at outer-box IoU 0.5 (not rotated IoU). Each object in the answer has `bbox` (outer box of the oriented box, 0~1000) · `angle` (long axis, from the image x axis, + downward, −90~90°) · `angle_confidence` (closer to 1 the more elongated).
