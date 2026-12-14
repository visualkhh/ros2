# VLA — wrist image + arm state → picking arm motion

**Goal**: a robot standing in front of an object decides on its own, every 0.1 s, how to move the arm joints and gripper, given only a one-line instruction such as "pick up the can" and the wrist RealSense image.
The scripted pick relies on a single 3D estimate of "the object is here" and moves in one go. If the estimate is off by a few cm, it misses.
A VLA keeps re-reading the image and correcting while it moves, so it can catch up even when the position estimate is slightly wrong — that is why we have it.

Analogy: the scripted pick is "reaching for a memorized spot with eyes closed"; the VLA is "adjusting the hand while watching".

## 1. Model — SmolVLA (Hugging Face LeRobot)

- We **fine-tune** the pretrained `lerobot/smolvla_base` on our demos (`ml/vla/train-smolvla.sh`).
- It is **imitation learning**. No reward or RL; it learns to copy what the teacher in the simulator did → [teacher.md](teacher.md).
- Each query returns an action chunk of **50 steps (5 s at 10 Hz)** (`engine/nodes/vla/vla_pilot.hpp`).

## 2. Inputs and outputs — two formats

The order and size of model inputs are defined in one place, `FORMATS` in `ml/vla/to_lerobot.py`. The server imports this table too (so training and inference stay in sync).

| Format | Cameras | state | action |
|---|---|---|---|
| **pick** (current, `--pick-only` demos) | `realsense` wrist color 640×360 · `depth` depth aligned to color 640×360 | **9**: j1~j4 · grip (gripper position) · cur_grip (gripper current) · target_x·y·z (target center, base_link, m) | **6**: j1~j4 · grip · done |
| v10 (old format, `smolvla-v10`) | realsense 640×360 · pi 400×300 · depth 424×240 | 13: 5 joints · 5 currents · odom v·w · front lidar minimum | 8: v · w · j1~j4 · grip · done |

- Why **gripper current**: current tells you whether it grasped more reliably than the image (the teacher also judges the end of closing by current ≥ 0.5 A + grip).
- Why **target xyz**: when several items of the same class are visible, it says "which one". On the real robot this comes from detection/tracking and is imperfect, so training deliberately adds noise (per-episode bias σ 2 cm + per-step σ 5 mm).
- **depth** is fed as a 3-channel image: brighter when nearer, 0 for ≥ 2 m or no value (`DEPTH_FAR_MM = 2000`).
- The instruction is `pick up the <class word>` (one of can · aluminum can · drink can · PET bottle · plastic bottle · paper · paper box · carton; `vla_demos.cpp category_word`).
- **done**: 1 at the step where the teacher declared it finished. The engine ends the pick when it exceeds 0.5.

## 3. Server — `tools/vla_server.py` (:8766, `ml/vla/.venv`)

| Route | What it does |
|---|---|
| `GET /health` | `{"ok", "models": ["<run>/<step>" …], "loaded": [{"name","format","state"}], "name", "loading", "error"}` |
| `POST /load/<run>/<step>` | Starts loading in the background (returns immediately) — the engine preloads the model from model.json |
| `POST /act/<run>/<step>` | multipart: `info` JSON `{"task", "state": [...], "realsense": {"encoding": jpeg\|rgb8\|bgr8, "width", "height"}, "depth": {"encoding": 16UC1\|jpeg, …}}` + image parts `realsense` · `depth` (v10 also `pi`) → `{"actions": [[v, w, j1, j2, j3, j4, grip, done] × 50], "ms"}`. 503 if not loaded yet |

- The model format is inferred from the checkpoint's **action length** (6 = pick, 8 = v10). If the state count does not match the format, 400.
- The response is **always 8 values**. For pick format, v, w = 0 are prepended (the base stays still) — so the engine only has to read one format.
- Checkpoint list: those with `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/model.safetensors`. Up to 2 are kept on the GPU; the least recently used is unloaded first.
- With `--dump DIR`, each request's images, state and actions are saved as `.npz` (for comparison with training frames).

## 4. In the engine — the `vla_pilot` node (action `vla_pick`)

1. `mission_manager` locks on, stops `pick.vla.start_m` (default 0.15 m) in front of the object, then calls `vla_pick` (policy `pick.vla.enabled`).
2. The node builds the 9 state values from the latest wrist color · depth · joint_states and does `POST <server>/act/<vla from model.json>`.
3. It executes the 50 received steps at 10 Hz, re-querying after `execute_steps` steps (default 2). While waiting, it keeps executing the remaining steps so motion never stops.
4. Joints are clamped to their limits, and `vla_joint_offset_rad` from `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json` is added when sending and subtracted from the state — compensating the zero difference between the simulated and real arm without retraining.
5. It ends on done, timeout (40 s) or server error; after `pick.vla.attempts` (3) failed grasps it falls back to the scripted pick (`pick.vla.fallback`).

The server address is policy `pick.vla.url` (default `http://pa200.local:8766/act`; `vla-local.yaml` uses `127.0.0.1`). The model is chosen in the viz VLA panel and written to `vla.model` in `artifacts/configs/ml/model.json`.

## 5. Known limitations

- Demos come **only from the simulator**. There is no real-robot demonstration data — image and physics gaps are covered only by offsets and noise.
- Demo targets are sampled where the arm can reach (0.10~0.50 m from the shoulder, ±90° lateral). Outside that range the situation is unseen.
- Episodes the teacher failed are excluded from training. Buckets where the teacher often fails (marked `!` in the `teacher-eval.sh` table) have few demos.
- The repo's `artifacts/configs/ml/model.json` has `vla.model = smolvla-v10/020000` (v10 format, 13 state values), but `vla_pilot` sends pick-format state of 9 → enabling VLA pick as-is makes the server return 400. Select a pick-format checkpoint.
