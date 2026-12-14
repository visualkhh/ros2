# ml/vla — SmolVLA pick training

**Goal**: once the robot stands in front of an object, a policy (VLA) moves the arm and gripper to pick it using only the wrist image and arm state.
Concepts, I/O and limits are in **[VLA.md](VLA.md)**; the teacher that produces target actions is in **[teacher.md](teacher.md)**. This page covers only files and how to run them.

## Current path (SmolVLA)

```bash
./ml/vla/setting-venv.sh                                   # ml/vla/.venv (uv, lerobot[smolvla] 0.7.0 · torch 2.15.0 cu128)
./build.sh simulator                                       # demo generator srf_recycling_ws_vla_demos
./ml/vla/teacher-eval.sh                                   # (optional) teacher test: 2400 runs without images → per-bucket success table
VERSION=v11 VLA_EPISODES=1000 ./ml/vla/make-data.sh       # demos → artifacts/datasets/vla/v11 (--pick-only, all cores)
VERSION=v11 STEPS=20000 BATCH=16 ./ml/vla/train-smolvla.sh # LeRobot conversion → lerobot-train (CUDA, tmux recommended)
./run-vla-server.sh smolvla-v11/020000                    # :8766 server, preloads this checkpoint
```

| File | What it does |
|---|---|
| `make-data.sh` | Runs the demo generator in parallel shards → merges into `episodes.jsonl` + `episodes/<index>/`. Env vars `VERSION` (v11) · `VLA_EPISODES` (200) · `VLA_DATA_JOBS` (core count) · `VLA_PICK_ONLY` (1) · `VLA_TEACHER` · `FORCE` |
| `to_lerobot.py` | Demos → LeRobot dataset. **Successful episodes only**. `--format pick` (default) · `v10` (old format). Noise on target xyz (per-episode bias σ 2 cm + per-step σ 5 mm). Depth becomes 3 channels, brighter when nearer (≥ 2 m or no value = 0) |
| `train-smolvla.sh` | `to_lerobot.py` (only if missing) → `lerobot-train --policy.path=lerobot/smolvla_base`, renaming cameras to `camera1·2(·3)`, saving every 2000 steps. Output `artifacts/ml/vla/runs/smolvla-<VERSION>/checkpoints/<step>/pretrained_model` |
| `teacher-eval.sh` · `teacher_report.py` | Runs `vla_demos --pick-only --eval` (fast, no rendering) and tabulates teacher success by distance · lateral angle · lying down · wall distance · class (`artifacts/datasets/vla/teacher-eval/report.md`) |
| `teacher.json` | Teacher parameters (read by `vla_demos`) — [teacher.md](teacher.md) |
| `setting-venv.sh` | VLA-only venv. The server `tools/vla_server.py` also runs in this venv |
| `stop.sh` | Stops running demo-generation and training processes (`ml/stop-vla.sh`) |

To generate demos by hand: `$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out DIR --episodes 20 --seed 1 [--pick-only] [--dart 0.5] [--camera 640x360] [--max-steps 350] [--teacher ml/vla/teacher.json] [--view] [--eval]`.

## Old action-head code (does not run on current data)

`data.py` · `features.py` · `train.py` · `evaluate.py` · `export_onnx.py` · `train.sh` trained a "frozen SmolVLM2 features + small MLP head" model (uses `ml/.venv`).
`data.py` reads `state.target_xyz` · `state.bin_xyz` · `action.buzzer`, but the current `vla_demos` writes the target position only to `truth.target_xyz` and writes no bin or buzzer values → running it on current demos stops on missing keys.
No server or engine node reads this head's ONNX either (`tools/vla_server.py` only loads SmolVLA checkpoints).
