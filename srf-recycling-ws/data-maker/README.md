# data-maker — detector training data

Goal: collect the **images + ground-truth boxes** the detector (`ml/detector/train.py`) learns from.
Images come from two sources, and labels are added with one tool. All three share the same **session folder format**, so images from either source become training data through the same labeler and the same export.

| Part | What it does | Code |
|---|---|---|
| **maker** (PC, Qt app) | Connects to the real robot (or simulator), moves it through a fixed sequence and saves D435 color · depth (· Pi camera) | `data-maker/maker/` |
| **engines/engine-pi** | Minimal robot-side engine that maker connects to (lidar, map, Nav2, MoveIt off) | `data-maker/engines/engine-pi/` |
| **engines/engine-simulator-detector** | Generates images + ground-truth labels in one go from the simulator (no robot) | `data-maker/engines/engine-simulator-detector/` |
| **labeler** (web) | Adds bbox labels to session images and exports a training dataset (train/val/test) | `data-maker/labeler/` |

Why split it this way: simulator images come with free ground truth but look different from real photos. Real photos must be labeled by hand.
With a shared session format, the two can be mixed and exported together (`export.py --session sim real …`).

```text
maker ──┐                       ┌─ labeler (review·edit) ─┐
        ├─ session folder ──────┤                          ├─ export → artifacts/datasets/data-maker/<name>/{train,val,test}
engine- │  (session.json ·      └──────────────────────────┘                 └→ ml/detector/train.py
simulator┘  frames.jsonl · images)
```

---

## 1. maker — collecting real-robot photos

`srf_recycling_ws_data_maker` (Qt app). It connects to the robot's SRF server (default `127.0.0.1:9000`),
moves the robot a little at a time and saves one image **after it stops**. It exists to collect evenly spaced sets of angles instead of shooting each image by hand.

### Running

```bash
# PC: build + run (connects to the engine on the Pi at pak.local:9000)
./build.sh data-maker
./data-maker/run-maker.sh                            # = data-maker/maker/run-maker.sh
ROBOT=10.42.0.203:9000 ./data-maker/run-maker.sh     # to change the address
PI_CAMERA=0 ./data-maker/run-maker.sh                # without the Pi camera (--no-pi)
./data-maker/stop-maker.sh
```

`run-maker.sh` environment variables: `ROBOT` (default `pak.local:9000`) · `OUT` (default `artifacts/data-maker`) · `PI_CAMERA` (anything but 1 → `--no-pi`) · `SETTLE_SEC` (`--settle`).

> Caveat (as the code stands): `run-maker.sh` · `stop-maker.sh` look for the binary at `build/srf_recycling_ws_data_maker`.
> On macOS, `build.sh` builds into `build-mac/`, so these scripts won't start it → on macOS, run the binary directly:
> `./build-mac/srf_recycling_ws_data_maker --robot pak.local:9000 --out artifacts/data-maker`

Testing with the simulator:

```bash
./run-simulator.sh                                   # robot server :9000
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out /tmp/dm --no-pi   # build/ on Linux
```

Short automated test (the app closes when done, CI-style):

```bash
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out /tmp/dm-smoke --session smoke \
  --forward-distance 0.2 --forward-count 2 --yaw-count 2 --yaw-deg 10 --no-pi --auto-start --exit-when-done
```

### The Pi camera currently produces nothing

maker subscribes to `pi_camera/image_raw`, but **neither the current engine (`engine/`) nor the simulator (`simulator/`) has code that publishes this topic.**
With the default (`pi_required = true`), the connection fails after 20 seconds with "Pi camera 프레임이 없다" (no Pi camera frames). So for now, **save D435 only with `--no-pi` (or `PI_CAMERA=0`)**.

### Robot side: the data-maker engine (Pi)

Goal: collecting data only needs driving, the arm and the camera. Turning off lidar, map, Nav2, MoveIt and collision monitoring keeps the Pi light and lets maker take direct control of the arm.

```bash
./data-maker/run-engine.sh      # = data-maker/engines/engine-pi/run-engine.sh
./data-maker/stop-engine.sh
```

- Launches the same robot engine binary `build/srf_recycling_ws_real` with `--profile data-maker` (the `data_maker` branch in `engine/run.cpp`: lidar, SLAM, map, Nav2, MoveIt, collision monitor, resource monitor OFF; arm, status, D435 ON).
  If the binary is missing, run `./build.sh robot` first. (`./build.sh data-engine` also builds the same `srf_recycling_ws_real`. CMake also has an `srf_recycling_ws_data_engine` target, but the scripts don't use it.)
- Stops if port 9000 is already in use → stop the regular engine first.
- D435 defaults: 640x360 · 15 fps · color/depth published at 2 Hz (`CAMERA_FPS` · `CAMERA_WIDTH` · `CAMERA_HEIGHT` · `CAMERA_RATE` · `CAMERA_DEPTH_RATE` · `THREADS`).
- The script also passes `--pi-camera-*` arguments and `SRF_RECYCLING_WS_PI_CAMERA_COMMAND` (=`data-maker/pi_camera_rpicam.sh`), but the engine currently has no code that reads them (the Pi camera produces nothing, as described above).
- This script is for **when the Pi has a source checkout**. A pak deployed with `tools/cross/deploy-pi.sh` (`~/srf-robot`) has no `data-maker/`, so there launch the same profile with
  `cd ~/srf-robot/srf-recycling-ws && ./run.sh --profile data-maker`.
- Connecting to the regular engine (`--profile full`) also works, but then collision monitoring and MoveIt run as well.

### Steps (defaults)

On start, the arm moves to **front** (driving pose: stow with only j4 raised, so the wrist D435 looks forward and down about 24°), then shoots in the order below.
Number = folder name = auto order (`DataMaker::build_phases`, `data-maker/maker/data_maker.cpp`).

| # | Folder | Motion | Images |
|---|---|---|---|
| 1 | `01_forward` | Forward over `--forward-distance` (1.5 m) in increments | `--forward-count` (5) |
| 2–9 | `02_front_left` … `09_top_right` | For each arm pose front · low · middle · top, rotate joint1 left / right in increments up to `--yaw-deg` (30°) | `--yaw-count` (5) each |
| 10 | `10_forward_more` | Advance a further `--approach-distance` (0.5 m) | `--forward-count` (5) |
| 11–12 | `11_base_right` · `12_base_left` | Turn the base right / left with the wheels up to `--yaw-deg` while shooting, then return to center **without shooting** | `--yaw-count` (5) each |
| 13–18 | `13_top-lookdown_left` … `18_top-forward-lookdown_right` | Left / right in the top-lookdown · middle-forward-lookdown · top-forward-lookdown poses | `--yaw-count` (5) each |

When done, the arm folds to **stow** and the session closes.

- Per image: reach target → hold still for `--settle` (0.6 s) → save. Arrival is judged from accumulated `odom` distance/angle for the wheels and from `joint_states` for the arm.
- If the wheels don't move for 2.5 s (blocked) or one image takes over 20 s, it stops with a failure recorded in `result.json`.
- If the arm doesn't get within joint tolerance but isn't far off, it only warns and shoots at the actual joint values (recorded in `frames.jsonl`).
- Pi images are saved only in steps where the base moves (forward, base rotation). When only the arm turns, the Pi view doesn't change.
- `--arm-count` is only recorded in `session.json`; the current step layout doesn't use it.

### UI

- **● 시작** (Start): opens a session, moves the arm to front and waits for a step button. Each **step button** (the 18 above, number = auto order) runs just that step.
- **전체 자동** (Auto all): runs all 18 steps in sequence, folds to stow and closes. **⏸ 일시정지 / P** (Pause): if you adjust the heading by hand while paused and resume, the remaining distance and angle stay as they were.
- **■ 중지** (Stop): stops and closes the session (`result.json`).
- **수동 주행** (Manual driving): W/S forward/back · A/D turn · Q/Z faster/slower · Space stop (sent on `cmd_vel_teleop`).
- **팔 자세** (Arm poses) table: stow · front · low · middle · top · footer · *-lookdown · *-forward-lookdown (14 poses, in degrees). Edits are saved to `<output folder>/poses.json` and used on the next run too. "이동" (Move) · "현재 자세 저장" (Save current pose).
- **수동 팔** (Manual arm): select a joint with 1–5, move with ↑/↓, per-joint "리셋" (Reset: servo reboot — `arm/reset`).
- Settings are locked while a session is open.

### Storage format

Data is saved **on the computer running maker** (`--out`, default `artifacts/data-maker`).

```text
artifacts/data-maker/session_YYYYmmdd_HHMMSS/
├── session.json        app · robot address · topics · step list · settings · arm poses
├── frames.jsonl        one line per image
├── result.json         done/failed · message · image count
├── 01_forward/
│   ├── rs_color/0001.jpg        D435 color (bytes as is if the robot sends JPEG)
│   ├── rs_depth/0001.png        16-bit PNG, unit mm (0 = none)
│   ├── rs_depth_vis/0001.jpg    depth colorized for humans (0.2 m blue → 3.0 m red)
│   └── pi_color/0001.jpg        Pi camera (only when present)
└── 02_front_left/ …
```

Fields of one `frames.jsonl` line: `index` · `phase` · `phase_title` · `phase_index` · `phase_step` · `phase_count` · `time` ·
`rs_color` · `rs_depth` · `rs_depth_vis` · `pi_color` (empty string if none) · `depth_stats{min_mm,max_mm,valid_ratio}` · `stamp{…}` · `size{…}` ·
`odom{x,y,yaw}` · `path_m` · `target{distance_m | joints,yaw_deg}` · `joints{…}`.

### Arguments (`--help`)

| Argument | Default (code `Options`) | Meaning |
|---|---|---|
| `--robot HOST[:PORT]` | `127.0.0.1:9000` | Robot SRF server |
| `--out DIR` | `artifacts/data-maker` | Output folder |
| `--session NAME` | `session_<date>_<time>` | Session folder name (`_2` appended if it exists) |
| `--forward-distance M` | 1.5 | Forward distance for step 1 |
| `--approach-distance M` | 0.5 | Extra forward distance for step 10 |
| `--forward-count N` | 5 | Images per forward step |
| `--yaw-deg DEG` / `--yaw-count N` | 30 / 5 | Angle / image count for left-right steps |
| `--speed MPS` | 0.12 | Forward speed limit |
| `--settle SEC` | 0.6 | Hold time before each image |
| `--color-topic` · `--depth-topic` · `--pi-topic` | `camera/color/image_raw` · `camera/depth/image_rect_raw` · `pi_camera/image_raw` | Subscribed topics |
| `--no-pi` | — | Proceed without the Pi camera |
| `--auto-start` · `--exit-when-done` | — | Auto all once the window opens · exit when done (for tests) |

(The `--help` text says `--speed` 0.05 · `--settle` 1.0, which differ from the code defaults. The table shows the code values.)

### What maker expects from the robot

- Topics: `camera/color/image_raw` · `camera/depth/image_rect_raw` (16UC1) · `odom` · `joint_states`. Commands: `cmd_vel_teleop` (wheels) · `arm_joint_command` (arm).
- Services: `controller_manager/switch_controller` (required — on start it enables `arm_command_controller` and disables `joint_trajectory_controller`, and reverts when done) · `arm/set_torque` (ignored if missing) · `arm/reset` (reset button).

---

## 2. engine-simulator-detector — simulator images + ground truth

```bash
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
# → artifacts/data-maker/engines/engine-simulator-detector/sim_v13/
```

Details: [engines/engine-simulator-detector/README.md](engines/engine-simulator-detector/README.md).

## 3. labeler — labeling and export

```bash
./data-maker/labeler/setting-venv.sh     # once
./data-maker/run-labeler.sh              # → http://127.0.0.1:7860/   stop: ./data-maker/stop-labeler.sh
```

The labeler opens **only sessions under `artifacts/data-maker/labeling/`**.
- Simulator sessions (`engines/…`) are copied into `labeling/` with the labeler's **가져오기** (Import) (the original is left untouched).
- maker sessions are either saved straight into `labeling/` (`OUT=artifacts/data-maker/labeling ./data-maker/run-maker.sh`) or moved there. Import only accepts sessions under `engines/`.

Details: [labeler/README.md](labeler/README.md).

## 4. Generating VLM training Q&A (optional)

```bash
./data-maker/make-vlm-data.sh artifacts/datasets/data-maker/v1     # → artifacts/datasets/data-maker/v1-vlm/{train,val,test}.jsonl
```

Builds VLM training jsonl from a dataset exported by the labeler, using `srf_recycling_ws_real_steps` (built by this script if missing) + `ml/vlm/vqa.py` (requires `ml/.venv`).

> Caveat (as the code stands): the root `CMakeLists.txt` has no `srf_recycling_ws_real_steps` target, so this currently fails at the build step.
