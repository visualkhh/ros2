# srf-recycling-ws — Recycling sorting

Mission workspace for Project 3, built on SRF. The robot drives a **closed maze (2.4 × 2.0 m)**, finds cans, PET bottles and paper cartons on the floor, picks them up,
drops each into one of **3 bins by type** along the east wall, then returns to its start position. It steers around cardboard boxes blocking the way; the robot body touching a box or wall costs points.

- Robot: ROBOTIS TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) + **wrist RealSense D435** — [`engine/description/turtlebot3_manipulation_description`](engine/description/turtlebot3_manipulation_description/README.md)
  (the front-facing Pi camera on the chassis only has a slot in the URDF; the engine and simulator currently have no driver or topic for it)
- New machine setup (build · venv · models · AI servers · deploying to pak): [documents/setup.md](documents/setup.md)
- Docs index: [documents/README.md](documents/README.md) — mission flow [mission.md](documents/mission.md) · architecture [architecture.md](documents/architecture.md) · engine [engine.md](documents/engine.md) · project brief [brief.md](documents/brief.md)

![Maze overview](documents/images/overview.png)

## At a glance — what runs where

| Part | Folder | What it does |
|---|---|---|
| Engine (robot program) | `engine/` | Sensor, wheel and arm drivers, SLAM · Nav2 · MoveIt, mission node (`mission_manager`), detection node (`object_detector`), VLA grasping (`vla_pilot`) |
| Simulator | `simulator/` | Runs the same engine against a MuJoCo physics maze and fake sensors (same code path as the real robot) |
| Web Viz | `viz/web/` | Browser on :8080 — cameras, map, mission commands, marker editing, arm control ([viz/web/README.md](viz/web/README.md)) |
| AI servers (PC) | `tools/`, `ml/` | Detection :8768 · VLA :8766 · AI API gateway :8769 — the robot calls them over HTTP ([ml/README.md](ml/README.md)) |
| Data | `data-maker/`, `simulator/tools/` | Collecting real-robot photos · labeling · auto-labeled simulator data · VLA demonstration recording |
| Hardware drivers | `../opencr-srf/`, `../lds03-srf/`, `../realsense-srf/` (submodules) | Each device with its sensor / control node — OpenCR (wheels, arm, IMU, buzzer + [firmware](../opencr-srf/firmware/README.md)), LDS-03 lidar, RealSense D435 |
| Maps · config | `artifacts/maps/`, `artifacts/configs/` | Maps + markers; mission policy, arm poses, model selection, detection filtering |

The robot stack, simulator stand-ins and web Viz skeleton were taken from `srf-default-ws` and are maintained separately in this project. The framework itself is the `srf` submodule one level up.

## Quick start

```bash
./build.sh                       # mac: build-mac/, Linux: build/  (targets: all robot simulator tests viz-web data-maker tools)
./run-tests.sh                   # unit tests for srf + this workspace
./run-simulator-vizweb-ai.sh     # detection server (:8768) + simulator + web Viz → http://localhost:8080/  → in the '분리수거' (Recycling) panel, "분리수거해" (sort the recycling)
./stop-simulator-vizweb-ai.sh
```

## Mission — what the code does today

Detailed flow, retries and judging: [documents/mission.md](documents/mission.md). Step-by-step architecture: [documents/software-architecture/](documents/software-architecture/README.md).

1. On a command ("분리수거해", "sort the recycling") it looks for all three: can, PET and paper. Commands are parsed with word rules (no LLM).
2. If the map has an object marker of a wanted type, it goes there; otherwise it visits search points `search_1..13` in order, sweeping with the wrist camera (paths are planned over cells `cell_*` and gates `gate_*`).
3. When it sees an object it approaches with **lock on** → grasps (default: scripted; optional: VLA for the grasp moment only) → confirms the grasp from gripper current.
4. It drives to the spot in front of that type's bin (`bin_3x_approach` marker), closes in using the lidar and drops the item. Bin positions are **known from map markers** (not detected).
5. Once all three types are in, it returns to `robot_home` and folds the arm.

Commands: `분리수거해` (sort the recycling) · `중지` (stop) · `중지하고 처음위치로` (stop and return to start) — from the web Viz 분리수거 panel. The policy (speed, distances, VLA on/off, etc.) is chosen from `artifacts/configs/policy/mission/*.yaml` and reloaded on every command.

## Simulator — Project 3 maze

```bash
./run-simulator.sh                                     # seed 42, one each of can · PET · paper, 1–3 boxes
./run-simulator.sh --seed 7 --scene multi --target can --items 4 --obstacles 2
./run-simulator-vizweb.sh                              # simulator + web Viz (:8080)
```

Layout (`RecyclingLayout` in `simulator/world/recycling_world.hpp`; origin = lower-left corner of the outer tape line):

| Item | Details |
|---|---|
| Walls | 12 outer panels (height 0.30 m — change it once the real panel height is measured) + inner partitions I1 (x 1.575, from the south side to 0.455) · I2 (x 0.82, from the north side to 1.55), 14 posts |
| Start | Start area (0.10, 0.10)–(0.75, 0.90); robot at (0.55, 0.55) facing +X |
| Bins | At x 2.20: can y 0.5 · PET 1.0 · paper 1.5. Measured interior 189 × 239 mm, height 160 mm, 25 mm lip at the opening. AprilTags 30 · 31 · 32 on the inner back wall |
| Items | Coke 250 ml can · Monster Ball soda 220 ml PET (no label, some drink left) · Choco/Matcha Emong 190 ml paper carton. Each 25 % crushed, half lying down (`--lying-ratio`), soft bodies (MuJoCo flex) |
| Obstacles | Cardboard box 20.5 × 7 × 20.5 cm, 150 g — can be pushed and knocked over. `--obstacles N` (default: 1–3 from the seed) |

![Bins](documents/images/bins.png)

Scenes (`--scene`, `--target`, `--items`, `--seed` — same seed, same layout):

| Scene | What it creates |
|---|---|
| `normal` | With a target: one target + other types; without: one each of can · PET · paper (random from the 4th item on) |
| `multi` | Two of the same type + the rest |
| `ambiguous` | Only non-target types (uncertain items were removed — effectively close to `absent`) |
| `absent` | No item of the target type (with no target, the maze is empty) |

| normal | multi | ambiguous | absent |
|---|---|---|---|
| ![](documents/images/camera_normal.png) | ![](documents/images/camera_multi.png) | ![](documents/images/camera_ambiguous.png) | ![](documents/images/camera_absent.png) |

(Above: `--target can`, wrist camera at the start position)

Physics · sensors:
- **MuJoCo** (2 ms step): grasping, pushing and tipping over come from contact and friction. The robot is built directly from the URDF.
- Lidar 360 beams at 10 Hz (0.12–3.5 m), IMU · encoder · wheel-slip noise, D435 color 640×360 69° · depth σ 5 mm. `--no-noise` turns it all off.
- Detection emulation: 0.55 s latency · 30 % drops · 8 % class flips (`SRF_SIM_DETECT_LATENCY/DROP/FLIP`).
- Penalties: counted each time a part of the robot body other than the arm tip, gripper or camera newly touches a box or wall.

Main options (`simulator/main.cpp`): `--seed` `--scene` `--target` `--items` `--lying-ratio` `--obstacles` `--bin-capacity` `--camera WxH` `--no-noise`
`--map NAME` `--no-map` `--slam` `--speed X` (0 = paused) `--headless` `--screenshot PATH` `--duration SEC` `--port` (default 9000).

Ground truth · test tools:
- Topic `recycling/truth` (String JSON, 250 ms): per item, type · position · lying · state (`work_area` `floor` `held` `on_robot` `bin`) · whether it is in the right bin, plus robot, boxes and penalty totals.
- Services `recycling/reset` (`{"seed":7,"scene":"multi","target":"can","items":3,"obstacles":2,"robot_home":true}`), `sim/edit` (move, knock over or add items and boxes — same as Ctrl+drag in the window).
- With `SIM_DEBUG_GRASP=1`, a `[truth]` log line every 1 s. Mission trials: `simulator/tools/recycle_trial.py mission|pick|deliver`; analysis: `simulator/tools/trial_report.py`.
- Headless images: `build-mac/srf_recycling_ws_snapshot --seed 7 --scene multi --target can --out DIR` → color · depth · overview · cell · closeup · side · front · truth.json.

## Maps · markers

Both the simulator and the real robot pick the map at startup in this order: `--map` > `artifacts/maps/map.json` (last map) > `recycling_facility`.
`recycling_facility` is a **ground-truth map** of the simulator layout drawn at 5 cm (for practice); for the real maze, build one with SLAM. Details: [artifacts/maps/README.md](artifacts/maps/README.md)

| Marker · zone | Meaning |
|---|---|
| `robot_home` | Start and return position |
| `search_1..13` | Search order |
| `bin_30/31/32` · `bin_3x_approach` | Bin positions · where to stand when dropping items |
| `cell_1..9` · `gate_1..10` | 3×3 cells and the passages between them — cell-level path planning (`nav_cell_planner`), "behind the wall" detection filtering |

Edit and save them in the web Viz "미션-마커" (Mission markers) tab (`map_catalog/save_map`).

## AI servers

The robot (Pi) does not run models; it calls servers on the PC over HTTP. Details: [ml/README.md](ml/README.md); addresses: [documents/network.md](documents/network.md)

| Server | Port | Caller in the engine | Start / stop |
|---|---|---|---|
| Detection (YOLO-OBB by default) | 8768 `POST /detect/<model>` | `object_detector` | `./run-ai-servers.sh` (= `run-detect-server.sh`) / `./stop-detect-server.sh` |
| VLA (SmolVLA) | 8766 `POST /act/<run>/<step>` | `vla_pilot` (only when enabled in the policy) | `./run-vla-server.sh [run/step]` / `./stop-vla-server.sh` |
| AI API gateway (cloude) | 8769 `POST /<provider>/vla` | `mission_manager` (`planner.mode=claude`) | `tools/run-cloude.sh` / `tools/stop-cloude.sh` ([README](tools/cloude/README.md)) |
| VLM · LLM | 8766 · 8767 | **No caller** (only the scripts remain) | `run-vlm-server.sh` · `run-llm-server.sh` |

- VLA and VLM both use 8766, so they cannot run together on one PC.
- Models in use: `artifacts/configs/ml/model.json` (change them in the web Viz Object Detector · VLA panels and the nodes rewrite it).
- `./status-ai-servers.sh` (detection only by default), `./stop-ai-servers.sh` (does not stop cloude).

## Real robot

```bash
./tools/cross/ship-pak.sh        # arm64 cross-build on the PC → deploy to pak (build-pi.sh + deploy-pi.sh)
# on pak
~/srf-robot/srf-recycling-ws/run.sh     # srf_recycling_ws_real, starts from the last map and pose
./stop.sh
./run-viz-web.sh                 # on the PC, attach the web Viz to pak.local:9000
```

Options, nodes, topics: [documents/engine.md](documents/engine.md). Data collection: [data-maker/README.md](data-maker/README.md) (real-robot photos · labeler at http://127.0.0.1:7860/).

## Run · stop scripts (workspace root)

| What | Run | Stop |
|---|---|---|
| Simulator (Qt window) | `./run-simulator.sh` | `./stop-simulator.sh` |
| Simulator + web Viz | `./run-simulator-vizweb.sh` | `./stop-simulator.sh` |
| Detection server + simulator + web Viz | `./run-simulator-vizweb-ai.sh` | `./stop-simulator-vizweb-ai.sh` |
| Web Viz (attach to real robot) | `./run-viz-web.sh` | `./stop-viz-web.sh` |
| AI servers | see table above | `./stop-ai-servers.sh` |
| Real robot (pak) | `run.sh` | `./stop.sh` |
