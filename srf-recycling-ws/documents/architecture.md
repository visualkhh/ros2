# Architecture — srf-recycling-ws

This document shows on one page **what lives where, which processes run it, and how data and models flow**.
Node and topic details: [engine.md](engine.md); mission flow: [mission.md](mission.md) and [software-architecture/](software-architecture/README.md).

## 1. Repository

| Folder | Content |
|---|---|
| `engine/` | The robot program. `engine.cpp` assembles the nodes; `run.cpp` plugs in the real devices. `nodes/` = mission · detect · nav · vla · status, `description/` = URDF · SRDF · meshes. Device drivers (OpenCR · LDS-03 · RealSense, with their sensor / control nodes) come from the `../opencr-srf`, `../lds03-srf`, `../realsense-srf` submodules |
| `simulator/` | `main.cpp` plugs simulator devices into the same `Engine`. `world/` maze · items · bins, `robot/` robot physics, `render/` · `view/` drawing, `hardwares/` fake sensors, `tools/` snapshot · dataset · VLA demos · test scripts |
| `viz/web/` | Web viz gateway (C++) + browser plugins (`www/plugins/`) |
| `tools/` | AI servers (`detector.py` detection, `vla_server.py` VLA, `cloude/` AI API gateway), cross-build (`cross/`) |
| `ml/` | Training — `yolo-obb` · `yolo-seg` · `detector` (detection), `vla` (SmolVLA), `vlm` · `llm` (not currently used by the engine) |
| `data-maker/` | Real-robot photo collection app (`maker/`), labeler (`labeler/`), simulator data engines (`engines/`) |
| `artifacts/` | `maps/` maps + markers, `configs/` policies · poses · model selection · detection filters, `models/` · `ml/` models (outside git), `logs/` |
| `tests/` | Unit tests (`srf_recycling_ws_tests`) |

## 2. Processes

```mermaid
flowchart LR
  subgraph PI["Robot pak (Raspberry Pi)"]
    REAL["srf_recycling_ws_real<br/>(engine + real devices)"]
    OPENCR["OpenCR firmware<br/>wheels · arm · gripper · IMU"]
    REAL -- "/dev/opencr 115200" --> OPENCR
  end
  subgraph PC["PC (pa200)"]
    SIM["srf_recycling_ws_simulator<br/>(engine + MuJoCo maze)"]
    VIZ["Web viz gateway :8080"]
    DET["Detection server :8768"]
    VLA["VLA server :8766"]
    CLD["AI API gateway :8769"]
  end
  BROWSER["Browser"] --> VIZ
  VIZ -- "srf peer :9000" --> REAL
  VIZ -. "or" .-> SIM
  REAL -- "HTTP /detect" --> DET
  REAL -- "HTTP /act (when enabled)" --> VLA
  REAL -- "HTTP /#lt;provider#gt;/vla (planner=claude)" --> CLD
  SIM -- HTTP --> DET
```

- **The real robot and the simulator use the same `Engine`** — there is one copy of the mission · detection · Nav2 · MoveIt code, so behavior fixed in the simulator carries over to the real robot unchanged. Only the devices (real / fake) and the clock (real / simulated) differ.
- The robot doesn't run models — too slow on a Pi. Models live on PC servers and are called over HTTP. If a server is missing or slow, the robot falls back to scripted behavior.

## 3. Inside the engine (summary)

```mermaid
flowchart TB
  CAM["RealSense color/depth"] --> DETN["object_detector"]
  DETN -- "item_* / box_* markers · seen · tracks" --> MM["mission_manager<br/>(decisions · sequencing · retries)"]
  MM -- "navigate_through_poses" --> NAV["Nav2 (bt_navigator…)"]
  MM -- "plan_route()" --> CELL["nav_cell_planner"]
  MM -- "vla_pick (optional)" --> VP["vla_pilot"]
  MM -- "cmd_vel_recycle (50)" --> TM["twist_mux"]
  NAV -- "cmd_vel_nav (10)" --> TM
  VP --> TM
  TM --> SM["velocity_smoother → collision_monitor → cmd_vel"]
  MM -- "arm_joint_command_mission (50)" --> JM["joint_state_mux"]
  VP --> JM
  JM --> ARM["arm_command_controller → OpenCR"]
```

- Only one wheel command and one arm command go out, chosen by priority muxes (teleop 100 > mission 50 > servo 40 / Nav2 · MoveIt 10). Rationale and details: [software-architecture/05](software-architecture/05-communication-and-cancel.md).
- Localization: EKF (odom) + Cartographer (map); at startup the robot resumes the last map and pose from `artifacts/maps/map.json`.

## 4. Data · model flow

```mermaid
flowchart LR
  SIMD["simulator/tools/dataset.cpp<br/>(automatic ground truth)"] --> LJ["labels.jsonl"]
  MAKER["data-maker (real-robot photos)"] --> LAB["labeler (draft + touch-up)"] --> LJ
  LJ --> YOLO["ml/yolo-obb convert → train"] --> MDL["artifacts/models/detector/#lt;name#gt;"] --> DS["Detection server :8768"]
  DEMO["simulator/tools/vla_demos.cpp<br/>(ground-truth teacher, --pick-only)"] --> LR["ml/vla/to_lerobot.py"] --> TR["lerobot-train (smolvla_base)"] --> RUN["artifacts/ml/vla/runs/#lt;run#gt;/checkpoints"] --> VS["VLA server :8766"]
```

- `artifacts/configs/ml/model.json` decides which models are used. Details: [ml/README.md](../ml/README.md), [data-maker/README.md](../data-maker/README.md).
- VLA input: RealSense color + depth, state 9 (4 joints · gripper position · gripper current · target xyz). Output: a 50-step action chunk (2 velocities · 4 joints · gripper · done).
  If the model's state size differs from the engine's, the server rejects it — check this when changing the VLA run in `model.json`.
