# 01. System layout and roles

[Architecture contents](README.md)

## Goal

Within one engine process, split "mission decisions", "seeing objects", "finding the way" and "driving the arm with VLA" into separate nodes, and move the heavy neural networks out to HTTP servers on a PC. Each node only needs to know its own job, and the servers can run anywhere there is a GPU.

## Node map

```text
engine (engine/engine.cpp — on the robot for real hardware, on the PC for the simulator; same engine)
├─ mission_manager      the recycling mission and all skills (decisions · ordering · retries · success judgement)
├─ object_detector      wrist RealSense image → detection server → 3D position → object markers (tracks)   [when enable_camera]
├─ vla_pilot            action vla_pick — sends the VLA server's action chunks to the wheels and arm       [when enable_camera]
├─ nav_cell_planner     cell/gate route services (nav_cell/*) — called by viz                              [when enable_nav2]
└─ (SRF base nodes) bt_navigator · planner/controller · costmap · map_marker · move_group (MoveIt)
                   · twist_mux · velocity_smoother · collision_monitor · joint_state_mux · arm_servo …

HTTP servers on the PC
├─ tools/detect_server.py         :8768  POST /detect/<model>  object and box bboxes (+ OBB angle · contour) + AprilTag
├─ tools/vla_server.py            :8766  POST /act/<run>/<step>  SmolVLA action chunks
└─ tools/cloude/cloude_ai_server.py :8769  POST /<provider>/vla  grasp point and joint sequence via Claude · OpenCode
```

Sources: node creation `engine/engine.cpp:126-146` (object_detector, vla_pilot, mission_manager), `:398` (nav_cell_planner). Default server addresses: `object_detector.hpp:44` (`127.0.0.1:8768/detect`), `mission_policy.hpp:181` (VLA `pa200.local:8766/act`), `:191` (AI `10.42.0.31:8769/opencode-go/vla`). The server and model chosen in viz are saved in `artifacts/configs/ml/model.json` and survive restarts (`engine/nodes/model_config.hpp`).

## Who owns what

| Component | Owns | Does not own |
|---|---|---|
| `mission_manager` (`engine/nodes/mission/`) | receiving commands, skill resource management, target selection, drive monitoring, lock-on, picking (script, AI plan), grasp check, placing and success judgement, retries, status reporting | image neural networks, path planning algorithms, joint trajectory planning |
| `object_detector` (`engine/nodes/detect/`) | sending images (up to 12 frames stacked), filtering out the gripper, arm and small boxes, 3D position, long axis and standing/lying from depth, object tracks = adding and removing map markers | choosing which object to pick |
| `vla_pilot` (`engine/nodes/vla/`) | sending observations to the VLA server and issuing action chunks to the wheels and arm at 10 Hz, applying joint offsets, measuring server health (`/health`) | grasp and success judgement (the mission does that) |
| `nav_cell_planner` (`engine/nodes/nav/`) | shortest path on the cell/gate graph (Dijkstra) → waypoints. The mission calls the same function `plan_route()` directly | obstacle avoidance (the Nav2 costmap does that) |
| Nav2 (`bt_navigator` …) | driving along waypoints, avoiding boxes and people with the costmap obstacle layer | choosing goals |
| MoveIt (`move_group`) | trajectories to arm joint goals and fingertip goals | where to pick |
| Detection server | bbox, type, angle, contour, tags | 3D and tracking (the engine does that) |
| VLA server | image + state → 50-step action `[v, w, j1~4, grip, done]` | when to stop (vla_pilot and the mission cut it off) |
| AI plan server | image + state → object box, standing/lying, small body adjustments, joint sequence | execution (the mission checks, then executes) |

## Keeping wheel and arm commands from mixing

Several nodes drive the same wheels and arm, so there are priority muxes.

- Wheels: `twist_mux` — teleop 100 > `cmd_vel_recycle` 50 (mission, vla_pilot) > `cmd_vel_nav` 10 (Nav2) (`engine/engine.cpp:404-417`). When the mission closes in on a bin or locks on, it briefly overrides Nav2 from above instead of cancelling it.
- Arm: `joint_state_mux` — teleop 100 > mission 50 (`arm_joint_command_mission`: head motion while driving, vla_pilot) > servo 40 (`arm_servo/joint_target`: lock-on, tracking) > MoveIt 10 (`engine.cpp:197`).
- `collision_monitor` does not watch `cmd_vel_recycle` — those are deliberate approach steps toward objects and bins and must not be blocked. Instead the mission stops on its own using the lidar (`engine.cpp:446-447`).

## Where things run

- Engine (all nodes): on the robot (Pi) for real hardware, on the PC for the simulator.
- Servers: detection and VLA on the GPU PC (default `pa200`), the AI plan server on the PC. Launch scripts `run-detect-server.sh` · `run-vla-server.sh` · `tools/run-cloude.sh`.
- The `run-llm-server.sh` and `run-vlm-server.sh` (LLM, VLM server) scripts are in the repo, but **no current engine node calls these servers** ([03](03-ai-responsibilities.md#llm--vlm)).

[Next: lifecycle of one command →](02-command-lifecycle.md)
