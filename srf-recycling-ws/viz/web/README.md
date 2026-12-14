# Web Viz — view and control the robot from a browser

Goal: view and command the robot (real pak or simulator) **from a single browser**. No GUI programs are installed on the Pi.
On the PC, a gateway (`srf_recycling_ws_viz_web`) connects to the robot's SRF server (TCP 9000), and the browser connects to this gateway over HTTP + WebSocket.

```text
browser ──HTTP/WebSocket (:8080, /ws)── srf_recycling_ws_viz_web (PC) ──SRF (TCP :9000)── robot engine (pak) / simulator
```

Why: robot topics are SRF binary frames that a browser cannot read directly. The gateway relays topics (frames passed through unchanged over WebSocket),
and its RPCs handle the srf service and action calls the browser cannot make. The gateway core is srf's `srf::viz_web` (`../srf/viz/web/`);
this folder only adds the **plugins and RPCs** specific to the recycling robot.

## Running

```bash
./run-viz-web.sh                      # builds (./build.sh viz-web), attaches to pak.local:9000, serves http://localhost:8080/
SRF_RECYCLING_WS_VIZ_HOST=10.42.0.203 ./run-viz-web.sh
./stop-viz-web.sh                     # sends INT to the srf_recycling_ws_viz_web process → KILL after 3 s
```

| Environment variable (`run-viz-web.sh`) | Default | Meaning |
|---|---|---|
| `SRF_RECYCLING_WS_VIZ_HOST` | `pak.local` | Robot address |
| `SRF_RECYCLING_WS_VIZ_PORT` | `9000` | Robot SRF port |
| `SRF_RECYCLING_WS_VIZ_WEB_PORT` | `8080` | Port the browser connects to |
| `SRF_RECYCLING_WS_VIZ_WEB_BIND` | `0.0.0.0` | Bind address (reachable from other devices on the same network) |

Remaining arguments are passed to the binary. Binary arguments: `--robot HOST:PORT` · `--port` · `--bind` · `--token` (same token as the robot) · `--www DIR`.
Binary location: `$SRF_BUILD_DIR/viz/web/srf_recycling_ws_viz_web` (Linux `../srf/build/…`, macOS `../srf/build-mac/…` — `paths.sh`).

With the simulator: `./run-simulator-vizweb.sh` (simulator :9000 + web :8080, log `/tmp/srf_recycling_ws_simulator_vizweb.log`);
with the detection server as well: `./run-simulator-vizweb-ai.sh` (stop with `./stop-simulator-vizweb-ai.sh`). `./stop-simulator.sh` also stops the web Viz.

## Files

| File | What it does |
|---|---|
| `viz/web/main.cpp` | Plugin registration · relayed topics · RPCs (below) |
| `viz/web/CMakeLists.txt` | Hooks into the srf build via `-DSRF_VIZ_WEB_PROJECT_DIR=<this folder>` (`build_viz_web` in `build.sh`) |
| `viz/web/www/plugins/*.js` | Project plugins. Looked up before the srf core `www` |
| `viz/web/www/meshes` | Link to `engine/description/turtlebot3_manipulation_description/meshes` (3D robot model) |

## Screen — center tabs (views)

| Tab | Source | What it does |
|---|---|---|
| Map · 3D | srf core (`app.js`) | 2D map · 3D scene (robot · laser · path …) |
| Map Editor | srf core `mapeditor` | Paint map cells · save |
| **Camera** | `camera.js` | Wrist D435 color · depth images, detection boxes overlaid (`object_detector/seen`), field of view (`camera/fov`) |
| **MoveIt** | `moveit.js` | Set the arm target pose by dragging |
| **미션-마커** (Mission markers) | `mission.js` | Place bin areas, approach spots, start point (`robot_home`), cells, gates and search points on the map and save them to the map's `markers`; cell path planning, preview and move |

## Screen — right-hand panels

| Panel | Source | What it does |
|---|---|---|
| SLAM / Map | core `slam` | Build · load maps |
| Navigation | core `navigation` | Send goals · cancel |
| Teleop | core `teleop` | Manual driving |
| Diagnostics | core `diagnostics` | Diagnostic items |
| 지도 마커 · 구역 (Map markers · zones) | core `markers` | Edit markers and zones |
| 스케줄 (Schedule) | core `scheduler` | Action goals at set times |
| Resources | core `resources` | CPU · RAM · temperature, etc. |
| **OpenCR** | `opencr.js` | Battery (3S 9.6–12.6 V, rough %) · wheel current and temperature · uptime · link errors · LDS-03 status (`diagnostics`), buzzer Beep |
| **MoveIt** | `moveit.js` | HOME · STOW presets, Plan · Execute · Cancel, planner and controller selection, trajectory scrubbing (`moveit/*` RPCs) |
| **Manipulator** | `manipulator.js` | Joint sliders (joint1–4 · gripper), torque for all or per joint, E-STOP, pose presets, copy current values, record an arm moved by hand (one line every 0.1 s) |
| **분리수거** (Recycling) | `recycle.js` | Recycle · stop · stop and return to start, mission policy selection (`recycle/policies`), handling of VLA failures, detection view, status (`recycle/status`), detection and VLA lines |
| **미션** (Mission) | `mission.js` | Skill list, status and resources in use (`skills/status`), run a single skill (`recycle/start {skill}`) · stop (`skills/stop`) |
| **Object Detector** | `object_detector.js` | Detection view on/off, detection server and model selection (`object_detector/model`), requests · stats · last response |
| **RealSense** | `realsense.js` | Wrist D435 depth processing (`depth_processor`): floor noise filter (floor plane fit) on / off (`depth_processor/set_floor_fit`), corrected angle and height for this frame, corrected camera pose (`camera/depth/image_rect_raw/process/pose`) |
| **VLA** | `vla.js` | Grasp method (script · VLA server · cloude-ai) · server and model selection (`vla_pilot/model`), last result · requests · stats |

Bold entries are this folder's plugins (`registry.add` in `main.cpp`). `register_core_web_plugins` enables the 8 core plugins above.

## What the gateway does (`main.cpp`)

Relayed topics (in addition to the core default topics): `arm_status` · `map_name` · `moveit_status` · `moveit_state` · `moveit_target_pose` · `moveit_arm` · `moveit_path` ·
`recycle/status` · `object_detector/seen` · `object_detector/status` · `vla_pilot/status` · `recycling/truth` (simulator ground truth) · `camera/color/image_raw` · `camera/depth/image_rect_raw`.

RPCs (browser → gateway → robot service or action):

| RPC | Robot side |
|---|---|
| `moveit/send_goal` · `moveit/cancel` · `moveit/scrub` | MoveIt action · `move_group/scrub` service |
| `arm/set_torque` · `arm/set_torque_joints` · `arm/stop` · `arm/reset` · `buzzer` | Services of the same name |
| `recycle/start` | Goal to the `recycle` action (command sentence or `{skill, …}`) |
| `recycle/stop` · `object_detector/watch` | Trigger services |
| `nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` · `recycle/policies` · `skills/stop` · `object_detector/model` · `vla_pilot/model` | Services exchanging JSON text |

The web Viz never connects to the AI servers (detector · VLA) directly. Robot nodes measure server status and stats and publish them on `*/status` topics.
