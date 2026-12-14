# 05. Topics, services, actions and cancel

[Architecture contents](README.md)

## What to use when

| Mechanism | Used for | Examples |
|---|---|---|
| Action | long-running work that needs cancel and a result | `recycle`, `vla_pick`, `navigate_through_poses`, `move_action` |
| Service | short request/response | `recycle/stop`, `skills/stop`, `object_detector/set_watch` |
| Topic | state, sensor and command streams | `recycle/status`, `object_detector/seen`, `cmd_vel_recycle` |
| HTTP | AI servers outside the engine | detection, VLA and AI plan servers |

The goal, feedback and result of `recycle` and `vla_pick` are all String (JSON or a sentence). The network codec is registered on both the robot and viz-web with `register_recycle_action_codec()` (`mission_manager.hpp:47-75`).

## Names

### mission_manager (`mission_manager.cpp:277-457`)

| Kind | Name | Content |
|---|---|---|
| action server | `recycle` | goal = command sentence or `{"skill", …}` · result = `{command, ok, state, detail|error, policy, …}` |
| service | `recycle/stop` (Trigger) | stop all skills |
| service | `skills/stop` (String `{"skill"}`) | stop one skill |
| service | `recycle/policies` (String) | policy file list `{default, policies:[{name, vla, url, fallback, warnings}]}` |
| publishes | `recycle/status` (latched) | `{state, command, detail, phase, target}` |
| publishes | `skills/status` (latched, on change + every 1 s) | per-skill state · progress text · result · resources, last rejection, pose and action lists |
| publishes | `cmd_vel_recycle` | approach steps toward bins and objects, lock-on, small body adjustments (twist_mux 50) |
| publishes | `arm_joint_command_mission` | head motion while driving (joint_state_mux 50) |
| publishes | `arm_servo/joint_target` | lock-on and tracking image servoing (mux 40) |
| publishes | `object_detector/lock` | held track id (viz LOCK indicator) |
| publishes | `buzzer/play` | phase sounds (`mission_start` · `mission_pick` …) |
| subscribes | `map` · `map_markers` · `scan` · `joint_states` · `camera/color/image_raw` · `camera/depth/image_rect_raw` · `object_detector/seen` · `object_detector/tracks` | |
| calls | action `navigate_through_poses` · `move_action` · `vla_pick` | |
| calls | service `object_detector/set_watch` · `remember` · `forget`, `map_marker/upsert` · `remove` (target indicator `target_object`) | |

### object_detector (`object_detector.hpp:21-36`)

| Kind | Name | Content |
|---|---|---|
| service | `object_detector/watch` (Trigger, toggle) · `set_watch` (SetBool) | detection on/off |
| service | `object_detector/model` (String `{name}` or `{url}`) | choose detection model and server → `model.json` |
| service | `object_detector/remember` · `forget` | memory markers |
| publishes | `object_detector/seen` | per frame `{camera, stamp, objects[{category, label, bbox, angle, base, axis_yaw, elongation, size, pose, track{id,state,confidence}, locked?}], tags, gripper, ignore_mask}` |
| publishes | `object_detector/tracks` (latched) | all tracks |
| publishes | `object_detector/status` (latched) | on/off · errors · frames per second · round trip · last response · server `/health` |
| publishes | `camera/fov` (latched) | field of view (drawn by viz) |
| calls | `map_marker/upsert` · `remove` | object markers |

### vla_pilot (`vla_pilot.hpp:19-31`)

| Kind | Name | Content |
|---|---|---|
| action server | `vla_pick` | goal `{task, url, target, execute_steps, hz, timeout_s}` · result `{ok, reason, steps, requests, mean_ms}` |
| service | `vla_pilot/model` (String) | writes the VLA server and model, pick method (`pick_mode`) and AI plan server (`planner_url`) to `model.json` |
| publishes | `vla_pilot/status` (latched) | progress, last result, request/response stats, `/health` of the VLA servers and AI plan servers (every 3 s) |
| publishes | `cmd_vel_recycle` · `arm_joint_command_mission` | VLA actions |

### nav_cell_planner (`nav_cell_planner.hpp:16-24`)

`nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` (String JSON). viz uses these to preview and send cell routes. The mission does not go through these services; it calls the same `plan_route()` function directly.

### viz side (`viz/web/main.cpp:184-215`)

The browser cannot call SRF directly, so it goes through viz-web server RPCs: `recycle/start` (→ action `recycle`), `recycle/stop`, `skills/stop`, `recycle/policies`, `nav_cell/*`, `object_detector/model`, `vla_pilot/model`. The UI subscribes to `recycle/status` · `skills/status` · `object_detector/seen` · `object_detector/status` · `vla_pilot/status` · `map_markers` (`viz/web/www/plugins/recycle.js` · `mission.js` · `manipulator.js`).

## Priority muxes — why

The mission, VLA, Nav2, MoveIt and human teleop all drive the same wheels and arm. Instead of cancelling and resending commands, a **priority mux** overrides briefly:

- Wheels `twist_mux`: teleop 100 > `cmd_vel_recycle` 50 > `cmd_vel_nav` 10 (timeout 0.5 s · 0.3 s) (`engine/engine.cpp:404-417`). So the Nav2 route can stay in place while the mission closes in on a bin.
- Arm `joint_state_mux`: teleop 100 > mission 50 > servo 40 > MoveIt 10 (`engine.cpp:197`). After holding the head, the mission waits for the mux timeout (0.6 s, `lockon.release_wait_s`) before a MoveIt motion, or 1.1 s if drive tracking was using servo — otherwise the start of the trajectory got swallowed and the arm jerked (`mission_manager.cpp:2639-2652`).

## Cancel and stop

```mermaid
flowchart LR
  A[recycle/stop] -->|generation_ +1 · stop signal to continuous skills| G
  B[skills/stop arm·wheel skill] -->|generation_ +1| G
  C[new command run_skill] -->|generation_ +1| G
  D[home command] -->|generation_ +1 · wait 10 s for resources to free| G
  E[action cancel] -->|is_cancel_requested| G
  G[alive = false] --> H[cancel nav goal · cancel MoveIt goal · cancel vla_pick · wheels 0]
```

- **generation**: `run_skill()` increments `generation_` when it starts and carries that value along. Every wait loop checks `alive(handle, generation)` (= the number is unchanged and no action cancel was requested); if false, it cancels its child goals and exits (`mission_manager.hpp:238`, `:1044-1047`, `:2599-2603`, `:2663-2667`).
- **Arm and wheel skills run one at a time**, so a single generation is enough. Continuous skills that hold no resources (`detect` · `shape_detect` · `drive_track` · `grip_check`) each use their own stop flag (`:392-420`).
- If nothing is running, `recycle/stop` returns `false, "하던 미션이 없다"` ("no mission running").
- When stopped, the robot **stays where it is** (arm in its last pose). To go back to the start, use `중지하고 처음위치로` (Stop and go home).
- When its own goal is cancelled, `vla_pilot` stops the wheels and ends with `reason: cancel` (`vla_pilot.cpp:399`).

[Previous: recycling mission](04-sorting-mission.md) · [Next: safety and testing](06-safety-and-testing.md)
