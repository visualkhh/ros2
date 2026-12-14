# Recycling Workspace Software Architecture

> Scope: how the mission, detection, navigation and VLA nodes in `srf-recycling-ws` work together. For the engine base layer (hardware, sensors, SRF framework), see [../engine.md](../engine.md).
> Everything here reflects the current source code. For a summary of the mission rules, see [../mission.md](../mission.md).

## The big picture

```mermaid
flowchart LR
  UI[viz web<br/>Recycle tab · mission panel] -->|RPC recycle/start| WEB[viz-web server]
  WEB -->|action recycle| M[mission_manager]
  UI -->|service recycle/stop · skills/stop| M
  M -->|service object_detector/set_watch| D[object_detector]
  D -->|HTTP POST /detect/model| DS[(detection server<br/>tools/detect_server.py :8768)]
  D -->|topic object_detector/seen · tracks| M
  D -->|service map_marker/upsert · remove| MK[map_marker]
  MK -->|topic map_markers| M
  M -->|plan_route function → action navigate_through_poses| NAV[bt_navigator / Nav2]
  M -->|action move_action| MV[MoveIt move_group]
  M -->|action vla_pick| V[vla_pilot]
  V -->|HTTP POST /act/model| VS[(VLA server<br/>tools/vla_server.py :8766)]
  M -->|HTTP POST /provider/vla| AI[(AI server<br/>tools/cloude/cloude_ai_server.py :8769)]
  M -->|topic recycle/status · skills/status| UI
```

### One "sort the recycling" command

1. viz calls RPC `recycle/start {text}`, and the viz-web server sends a goal to action `recycle` (`viz/web/main.cpp:184-197`).
2. `mission_manager` maps the sentence to skill `recycle` and checks that no other skill is using the arm, wheels or gripper (`engine/nodes/mission/mission_manager.cpp:348-363`, `:483-533`).
3. It reloads the policy YAML, arm poses and gripper aiming offset (`mission_manager.cpp:686-753`).
4. It turns detection on (`object_detector/set_watch`). If the map already has a marker for a wanted type, it goes there first; otherwise it heads to search points.
5. In front of the target it locks on with the wrist camera → picks (VLA, AI plan or script, whichever the policy chose) → confirms the grasp.
6. It drives to the bin for that type, known from its map marker, releases, and checks that the fingertips were inside the bin box.
7. Once all three types are in, it returns to `robot_home`, folds the arm and reports `done`. Progress is published continuously on `recycle/status` and `skills/status`.

## Contents

- [01. System layout and roles](01-system-overview.md) — node map, who owns what, PC and robot placement
- [02. Lifecycle of one command](02-command-lifecycle.md) — goal intake, skill resource check, policy loading, execution, result
- [03. Boundaries with the AI servers](03-ai-responsibilities.md) — what the detection, VLA and AI-plan servers take and return; detections → object markers
- [04. Recycling mission in detail](04-sorting-mission.md) — target selection, driving, lock-on, picking, placing, retries, skill list, key parameters
- [05. Topics, services, actions and cancel](05-communication-and-cancel.md) — names, velocity and arm command priorities, stopping
- [06. Safety, failure and testing](06-safety-and-testing.md) — safety checks in the code, test list

## Design principles (goal → reason)

- **One mission node makes the decisions.** `mission_manager` owns target selection, ordering, retries and success judgement. The AI servers only answer "what is in this image" (detection) and "what is the next arm motion" (VLA, AI plan). That way the mission rules stay the same when the AI is swapped out or turned off.
- **Every feature is a skill.** A skill declares the resources it uses (arm, wheels, gripper, camera), and a later request whose resources overlap is rejected (`engine/nodes/mission/skills/skills.cpp:16-36`, `:65-76`). This prevents two commands from moving the same arm at once.
- **Numbers live outside the code.** Thresholds, timings and speeds are in the policy YAML (`artifacts/configs/policy/mission/`), arm poses in `artifacts/configs/poses/manipulator.json`, model and server choices in `artifacts/configs/ml/model.json`. They are reloaded on every command, so they can be tuned on the real robot without a rebuild.
- **AI output is never trusted as-is.** VLA actions are clipped to joint limits and velocity caps, AI-plan joints get range and floor checks before moving, and grasps are re-checked using gripper current and position.
- **Map for far, eyes for near.** Routes use map markers and cell paths; right before grasping, the wrist camera image is measured again.

## Following it in code

- Mission: `engine/nodes/mission/mission_manager.hpp` · `mission_manager.cpp` · `mission_policy.hpp` · `skills/*.cpp`
- Detection: `engine/nodes/detect/object_detector.hpp` · `perception.hpp` · `object_marks.hpp` · `gripper_mask.hpp` · `detect_ignore.hpp`
- Navigation: `engine/nodes/nav/nav_cell_planner.hpp`
- VLA: `engine/nodes/vla/vla_pilot.hpp`
- Where nodes are created: `engine/engine.cpp:126-146`, `:398`
- Tests: `tests/test_mission_manager.cpp` and others ([06](06-safety-and-testing.md#tests))

[Back to the workspace README](../../README.md)
