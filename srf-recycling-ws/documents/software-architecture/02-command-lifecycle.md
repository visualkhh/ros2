# 02. Lifecycle of one command

[Architecture contents](README.md)

## Goal

From the moment a command arrives until it ends: (1) no two commands use the same arm or wheels at once, (2) it can be stopped at any time, and (3) progress is visible on screen.

## Sequence (example: "분리수거해" — "sort the recycling")

```mermaid
sequenceDiagram
  actor U as User
  participant W as viz web (recycle.js · mission.js)
  participant S as viz-web server (viz/web/main.cpp)
  participant M as mission_manager
  participant D as object_detector
  participant N as bt_navigator
  participant A as move_group (MoveIt)

  U->>W: Recycle button
  W->>S: RPC recycle/start {text:"분리수거해"}
  S->>M: action recycle goal (String)
  M->>M: goal callback: skill name · resource check (reject on overlap)
  S-->>W: {accepted, goal_id}
  M->>M: run → skills_.start → run_skill
  M->>M: reload arm poses · policy YAML · aiming offset · model.json
  M->>D: service object_detector/set_watch(true)
  D-->>M: topic object_detector/seen · tracks, map_markers
  M->>N: action navigate_through_poses (cell waypoints)
  M->>A: action move_action (pose · fingertip)
  M-->>W: topic recycle/status (state · phase · detail)
  M-->>W: topic skills/status (skill table · every 1 s)
  M-->>S: action result {ok, state, detail|error, policy}
```

## Step by step

1. **Intake** — viz cannot call SRF actions directly, so it goes through the viz-web server's RPC `recycle/start`. If the body is `{skill, …}` it is sent as JSON as-is; otherwise `text` is sent as the goal (`viz/web/main.cpp:191-205`).
2. **Goal callback (accept or not)** — sentence → skill name (`skill_of`, `mission_manager.cpp:51-57`). If another skill is using a resource this skill needs (arm, wheels, gripper), the goal is **rejected** and the reason is recorded under `rejected` in `skills/status`. `home` and unknown commands are accepted for now (`mission_manager.cpp:350-362`). Up to 5 goals can run at once (camera skills such as detection and drive tracking run alongside arm skills).
3. **Run (`run`)** — an unknown command ends as `failed`. `detect` · `shape_detect` · `grip_check` · `drive_track` · `remember` hold no resources and run separately. `home` first stops whatever is running and waits up to 10 s for resources to be released. Everything else is marked in use by `skills_.start()` and goes to `run_skill()` (`mission_manager.cpp:483-533`).
4. **Prepare (`run_skill`)** — increments `generation_` (a running run sees this number change and stops). Arm poses and actions (`manipulator.json`), the policy YAML, the gripper aiming offset (`artifacts/configs/offset/<real|sim>_vla_gripper_offset.json`) and the pick method (`model.json planner.mode`) are **reloaded on every command** (`mission_manager.cpp:679-753`). Precedence: policy file < model.json < command arguments.
5. **Skill execution** — calls the matching `skill_*` (`mission_manager.cpp:764-816`), or for `recycle`, the mission loop ([04](04-sorting-mission.md)).
6. **End** — `finish()` clears the phase, plays the done/failed sound for `recycle`, and publishes the final state on `recycle/status`. The result JSON `{command, ok, state, detail|error, policy, …}` goes back as the action result and stays in the skill table as done, failed or stopped (`mission_manager.cpp:670-678`, `:525-532`). Exceptions (e.g. a missing pose) are caught so the skill is never left marked in use (`:518-524`).

## State values

| Where | Values |
|---|---|
| `recycle/status` `state` | `idle` · `running` · `done` · `failed` · `stopped` (`mission_manager.hpp:39`) |
| `recycle/status` `phase` | `탐색` (search) · `대상 이동` (to target) · `lockon 접근` (lock-on approach) · `pick` · `picked` · `bin 이동` (to bin) · `bin 접근` (bin approach) · `place` · `귀환` (return) (per skill: `줍기` (pick up) · `넣기` (put in) · `이동` (move) · `치우기` (clear away) · `둘러보기` (look around) …) |
| Skill state (`skills/status`) | `대기` (idle) · `사용중` (in use) · `완료` (done) · `실패` (failed) · `중지` (stopped) (`skills/skills.hpp:25-30`) |
| action result `state` | `done` · `failed` · `stopped` · `rejected` |

## On startup

When the engine starts or the OpenCR restarts (`joint_states` drops for more than 5 s and then comes back), the arm is folded — pose skill `stow`, up to 5 times at 3 s intervals (`mission_manager.cpp:422-455`). If another skill is using the arm, it is left to that skill.

[Previous: system layout](01-system-overview.md) · [Next: boundaries with the AI servers](03-ai-responsibilities.md)
