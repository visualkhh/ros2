# 04. Recycling mission in detail

[Architecture contents](README.md) · Rule summary: [../mission.md](../mission.md)

The mission loop is the `recycle` part of `run_skill()` (`engine/nodes/mission/mission_manager.cpp:818-970`), and each object is handled by `collect()` = `pick()` + `deliver()` (`:1476-1535`).

> **2026-12-13: the recycling plan is being redesigned from scratch.** "Overall flow", "1. Target selection", "3. Picking" and "5. Retries and finish" below describe the removed old flow (lock-on · `approach_to` · `collect`) and no longer match the code — they will be rewritten once the new plan is settled. "2. Driving" and "4. Placing" are shared behaviors still in use.

## Overall flow

```mermaid
flowchart TD
  A[start: wanted = can·pet·paper<br/>clear skipped · ghosts · failure counts] --> B[detection on → 2 s → arm cruise]
  B --> C{pick_target: closest wanted-type marker on the map<br/>excluding skipped ones}
  C -->|found| P
  C -->|none| D[drive: to search_i · sweep head]
  D -->|visible_target / marker 0.15~0.40 m in front of body| P
  D -->|arrived| E[i+1 · search paused types again]
  E --> C
  P[collect] --> P1[pick: standing spot → lock on → pick → grasp check]
  P1 -->|fail| Q[release · skip · tries+1<br/>pause at this search point after 6]
  Q --> C
  P1 -->|success| P2[deliver: bin approach → in front of bin → release → inside bin?]
  P2 -->|fail| P3[back off 30 cm and retry once → if still failing, set it on the floor and skip]
  P3 --> C
  P2 -->|success| F{wanted empty and no paused types?}
  F -->|no| C
  F -->|yes| G[robot_home → stow → done]
```

## 1. Target selection

- **Map markers first** — `pick_target()`: among markers with `owner=object_detector` of a wanted type (`wanted_`), excluding skipped ones, the one closest to the robot. Markers seen only once are also eligible (real-robot detections flicker, and waiting for two sightings meant driving past). A skipped marker becomes eligible again after it has been seen 5 more times (`mission_manager.cpp:241-259`).
- **On the way** — during search driving, `visible_target()` picks by the same rules; if there is no marker yet but a wanted type is visible in the current frame within 1.2 m (`search.see_range_m`), it goes straight to the marker within 25 cm of that spot (`:1355-1395`).
- **Right in front of the body** — to avoid pushing low items the lidar (13 cm above the floor) cannot see, if a wanted-type marker is 0.15–0.40 m in front of the body and within ±0.17 m sideways, the robot stops and takes it first (`:1228-1255`). Not done on pass-through drives (first move, return), while carrying, or near the goal.
- **Skipping ghosts** — spots lost without ever being seen by the camera are counted by (type, 20 cm); after 3, markers around that spot are added to the skip list (`:933-937`, `:1458-1474`).

## 2. Driving (`drive`, `:973-1258`)

- Route: `plan_route()` (`engine/nodes/nav/nav_cell_planner.hpp:39-46`) connects start → goal through the map's cell (`cell`) and gate (`gate`) zones with Dijkstra, and places waypoints at both ends of each gate box. The mission sends those waypoints **directly** to `bt_navigator`'s `navigate_through_poses` (the `nav_cell/*` services are for viz). Why: in a narrow maze, Nav2 alone grazed wall corners or detoured through the wrong cells — the cell graph sets the big route and Nav2 handles movement inside each cell.
- Obstacles: boxes and people on the route are not pushed aside with the arm. The Nav2 costmap obstacle layer routes around them (`:1256`). Clearing remains only as a skill.
- Head: when heading to a target, within 1.5 m it aims at the marker (or the camera-sighted spot) with joint1 and joint4; while searching it sweeps joint4 from 0.7 (horizontal) to 1.7 (at its feet) with an 8 s period. Commands go to `arm_joint_command_mission` (mux 50) (`:1048-1112`).
- Stop on sighting: while heading to a target, if the wrist camera picks up the object within 0.6 m or more than 15 cm away from the marker, Nav2 is cancelled and control passes to lock-on (`:1078-1089`).
- Monitoring: if it moves less than 5 cm in 20 s → if a cell edge is ahead it treats it as a wall and backs off 12 cm; if something without a marker blocked it, it backs off so the costmap can route around; if it is something low the lidar cannot see, it backs off 20 cm to look with the camera (once each) → if still stuck, fail. Spinning more than one full turn within 30 cm is a failure. If the Nav2 controller ends with "… 초 동안 움직이지 못했다" ("failed to make progress for … seconds", i.e. stuck), it backs off 12 cm and retries twice (`:973-997`, `:1113-1191`).
- While carrying: the grasp is checked every step; if the hand is empty, it sweeps the arm over the chassis and fails (`:1211-1221`).
- Even if bt_navigator reports `Succeeded`, an `error_code` makes it count as failure (`:1201-1208`).

## 3. Picking (`pick`, `:1549-1961`)

```mermaid
flowchart TD
  S[target marker] --> A{within standoff+0.2 m of body<br/>· no wall between · standing?}
  A -->|yes| L
  A -->|no| B[cell route to standing spot<br/>lying: 0.4 m behind long axis / else current side + retry angle]
  B --> L[lock on: approach_to]
  L -->|far · wall between| B
  L --> W{top higher than type maximum?}
  W -->|yes| W1[treat as lying]
  W --> X{low object against a wall? object→wall within 12 cm}
  X -->|yes| X1[fingertip beyond the object with the arm → pull in 12 cm → lock on again]
  X --> R{lying long axis more than 20° off arm direction?}
  R -->|move| R1[move body to end of long axis and lock on again, up to 3 times]
  R -->|push| R2[push the far end with the arm to line it up]
  R --> V{pick.vla.enabled}
  V -->|yes| V1[VLA 3 times → if no grasp and fallback, lock on again]
  V -->|no| C{planner = claude · first attempt}
  V1 --> C
  C -->|yes| C1[AI plan → if checks pass, grasp with AI joints]
  C -->|no| G
  C1 -->|no grasp| G[scripted pick]
  G --> K[carry pose · grasp check]
  C1 -->|grasped| OK[success]
  V1 -->|grasped| OK
  K -->|grasped| OK
```

### 3-1. Standing spot

- Long lying object (height < 8 cm, elongation ≥ 1.6): 0.4 m (`approach.standoff_m`) behind the nearer of the two long-axis ends — there is no wrist rotation and the fingers always close sideways relative to the body, so the body must face along the long axis to grasp across its width.
- Otherwise: 0.4 m in front, on the current side. Each re-pick uses an `approach.turns_rad` angle + ±`jitter_rad` (fixed-seed random) so it does not repeat the same move.
- If the standing spot is outside a cell, it searches by rotating 0 · ±45° · ±90° · 180° (`:1592-1614`).
- Standing objects close to the body (within 0.6 m) get no route; lock-on closes in slowly (`approach.close_backup`) — for objects at its feet, Nav2 used to plan a long detour (`:1631-1652`).

### 3-2. Lock-on (`skills/approach.cpp:22-214`)

Goal: **find and hold the marker-selected object again in the current image**, and stop with it at `stand_x` straight ahead of the body. `stand_x` is `pick.vla.start_m` when picking with VLA, otherwise `lockon.pick_x_m` (0.22 m).

- The arm stays in the driving pose (cruise) and **only joint1** turns toward the object (`Tracker.joint1_only`) — moving the whole arm during lock-on shook the image. Commands go to `arm_servo/joint_target` (mux 40).
- The object position is kept in odom, and between detections it is carried forward with the track id + TF (`skills/track.cpp`).
- If not seen: turns the body if it is to the side or behind, and drives toward it if over 0.6 m away. Fails if unseen for over 1.5 s and the marker was removed, or unseen for over 6 s ("한 번도 못 봤다" — "never seen once" → counts toward ghosts).
- If seen: if over 0.6 m away or a map wall is in between, fails + `lock_far_` (the caller takes a cell route to that spot, up to 3 times). For lying objects it averages long-axis observations and steers the body along the long-axis line. If off by more than 45°, it goes to the end of the long axis again.
- Stopped: seen within the last 0.5 s, lateral error < 3 cm, forward error < 3 cm (< 12 cm if blocked). At that point it counts the types seen within 20 cm of the pick spot; if one appears in more than 2 frames it becomes `eyed_category_` — which decides the bin.
- Time: 12 s, not counting time spent approaching from afar or standing and watching (max 40 s). If it does not get closer for 3 s, it backs off 10 cm and tries once more.

### 3-3. Scripted pick (`:1844-1960`)

- Standing or not: standing if the top measured from depth (center height × 2) is > 8 cm and it is not elongated (if the AI plan gave standing/lying, that is used).
- Height and wrist: standing objects at 4 cm below the top (down to 12 cm) with the wrist at 88° (from above); lying objects at center − 5 mm (0.8–3 cm) at 60°.
- Sequence: if out of reach, move the body forward/back up to 15 cm (`fit_reach`) → pick-ready pose (joint1 toward the object, gripper open) → 8 cm above → align using the view between the gripper fingers (`pick.align`) → descend (on IK failure back off 4 cm and retry once) → for a lying object, if the fingertip stopped more than 1 cm high (fingers resting on top of the object), raise the wrist and retry offset sideways by 0 · ±1.5 · ±3 cm → close → lift 8 cm keeping the grasp wrist angle → `carry` pose → grasp check.

### 3-4. Grasp check (`:1414-1456`, `:1963-1993`)

If gripper current is available, 0.30 A or more means grasped. Without current, the gripper being less closed than −8 mm means grasped; if it closed all the way (could be a thin object), it counts as empty if a track within 12 cm of the pick spot reappears within 3 s.

## 4. Placing (`deliver`, `:2040-2155`)

1. Finds the `role=bin_approach` marker and `kind=bin` zone for that type. Fails if missing.
2. Switches to the `carry` pose and takes a cell route to the approach marker (checking the grasp every step while carrying).
3. Closes in at 3 cm/s until the lidar's front point reads 0.17 m (`deliver.bin_stop_m`) (`cmd_vel_recycle`). Fails if it cannot find the front face within 0.25 m.
4. Checks the grasp once more right before releasing. Moves the fingertip to **the bin center from the map marker** (converted to the body frame), at height = bin height + 6 cm → opens the gripper and lifts to cruise.
5. Success if the release fingertip position (map) was within the bin zone box + 1 cm. Otherwise fail ("통 밖에 놓았다" — "placed outside the bin"). Backs off 30 cm.

If it enters at an angle and catches on the divider, it backs off 30 cm and tries once more; if it still cannot place it, it sets the object on the floor (0.24 m in front of the body, 5 cm high) and skips — releasing in mid-air made it roll away (`:1514-1532`).

## 5. Retries and finish

- Each skip records that marker's current `seen` (`skipped_`) and increments the per-type failure count `tries_`. "마커가 지워졌다" ("marker was removed", i.e. it was not there) is not counted. After 6 (`search.max_tries`) the type goes into `paused_` — it is searched for again on arrival at the next search point (`:914-962`).
- Deferrals for "another object in front of the body on the way" do not count as failures, and that object is taken first up to 2 times (`:916-921`).
- If a search point cannot be reached, it moves on to the next one. If items remain after the whole route, it runs the route once more from the start (2 laps total) (`:948-967`).
- Once all three types are delivered and no type is paused, it turns detection off, goes to `robot_home`, runs `stow` → `done` (`:900-912`).

## Skill list

`engine/nodes/mission/skills/skills.cpp:16-36`. A goal is a sentence or `{"skill": name, …}`. Rejected if a running skill uses the same resources (excluding the camera).

| Skill | Name | Resources | Continuous? | What it does · arguments | Code |
|---|---|---|---|---|---|
| `recycle` | 분리수거 (Recycle) | arm · wheels · gripper · camera | | Per cell: shape scan → approach the nearest shape marker → approach (depth) (type via YOLO) → pick (depth), skipping boxes and types already delivered → place. One per type, up to 2 approaches and 3 picks; when a cell has nothing left, next cell | `skills/recycle.cpp` |
| `home` | 처음 위치로 (Go home) | arm · wheels · gripper | | Stops whatever is running, `robot_home` → stow | `:772-786` |
| `place` | 넣기 (Place) | arm · wheels · gripper · camera | | `{category?}` puts the held object in that bin (`deliver`) | `skills/grip.cpp` |
| `track` | 트래킹 (Track) | arm · gripper · camera | yes | Image servoing with all four arm joints to put the object on the + between the fingers | `skills/track.cpp` |
| `drive_track` | 주행 트래킹 (Drive track) | camera | yes | Keeps the driving pose and turns only joint1 to put the object on the + (runs alongside driving) | `skills/drive_track.cpp` |
| `goto` | 이동 (Go to) | arm · wheels · gripper | | `{x, y, yaw?}` or `{marker}` — the same `drive()` as the mission | `skills/goto.cpp` |
| `look_around` | 둘러보기 (Look around) | arm · wheels · gripper · camera | | Sweeps joint1 end to end at three arm heights; if a side is still unseen, turns the body half a turn. Result = new markers | `skills/look_around.cpp` |
| `clear` | 치우기 (Clear) | arm · wheels · gripper · camera | | Closes in on whatever blocks within 0.6 m in front of the body, measures it with depth and sweeps it aside with the arm | `skills/clear.cpp` |
| `pose` | 자세 (Pose) | arm · gripper | | `{name}` — a `manipulator.json` pose (stow · cruise · carry · home · pick_lying_ready · pick_standing_ready) | `skills/pose.cpp` |
| `action` | 행동 (Action) | arm · gripper | | `{name}` — a `manipulator.json` actions pose sequence (push/pull/knock_…) | `skills/action.cpp` |
| `shape_detect` | 오브젝트 형태 감지 (Object shape detection — depth, 3D marking of what is visible) | none | yes | Uses depth alone to turn the 3D boxes of blobs above the floor into `shape_*` markers (no detection server, `object_detector/set_shape_watch`) | `mission_manager.cpp` · `object_detector.cpp shape_loop` |
| `shape_scan` | 오브젝트 형태 스캔 (Object shape scan — sweep with the arm to confirm shape) | arm · camera | no | For each shape marker (`shape_*`), aims the arm and sweeps three heights × five left-right angles, accumulating depth; ends in the driving pose (turns shape detection on by itself) | `skills/shape_scan.cpp` |
| `grip_check` | 잡기 확인 (Grip check) | none | yes | Every 1 s: grasped / empty / unknown + gripper mm + held type | `skills/grip.cpp` |
| `remember` | 기억 (Remember) | none | | `{name, x?, y?, yaw?, category?, forget?}` adds or removes a memory marker | `mission_manager.cpp:583-633` |

viz buttons such as `줍기 (VLA)` (Pick (VLA)) and `줍기 (Claude)` (Pick (Claude)) are `pick` with the `"vla": true` or `"planner": "claude"` argument attached (`mission_manager.cpp:741-751`).

## Key parameters

`artifacts/configs/policy/mission/default.yaml` (descriptions and ranges in `schema.yaml`, code defaults in `engine/nodes/mission/mission_policy.hpp`).

| Value | Default | Meaning |
|---|---|---|
| `search.see_range_m` | 1.2 | A wanted type within this range in the current frame becomes the target right away |
| `search.max_tries` | 6 | After this many failed picks of one type, pause it at this search point |
| `search.known_first_m` | 100 | Mapped markers within this range come before searching |
| `search.ghost_min_count` | 3 | Times lost without being seen → ghost |
| `head.search_sweep_period_s` | 8 | Head sweep period while searching |
| `drive.stall_s` / `stall_move_m` | 20 / 0.05 | Stall monitoring |
| `drive.spin_limit_deg` / `spin_radius_m` | 360 / 0.30 | Spin-in-place monitoring |
| `approach.standoff_m` | 0.40 | Standing spot distance |
| `approach.turns_rad` | [0, 0.35, -0.35, 0] | Approach directions for re-picks |
| `lockon.pick_x_m` | 0.22 | Standing distance for a scripted pick (15 cm from the front edge of the body) |
| `lockon.deadline_s` / `deadline_max_s` | 12 / 40 | Lock-on time |
| `pick.grip_open` / `grip_closed` | 0.0175 / -0.010 | Gripper (m). 19 mm hits the end stop and overloads |
| `pick.hold_current_a` | 0.30 | Grasp current |
| `pick.realign_mode` | move | Misaligned lying object: move the body (push = push with the arm) |
| `pick.vla.enabled` / `attempts` / `fallback` | false / 3 / true | VLA picking |
| `pick.vla.execute_steps` / `hz` / `timeout_s` | 2 / 10 / 40 | VLA re-query interval · rate · limit |
| `pick.vla.start_m` | 0.15 | Object distance at VLA handover (`vla.yaml` 0.55) |
| `pick.vla.url` | `http://pa200.local:8766/act` | VLA server (model.json `vla.url` takes precedence if set) |
| `pick.planner.mode` / `url` / `timeout_s` | script / `http://10.42.0.31:8769/opencode-go/vla` / 300 | AI plan |
| `pick.planner.max_turn_deg` / `max_forward_m` | 15 / 0.06 | AI body adjustment limits |
| `deliver.bin_stop_m` / `inside_margin_m` / `backoff_m` | 0.17 / 0.01 / 0.30 | Placing |

Other config files: arm poses `artifacts/configs/poses/manipulator.json`, model and server choices `artifacts/configs/ml/model.json`, aiming and VLA joint offsets `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json`, detection filtering and gripper masks `artifacts/configs/detector/`.

[Previous: boundaries with the AI servers](03-ai-responsibilities.md) · [Next: communication and cancel](05-communication-and-cancel.md)
