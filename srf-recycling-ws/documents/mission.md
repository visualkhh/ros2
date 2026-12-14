# Mission spec — sorting recyclables (as of the current code)

> This document records **only what has been confirmed in the source code**. When the code changes, update this document with it.
> Structure and node descriptions: [software-architecture/README.md](software-architecture/README.md)

## 1. Goal (one sentence)

The robot drives around a closed maze arena, finds and picks **one can, one PET bottle and one paper item** (one of each type), puts each in the bin for its type, and returns to its starting spot.

- "One of each type": once a type has been delivered, the robot stops looking for it. The mission ends when all three types are in (`engine/nodes/mission/mission_manager.cpp:829`, `:897-911`).
- Robot: TurtleBot3 Waffle Pi + OpenMANIPULATOR-X (4-axis arm + gripper) + wrist RealSense D435 (color and depth). The **wrist RealSense is the only camera** used for mission decisions (`mission_manager.cpp:330` — only `camera == "realsense"` is accepted).

## 2. Arena and map markers

The arena is defined by one map (`artifacts/maps/recycling_facility/markers.yaml`; the currently selected map is `artifacts/maps/map.json`) and the markers on it. The robot **does not look for bins with the camera** — it knows where the bins are from map markers.

| Marker | Meaning | Where the mission uses it |
|---|---|---|
| zone `kind: cell` (9) | maze cells | route planning between cells (`engine/nodes/nav/nav_cell_planner.cpp`) |
| zone `kind: gate` (10) | passages connecting cells | route planning waypoints |
| `search_1` … `search_13` (`kind: search`) | search route (in number order) | `search_route()` (`mission_manager.cpp:60-73`) |
| zone `kind: bin` + `category` (can · pet · paper) | bin box (position, size, height) | where to place · "placed inside the bin?" check (`mission_manager.cpp:2052-2057`, `:2140-2151`) |
| `bin_30/31/32_approach` (`role: bin_approach`, `category`) | standing spot in front of a bin | goal when going to place (`mission_manager.cpp:2048-2051`) |
| `robot_home` (`role: start`) | start and return spot | where it returns at the end (`mission_manager.cpp:905`, `:774-778`) |

Detected items and boxes are put straight onto the map by `object_detector` as **volatile markers** (`item_<type>_<number>`, `box_<number>`, `owner=object_detector`, `kind=dynamic`) (`engine/nodes/detect/object_detector.hpp:30-32`). The mission picks its targets from these markers.

## 3. Commands

A command is a single goal string for action `recycle`: a sentence or a JSON skill (`mission_manager.cpp:34-57`).

| Command | What it does |
|---|---|
| `분리수거해` ("sort the recycling", or `recycle`) | the full mission in this document |
| `중지하고 처음위치로` ("stop and go home"; also matches `처음`+`위치/자리`, `원위치`, `복귀`, `home`) | stops what it is doing, goes to `robot_home` and folds the arm |
| `{"skill": name, …}` | a single skill (pick · place · move · pose …) — [doc 04](software-architecture/04-sorting-mission.md#skill-list) |
| service `recycle/stop` | stops all skills (the robot stays where it is) |

Arguments that can be appended to a command sentence (`mission_manager.cpp:697-751`):

- `policy=name` — policy file `artifacts/configs/policy/mission/<name>.yaml` (if absent, the `SRF_MISSION_POLICY` environment variable; default `default`)
- `vla=on|off` — whether to hand grasping to the VLA server
- `planner=claude|script` — whether to ask the AI server where to grasp before grasping
- `fallback=on|off` — whether to fall back to a scripted pick when VLA fails to grasp

## 4. Mission flow

```mermaid
flowchart TD
  S[분리수거해] --> W[detection on · wait 2 s · arm to driving pose cruise]
  W --> K{is there a wanted-type marker on the map?}
  K -->|yes| C[to target: cell route to the front of that marker]
  K -->|no| R[search: head to the next search_N while sweeping the head up and down]
  R -->|wanted type seen on the way| C
  R -->|arrived| N{all search points visited?}
  N -->|no| K
  N -->|yes, types remain, first lap| R
  N -->|yes, two laps| D1[done: report count delivered]
  C --> L[lock on: hold it with the wrist camera, drive up and stop in front of it]
  L --> P[pick: VLA / AI plan / script]
  P -->|no grasp| F[skip · failure count +1] --> K
  P -->|grasped| B[cell route to bin approach → lidar to 17 cm in front of the bin → release above the bin]
  B -->|outside bin · not placed| F
  B -->|inside bin| X{all three types delivered?}
  X -->|no| K
  X -->|yes| H[to robot_home → fold arm → done]
```

Phase names are published as `phase` on `recycle/status` (`mission_manager.cpp:2835-2845`): `탐색` (search) → `대상 이동` (to target) → `lockon 접근` (lock-on approach) → `pick` → `picked` → `bin 이동` (to bin) → `bin 접근` (bin approach) → `place` → `귀환` (return). The buzzer also sounds on each phase change (`buzzer/play`).

### Why it works this way

- **Known markers come before searching** (`search.known_first_m` default 100 m = the whole map): going straight to an object already seen is the shortest path. The search route only runs when nothing has been seen yet (`mission_manager.cpp:848-870`).
- **It keeps looking on the way**: it does not stop at search points to look around. While driving, the head (joint4) sweeps from horizontal down to its feet once every 8 s, and cells where objects were seen get a slower look (spatial attention map, `mission_manager.cpp:1092-1106`, `:2776-2813`).
- **Map markers from afar, eyes up close**: a marker is the averaged position of accumulated detections, which is good for routing from a distance; right before grasping, measuring again from the current image is more accurate (lock-on).
- **Bins come from the map**: bin positions do not change, so there is no need to find them again with the camera.

## 5. Success, failure and skipping

| Judgement | Criterion (code) |
|---|---|
| Grasped | gripper current ≥ `pick.hold_current_a` (0.30 A). Without a current reading, a gripper that did not fully close means grasped; if it fully closed, it looks at the pick spot again and counts as empty if the object is still there (`mission_manager.cpp:1414-1456`, `:1963-1993`) |
| Placed (one success) | at release, the fingertip (map) is within the bin zone box + 1 cm (`deliver.inside_margin_m`) (`mission_manager.cpp:2140-2151`) |
| Dropped while carrying | grasp check at every step while driving → if the hand is empty, it sweeps the arm over the chassis and returns a failure (`mission_manager.cpp:1211-1221`) |
| Mission `done` | all three types delivered and returned home, or two laps of the search route finished (reports the count delivered) |
| Mission `failed` | no search route markers, failed to reach every search point in a row, missing arm pose, etc. |
| Mission `stopped` | `recycle/stop` · new command · action cancel |

**There is no separate "hold" decision.** The mission does not stop in a "hold" state when unsure; it skips that one target and looks for another:

- If spots lost without ever being seen by the camera add up to 3 for the same type (`search.ghost_min_count`), markers around them are treated as ghosts and skipped (`mission_manager.cpp:933-937`, `:1458-1474`).
- A skipped marker becomes eligible again after it is detected 5 more times (`mission_manager.cpp:252`).
- If the marker's type differs from the type seen up close (in more than 2 frames within 20 cm of the pick spot), the object goes into the bin for the type seen (`skills/approach.cpp:154-161`, `mission_manager.cpp:1500-1505`).

## 6. Retries

| What | How | Source |
|---|---|---|
| Failed to pick the same type | change the approach direction (`approach.turns_rad` 0 · +20° · -20° · 0, ±`jitter_rad`); for lying objects, stagger the grasp height by 8 mm. After 6 failures (`search.max_tries`) that type rests at this search point and is tried again at the next one | `mission_manager.cpp:1563-1591`, `:939-942`, `:959-962` |
| VLA pick | 3 times (`pick.vla.attempts`); if it still cannot grasp and `pick.vla.fallback` is set, scripted pick | `mission_manager.cpp:1786-1806` |
| Failed to place in the bin | back off 30 cm and try once more. If that also fails, set it on the floor and skip | `mission_manager.cpp:1514-1532` |
| Stuck on the route | when Nav2 ends with "failed to make progress", back off 12 cm and re-route (2 times, `drive.stuck_retries`). If it moves less than 5 cm in 20 s or spins more than one full turn within 30 cm, give up that goal | `mission_manager.cpp:973-997`, `:1121-1191` |
| Cannot reach a search point | go to the next search point. Fail if all of them fail in a row | `mission_manager.cpp:948-955` |
| Lock-on target too far | cell route to the front of that object again (up to 3 times) | `mission_manager.cpp:1656-1662` |

## 7. Policy (numbers live outside the code)

Decision thresholds, timings, speeds, distances and feature toggles are in a YAML policy. **It is reloaded on every recycling command**, so editing the file is enough — no rebuild (`engine/nodes/mission/mission_policy.hpp:3-9`).

- `artifacts/configs/policy/mission/schema.yaml` — fields, types, defaults, ranges
- `default.yaml` — all values · `vla.yaml` (extends default, VLA picking on) · `vla-local.yaml` (extends vla, server 127.0.0.1)
- For the pick method, `planner.mode` (script · vla · claude) in `artifacts/configs/ml/model.json`, chosen in the viz VLA panel, overrides the policy, and command arguments override that (`mission_manager.cpp:734-751`)

Key values are in [doc 04](software-architecture/04-sorting-mission.md#key-parameters).

## 8. Simulator and tests

- The simulator uses the same engine and the same mission node. In the simulator, the detector can be made slow, lossy and confused like the real one (`object_detector.cpp:429-444`, `min_latency` · `item_drop_rate` · `item_flip_rate`).
- Unit tests: `./run-tests.sh` — list in [doc 06](software-architecture/06-safety-and-testing.md#tests).
