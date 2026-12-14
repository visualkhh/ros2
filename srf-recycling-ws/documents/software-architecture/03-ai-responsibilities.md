# 03. Boundaries with the AI servers

[Architecture contents](README.md)

## Goal

Neural networks only do "image → answer"; the engine code decides whether to trust that answer and how to use it. So swapping a model leaves the mission rules and safety checks unchanged, and a dead server does not make the robot move erratically.

| Server | Called by | When | Returns | What the engine does |
|---|---|---|---|---|
| Detection `tools/detect_server.py` (:8768) | `object_detector` | every frame while detection is on | bbox · type · image angle · contour · AprilTag | filtering, 3D from depth, tracks and map markers |
| VLA `tools/vla_server.py` (:8766) | `vla_pilot` | during picking when `pick.vla.enabled` | 50-step action `[v, w, j1~4, grip, done]` | clip to limits and run at 10 Hz, re-query every 2 steps |
| AI plan `tools/cloude/cloude_ai_server.py` (:8769) | `mission_manager` directly (HTTP) | during picking when `pick.planner.mode = claude`, once on the first attempt per object | object box · standing/lying · small body adjustments · joint sequence | run after range and floor checks, otherwise scripted pick |

## Detection server → object markers

### What is sent and returned

- Once detection is on (`object_detector/set_watch` · `watch`), `object_detector` sends wrist RealSense color frames **up to 12 at a time** — the WiFi round trip is long, and one at a time only managed 3–5 frames per second (`object_detector.hpp:98-100`).
- Request: `POST <server>/detect/<model>` multipart — `info` (encoding · width · height · `meta`: capture time and the TF set at that moment `base_link←camera`, `map←base_link`, `base_link←end_effector_link`) + raw image bytes (`object_detector.cpp:381-407`). The server has no default model — the model name comes from `model.json detector.model` (currently `yolo_obb_sim_v3`) or is chosen in viz (`object_detector/model`).
- Response: `objects: [{category, label, bbox(0~1000), angle?, angle_confidence?, polygon?, score…}]`, `tags`. Types are `can | pet | paper | bin | tag | obstacle` (`perception.hpp:15`). YOLO-OBB models give the long axis of the rotated box as `angle` (`tools/detector.py:135-159`). All fields from the server are carried in `seen`.

### What the engine filters out (`object_detector.cpp:445-458`, `:679-700`)

1. **Gripper mask** — the robot's own gripper as seen by the wrist camera. If the measured polygon closest to the current gripper opening (`artifacts/configs/detector/<real|sim>_realsense_gripper_ignore_mask.json`) covers more than 60 % of the box (or contour, if there is one), the detection is dropped (`gripper_mask.hpp`, `detect_ignore.hpp:19`).
2. **Per-class filtering** — `artifacts/configs/detector/<real|sim>_realsense_ignore.json`: boxes that are too small or too large, disabled classes (`detect_ignore.hpp`).
3. **Own arm** — the arm links are projected onto the image via TF; if that line enters a box at more than 2 points, that box detection is dropped (items are kept, since the arm is reaching for them).
4. Before promoting to a marker, these are excluded: anything on top of the robot body · items within 10 cm of the fingertips · items within 20 cm of a box (a box corner misread as an item) · anything inside a map wall or more than 25 cm outside a cell · **items inside a bin zone** (already delivered). If the size measured from depth exceeds 16 cm, it is treated as a box rather than an item.

`bin` and `tag` detections are not turned into markers. Bins are known only from map markers.

### Measuring position from depth (`perception.hpp:55-122`)

`locate_shape(frame, bbox, radius)` — takes the **blob rising above the floor** from the depth inside the bbox and returns its center (base_link), the long-axis direction on the floor (`axis_yaw`), elongation (`elongation`) and footprint size. Color and depth frames are paired by closest timestamp, and the depth sensor (left IR) pose is used separately. For items, a 3.3 cm radius is added from the visible surface to reach the center (`object_detector.cpp:29`).

- Standing or lying: if the blob's top is above 8 cm it is `standing`, otherwise `lying` (`object_detector.cpp:557-559`).
- Long axis of a lying object: if the blob is elongated (1.6 or more), that axis; otherwise the detection angle (`angle_confidence ≥ 0.5`) projected onto the floor at the object's height (`:560-570`).

### Tracks = map markers (`object_marks.hpp`)

- Same object: if seen again within 15 cm (items) or 25 cm (boxes), the positions are averaged. Items are treated as the same object even when their types differ, and the most frequently seen type wins (can/PET confusion).
- States: `tentative` (candidate) → `confirmed` once detected twice within the first 10 frames → `coasting` when missing from the current frame.
- Removal: if the spot where it should be visible (in frame, in range, not hidden by the gripper) shows only floor in depth for 3 frames and over 0.7 s, or, when depth is unusable, if it is not seen once for 1.5 s. A candidate not confirmed within 10 frames is removed as a false detection.
- Marker names `item_<type>_<number>` · `box_<number>`, attributes `category` · `seen` · `track` · `state` · `confidence` · `pose` · `length`. Named memory markers `memory_<name>` are never removed automatically (`object_detector/remember` · `forget`).

## VLA server ↔ vla_pilot

**When it is used**: when `pick.vla.enabled` is on, and **only for the grasp itself**. Scripts handle approaching, lock-on and aligning lying objects; control is handed over once the object center sits `pick.vla.start_m` in front of the body (default 0.15 m, 0.55 m in `vla.yaml`) (`mission_manager.cpp:1655`, `:1784-1806`). Handing over from the start made it grasp at empty floor or thin air.

Mission → `vla_pilot` (action `vla_pick`, `mission_manager.cpp:2562-2637`):

```json
{"task": "pick up the can", "url": "<model.json vla.url or pick.vla.url>",
 "target": [x, y, z], "execute_steps": 2, "hz": 10, "timeout_s": 40}
```

- `task` words: can → `can`, pet → `plastic bottle`, paper → `paper box`.
- `target` is not the map marker but **the object center (base_link) that lock-on just measured**.
- The arm is first put in the driving pose (cruise) with the gripper open.

`vla_pilot` → VLA server (`vla_pilot.cpp:259-282`, `:339-443`):

- Request `POST <server>/act/<model.json vla.model>` multipart: `info {task, state, realsense{encoding,width,height}, depth{…}}` + RealSense color image + depth image.
- `state` has 9 values: 4 joints (minus joint offset) · gripper position · gripper current · target xyz.
- Response `{"actions": [[v, w, j1, j2, j3, j4, grip, done], …]}` (50 steps = 5 s at 10 Hz).
- Execution: one step at 10 Hz. `v` is clipped to ≤ 0.15 m/s and `w` to ≤ 1.0 rad/s and sent on `cmd_vel_recycle`; joints get the offset added and are clipped to limits, the gripper is clipped to −10 ~ 17.5 mm, and both go to `arm_joint_command_mission` (`vla_pilot.cpp:25-26`, `:284-295`).
- **Re-query interval**: after using `execute_steps` (currently 2) steps of a chunk, it queries again with the current observation. While waiting it keeps executing the remaining steps, and when the new chunk arrives it switches over, skipping as many steps as have elapsed since the observation time. With 5 steps it looked again too late: it went down without closing, came back up and closed on air (`mission_policy.hpp:182`).
- End: action `done > 0.5` → ok, over 40 s → timeout, 3 consecutive server failures → server, no image for 3 s → camera, cancelled → cancel.

Mission-side judgement: while VLA runs, the gripper grasp is checked every 0.5 s, and **after 2 consecutive grasps VLA is cut off** and the hand is raised 8 cm. Even if VLA reports `done`, it only counts as success once the grasp is confirmed. If it fails to grasp 3 times (`pick.vla.attempts`) and `fallback` is set, it falls back to a scripted pick.

Joint offset: `vla_joint_offset_rad` in `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json` — the zero-point difference between the training (sim) arm and the real arm. Reloaded on every pick. The real-robot value is currently 0.

## AI plan server (Claude · OpenCode)

**When it is used**: when `pick.planner.mode = claude` (command `planner=claude` or the viz VLA panel), right before a scripted pick, **only on the first attempt per object** (to save API calls) (`mission_manager.cpp:1807-1842`).

1. Moves to the pick-ready pose for standing or lying (`pick_standing_ready` · `pick_lying_ready`, joint1 toward the object, gripper open) and takes a picture.
2. `POST <model.json planner.url or pick.planner.url>` (e.g. `/opencode-go/vla`), waiting up to 300 s. Body: JPEG base64, type, size, and `state` — joints, camera name · field of view · intrinsics · `base_link←camera` TF, fingertip and floor height, the target measured by lock-on (base_link and image position), joint limits, gripper open/closed values, named poses (`mission_manager.cpp:2386-2456`).
3. Response `plan`: `bbox` · `pose` (standing|lying) · `xyz` · `twist {turn_deg, forward_m}` · `joints [[j1,j2,j3,j4,grip], …]`.
4. Engine processing (`mission_manager.cpp:2463-2560`):
   - Converts `bbox` to a 3D depth position with the same `locate_shape` and corrects the object position. If that fails, uses the AI's `xyz` (only if within reach), and failing that, the lock-on position.
   - **Checks everything** before using the joint sequence: body adjustment within 15° and 6 cm, each joint within range, gripper values within range, and forward kinematics confirming the fingertip never goes below the floor. If any check fails, the AI joints are discarded and a scripted pick is used.
   - If all checks pass, it turns and drives forward, steps through the joint sequence with MoveIt, and confirms the grasp.

## LLM · VLM

`run-llm-server.sh` · `run-vlm-server.sh` and `tools/llm_server.py` · `tools/vlm_server.py` exist, but **no code in the current mission, detection, navigation or VLA nodes calls an LLM or VLM server**. Command sentences are interpreted by rules (keyword matching, `parse_command`), and target selection and deferral are done by detection tracks and mission rules, not a VLM. (The AI plan server also has `/llm` · `/vlm` routes, but the engine only calls `/vla`.)

[Previous: command lifecycle](02-command-lifecycle.md) · [Next: recycling mission](04-sorting-mission.md)
