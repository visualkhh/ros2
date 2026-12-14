# 06. Safety, failure and testing

[Architecture contents](README.md)

## Goal

So that wrong AI answers, map markers or detections never get the robot hurt or sent somewhere wrong, the code checks things itself **before and during motion**. The model is not a safety device.

## Safety checks in the code

### Arm

- Every MoveIt goal joint is clipped to limits — joint1~3 ±180°, joint4 (wrist) −1.79 ~ 2.04 rad (beyond that the gripper hits the forearm) (`mission_policy.hpp:22-26`, `mission_manager.cpp:2641`).
- The gripper range is −10 ~ 17.5 mm. At 19 mm it hit the end stop and held at 0.3–0.4 A until it overloaded (`mission_policy.hpp:154`, `vla_pilot.cpp:25`).
- AI plan joints are all checked **before moving**: body adjustment within 15° and 6 cm, joint ranges, gripper range, and forward kinematics confirming the fingertip never goes below the floor. If any check fails, they are not used (`mission_manager.cpp:2507-2525`).
- It waits out the mux handover time between arm motions — so the start of a trajectory is not swallowed and the arm does not jerk (`:2647-2652`).
- When the engine starts or the OpenCR restarts, the arm is folded (`:422-455`).

### Wheels

- VLA action velocities are clipped to 0.15 m/s and 1.0 rad/s (within twice the training data) (`vla_pilot.cpp:26`, `:286-287`). The engine's velocity_smoother clips every command again to 0.26 m/s and 1.0 rad/s (`engine/engine.cpp:418-429`).
- `collision_monitor` blocks Nav2 and teleop commands but does not watch `cmd_vel_recycle` (deliberate approach steps). Instead the mission stops on its own using the lidar: 0.17 m in front of a bin; during lock-on, if the turning space is within 0.28 m it backs off or moves forward instead of turning (`skills/approach.cpp:207-211`); when backing off it watches the rear lidar (`back_out`).
- Drive monitoring: stalled for 20 s, or spinning more than one full turn within 30 cm → give up that goal (`mission_manager.cpp:1113-1191`).

### Objects

- The grasp is re-checked at every step while carrying and right before releasing (`:1211-1221`, `:2110-2116`).
- If the release fingertip is outside the bin box, it does not count as success (`:2140-2151`).
- Objects that could not be placed are set down near the floor, not dropped from mid-air (`:1522-1532`).

### Time limits

| What | Limit |
|---|---|
| lock-on | 12 s (max 40 s, not counting approaching from afar or standing and watching) |
| one VLA pick | 40 s (`pick.vla.timeout_s`); ends after 3 consecutive server failures |
| AI plan response | 300 s (`pick.planner.timeout_s`) |
| detection request | 5 s (`ObjectDetector::Options.detect_timeout`) |
| re-checking the floor after a pick | 3 s (`pick.floor_check_s`) |

### Limits (what the code does not do)

- It does not replace a hardware emergency stop or motor driver protection.
- `cmd_vel_recycle` steps are outside collision monitoring — for low objects the lidar (13 cm above the floor) cannot see, the mission's lidar check does not help either.
- It does not know whether a bin is full (it only knows bins from map markers).

## Reading failure results

| `state` | Meaning |
|---|---|
| `done` | the skill's end condition was met (recycling: all three types delivered, or two laps of the search route finished) |
| `failed` | reason in `error` (e.g. "탐색 경로가 없다" ("no search route"), "… 회수통 approach 마커가 없다" ("… no bin approach marker"), "팔: MoveIt 실패" ("arm: MoveIt failed")) |
| `stopped` | stop · new command · action cancel |
| `rejected` | another skill is using the same resources (reason under `rejected` in `skills/status`) |

Failing to pick or place one object during recycling is not a mission failure — that object is skipped and the mission continues ([04](04-sorting-mission.md#5-retries-and-finish)).

## Tests

```bash
cd srf-recycling-ws
./run-tests.sh     # builds with build.sh tests, then runs srf_core_tests · srf_simulator_tests · srf_bag_tests · srf_recycling_ws_tests in order
```

Files in `srf_recycling_ws_tests` (`CMakeLists.txt:330-341`):

| File | Tests | What they check |
|---|---|---|
| `tests/test_mission_manager.cpp` | `mission_parse_command` · `mission_search_route_and_seen` · `mission_front_point_and_object_at` · `mission_front_extent` · `mission_aim_joints_gripper_faces_object` · `mission_parse_seen` · `mission_visual_servo_step` · `mission_align_push_arc` · `mission_drive_track_joint1` | command parsing, search route and target selection, lidar front point, arm aiming and image servo geometry, push arc for lying objects, drive tracking joint1 |
| `tests/test_mission_policy.cpp` | `mission_policy_schema_matches_code` · `mission_policy_default_file_clean` · `mission_policy_extends_and_errors` | schema defaults = code defaults, no warnings in default.yaml, extends · overrides · cycles · invalid values |
| `tests/test_skills.cpp` | `skills_resource_reject_and_states` · `skills_continuous_stop` · `skills_arm_poses_file` · `skills_goto_goal_and_conflicts` · `skills_look_around_new_markers` | rejection on resource overlap, stopping continuous skills, `manipulator.json` poses, go-to goals, new markers from look-around |
| `tests/test_object_marks.cpp` | `object_marks_average_and_forget` · `_flicker_keeps_track` · `_single_false_detection` · `_removed_object_forgotten` · `_memory_marks` · `_on_floor` · `gripper_mask_covers_fingers_not_gap` · `detect_ignore_per_class` · `detect_ignore_max_box_area` | track averaging, confirmation and removal, flicker, false detections, memory markers, floor judgement, gripper mask, per-class filtering |
| `tests/test_nav_cell_planner.cpp` | `nav_cell_route_goes_and_comes_back_through_gates` | round trip on cell/gate routes |
| `tests/test_vla_pilot.cpp` | `vla_reply_parse` · `vla_request_parts` · `server_base_url` · `vla_front_window` | VLA response parsing, multipart request, server address, front lidar window |
| `tests/test_opencr.cpp` · `tests/test_align_depth.cpp` | (engine base layer) | OpenCR commands and gyro, depth alignment |

These are function-level tests. The full mission flow (driving, lock-on, picking, placing) is tested in the simulator with the window on and watched together, with numbers checked against simulator ground truth and logs — passing in the simulator does not count as success on the real robot.

[Previous: communication and cancel](05-communication-and-cancel.md) · [Architecture contents](README.md)
