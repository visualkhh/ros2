# VLA teacher — `ml/vla/teacher.json`

**Goal**: produce thousands of "good pick demos" for the VLA to imitate, with no human in the loop.
Inside the simulator the true object position is known, so a **scripted teacher** picks using that ground truth and its actions are recorded as the targets.
The trained VLA never sees ground truth, only the image and arm state — the teacher is "a teacher solving with the answer sheet", the VLA "a student learning only by watching the teacher solve".

Teacher code: `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`). Only the parameters are pulled out into `ml/vla/teacher.json`, so they can be changed without rebuilding.

## 1. One episode (`--pick-only`, the demos in use)

```text
Random scene (normal 60 % / multi, target class can·pet·paper, 2~5 items, 1~3 boxes by seed — the obstacle·person·forklift values the code sets have no effect)
   │  Target within arm reach: 0.10~0.50 m from the shoulder · ±90° lateral · lying items with uniform long-axis angle · 30 % placed 0~5 cm next to a wall·box·bin
   │  The target is made the nearest item of its class (the instruction names only the class, so it must be choosable from the image alone)
   ▼
pregrasp (above) → descend → close → lift (ends at the lifted pose) — same method and values as the real mission's MoveIt pick
   │  Every 10 Hz, record observations (wrist color · aligned depth · joint position/velocity/current · odom · lidar) and the teacher action
   ▼
One line in episodes.jsonl (success · reason · fail_phase · pick distribution) + episodes/<index>/{rgb, depth_aligned, steps.jsonl}
```

- Only target positions where the mission pick can plan both the above pose and the grasp pose are used.
- **The base stays still** (wheel actions always 0). Approaching is the mission code's job, so it is not in the demos.
- **Pick = the mission MoveIt pick** (the scripted pick in skill_pick_depth, `engine/nodes/mission/skills/pick.cpp`): values are read as-is from the mission policy file
  (`pick` in `artifacts/configs/policy/mission/<SRF_MISSION_POLICY, default default>.yaml`) — they are not repeated in teacher.json.
  - Grasp point: above the object center, height from `grip_height` (`engine/nodes/mission/grasp.hpp`, the same function as the mission) — standing items `standing_grip_below_m` below the top, lying items at 30 % of their height (`lie_z_*`).
  - Wrist: up to 4 reachable angles, ordered by closeness to `wrist_standing_deg` (standing) or `wrist_lying_deg` (lying) (`wrist_order`, same as mission arm_to) → IK · collision (finger ↔ floor excluded) → engine MoveIt trajectory (`plan_trajectory`, joint space — mission arm_to uses cartesian=false).
  - To the above pose (`pre_grasp_m`) with `grip_open` · `arm_fast` → descend with `arm_sweep` → joints held, `grip_closed` · 0.5 s → up with `arm_sweep` × 0.5. Each motion ends after trajectory time + 0.5 s (like the engine's joint_trajectory_controller, it does not check arrival).
  - Success if it is holding at the end — `missed` if it never grasped, `lost_on_lift` if it grasped then dropped while lifting.
- **Shake test** (not recorded): successful episodes shake joint1 by ±`shake_amp` at the lifted pose; a drop fails as `lost_on_shake`.
- No progress for 4 s is `stuck`; no IK (or no collision-free solution) is `ik` with the phase name. **Only successful episodes** are used for training (`to_lerobot.py`).
- **DART** (`--dart`, default 0.5 = half the episodes): noise is occasionally injected into executed actions while labels stay clean → learns "how to recover when things drift".
- The wrist camera mounting pose is jittered slightly per episode (`cam_jitter_*`, rendering only) → less sensitive to real mounting error.

Without `--pick-only` it produces old-style episodes (start 0.45~0.85 m away, approach on wheels and pick: reach → approach → …). Only then are `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` · `joint_step_*` · `pregrasp_*` · `descend_*` · `lift_*` · `grasp_*` · `pet_lying_shift` · `reach_*` used (pick-only values come from the mission policy file).

## 2. Parameters

Keys missing from `teacher.json` use the `TeacherConfig` defaults in `vla_demos.cpp`.

| Key | Current value | Unit | Meaning |
|---|---|---|---|
| `ready_pose` | [0, −1, 0.3, 0.7] | rad ×4 | Folded (driving) pose — episode start |
| `shoulder_offset` | 0.08 | m | x distance base_link → arm shoulder (joint1) |
| `joint_step_min` / `_max` | 0.05 / 0.25 | rad / 0.25 s | Cap on joint change per step — sampled in this range per episode (to learn both fast and slow arms) |
| `ready_tol` | 0.05 | rad | Pose-reached threshold |
| `pregrasp_dz` / `pregrasp_pitch` | 0.07 / 35 | m / deg | Height above the grasp point · wrist down angle (lying items) |
| `descend_dz` / `descend_dz_lying` / `descend_pitch` | 0 / 0 / 45 | m / m / deg | Descent height (standing / lying) · wrist angle |
| `lift_dz` / `lift_pitch` | 0.12 / 20 | m / deg | Lift height · wrist angle |
| `grasp_below_top` | 0.045 | m | Standing items: grasp this far below the top |
| `grasp_min_z` / `grasp_min_z_lying` | 0.03 / 0 | m | Minimum grasp height (standing / lying) |
| `pet_lying_shift` | (default 0.023) | m | Lying PET: grasp shifted from the bottle center toward its base |
| `reach_x` / `reach_z` / `reach_pitch` | 0.22 / 0.16 / 30 | m / m / deg | Old episodes: initial fingertip reach point |
| `shake_amp` / `shake_count` | 0.15 / 1 | rad / times | Shake amplitude · count |
| `pick_r_min` / `pick_r_max` | (default 0.10 / 0.50) | m | Target position: shoulder → object center distance |
| `pick_bearing_max` · `pick_lying_axis_max` | (default 90) · 30 | deg | Target lateral angle · lying long-axis angle range — the real mission realigns the base before handing to the VLA when off by more than 20° (realign_off_rad 0.35). Beyond 60° the wrist cannot turn enough and even the teacher managed only 1~2 % |
| `pick_wall_ratio` | (default 0.3) | - | Fraction of episodes with the target next to a wall·box·bin |
| `cam_jitter_m` / `cam_jitter_deg` | (default 0.003 / 1.5) | m / deg | Wrist camera mounting jitter |
| `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` | 0.24 · … | | Old episodes (approach on wheels) only |

## 3. Tuning and checking

```bash
./ml/vla/teacher-eval.sh                               # 2400 runs without images (change with N · JOBS · OUT · VLA_TEACHER)
# → artifacts/datasets/vla/teacher-eval/report.md : overall success · failure reasons (reason@phase) · success by distance · lateral angle · lying · wall distance · class · item
#   below 90 % is '!', under 30 runs is '?' — these buckets have few or poor demos
```

Watching the teacher (needs a window):

```bash
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out /tmp/vla-view --episodes 5 --seed 7 --pick-only --dart 0 --view
```

`--view` shows the wrist camera image and the current phase · step · action.
Editing `teacher.json` does not change demos already generated → regenerate: `FORCE=1 VERSION=<new name> ./ml/vla/make-data.sh`, then `./ml/vla/train-smolvla.sh`.
