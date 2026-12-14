> **Historical record.** The architecture at the time of this test (coordinator · LLM · VLM · work-mat sorting area) no longer exists in the code. For the current architecture, see [README.md](README.md).

# Recycling mission integration test report — 2026-11-29

Brief: [brief.md](brief.md) · Mission spec draft: [mission.md](mission.md)

## Environment

- Simulator: `run-simulator-vizweb-ai.sh --camera 640x480`
- AI: LLM :8767 (gemma3:4b), VLM :8766 (`runs/v1/merged`), VLA :8765 (`runs/v3/head.pt`)
- Map: `recycling_facility`, start (2.2, 3.9)
- Commits: srf `24c7682`, parent `dd8adae` (+ the commit for this document)

## Passed

| Test | Input/action | Result |
|---|---|---|
| MoveIt Plan/Execute | `0.1851,0.0594,0.325,-78.18` | Plan 238 pts / Execute done, TCP 0.1859,0.0596,0.3239 (1.4 mm, 0.42° snap) |
| MoveIt speed | `Speed × 1` → `2` | 3.80 s / 78 pts → 2.06 s / 43 pts |
| MoveIt planner selection | `JointSpacePlanner` | status `[srf_moveit/JointSpacePlanner]`, 1.40 s / 30 pts |
| MoveIt controller selection | `SimpleControllerManager` | controller field passed per goal, execution done |
| TCP marker on first load | refresh | disc shown at the actual TCP, drawn as a circle on screen even edge-on |
| TCP drag | drag the yellow disc | X 0.194 → 0.1624, Y 0 → 0.0587 |
| Joint Axes | actual URDF rotation axes | magenta axes shown at joint positions |
| Natural-language rules | "바구니 비워 달라고 해" ("ask to empty the basket") | `request_empty` (blocks LLM misrouting) |
| | "지금까지 한 거 저장해" ("save what you've done so far") | `save_map`, saved `map_20261129_231544` |
| | "작업 매트로 이동해" ("go to the work mat") | `go_to work_mat` → `work_mat_approach` (3.3, 3.9) |
| | "종이 수거함으로 가" ("go to the paper bin") | `go_to bin_paper` → `bin_paper_approach` |
| | "춤춰" ("dance") | `dance` |
| | "앞에 뭐가 보여?" ("what do you see ahead?") | `vlm_query` response generated |
| Nav | `캔 수거함 앞으로 가` ("go to the front of the can bin") | reached `bin_can_approach` (6.99,2.95, tolerance) |
| Nav (4 people, 1 forklift) | same goal | stopped in front of obstacles, then arrived, `goal_status=reached` |
| Arm preset | "팔 접어" ("fold the arm") | STOW pose `[0,-1.75,1.344,0.902]`, MoveIt `Execute 완료` (Execute done) |
| Schedule | "매일 아침 9시에 분리수거해" ("sort the recycling every morning at 9") | `daily_sort` registered, next 09:00 shown in `scheduler/status` |
| bag | `srf bag record -a --duration 15s` | 52 topics, 9,508 msgs, 87.5 MB, dropped 0 |
| Unit tests | `run-tests.sh` | srf 99, sim 5, bag 5, ws 56 passed |

## Failures/on hold — mission blockers

### 1. VLM fails to make normal selections (top priority)

- v1 test set of 400 images: select 40.5%, ambiguous 3.2%, absent 100%, detect precision 0%, recall 0%.
- Live: in front of the work mat (camera at both 424x240 and 640x480), a green can is clearly visible, yet the answer is
  `{"decision":"hold","reason":"absent"}`.
- At 640x480 it once selected a **nonexistent PET bottle** with `{"category":"pet","label":"small_juice",...}`, target_xyz 1.43 m (basket/background) → VLA drove to the wrong place.
- After merging the v3 partial adapter (2 epochs), test: select 40.9%, ambiguous 0%, detect 1.1% — no improvement.
- **Cause**: both v1 and the v3 partial collapse to absent. v3 needs to finish its 4 epochs on CUDA.
- **Impact**: normal runs stall at the VLM and never reach pick/place. Ambiguous/absent cases are blocked by hold, but the reason comes out as `absent`, so the ambiguous metric is wrong.

### 2. VLA closed-loop failure

- press: both v1 and v3 drive forward at `v≈0.05` for 250+ steps, only close the gripper and never press the button → 120 s timeout.
- pick: drives and operates the gripper toward the target given by the VLM, but the item in `recycling/truth` never changes to `held`.
- **Cause**: the head policy (30 episodes, 1,473 steps) does not converge in closed loop. The demos are the teacher's rule-based moves, so the distribution is also narrow.
- **Impact**: the brief's requirement "VLA for at least one of approach, pick or place" cannot be demonstrated with the current model.

### 3. Result verification and retries not implemented

- `Coordinator::sort` only does `placed[category]++` after VLA place returns success. It does not check with a new observation whether the item is inside the basket or released from the gripper.
- There is no loop of up to 2 re-observations and retries on VLM/VLA failure (absent ends immediately, VLA failure becomes an error).
- Does not match brief item ⑤ (verify with a new observation) or the retry/intervention criteria.

### 4. Other observations

- VLM `vlm/objects` (detect) returns an empty array even on normal scenes. `vlm/query` produces natural-language answers, but only generic descriptions.
- With the 424x240 camera, the VLM says absent more often. 640x480 is slightly better but not decisive.
- Calling `prompt/cancel` from the CLI fails due to a service response type mismatch (`service response encoding failed`). Cancelling from the web or via the action works.
- `prompt/preview` skips the LLM once a rule matches, so it is fast and stable. Expressions not covered by rules still depend on LLM quality, though.

## Fixed this round

- VLA 9th output `arm_speed` (rad/s): data labels, training/evaluation/ONNX/server, C++ 50 ms interpolation, backward compatibility with the 8-output v1.
- Fixed rule-based commands: empty/refill/save/sort/dance/what's ahead/work mat/basket/call panel/remember/stop.
- `go_to` for baskets, mats and panels automatically targets the `_approach` marker (fixes getting blocked by driving to the object center).
- MoveIt planner/controller runtime selection, Speed ×, TCP marker/drag, Joint Axes, fix for ROS2 control joint limit contamination.
- Confirmed bag recording.

## Next (in order of unblocking)

1. Finish v3's 4 epochs with `ml/vlm/train-cuda.sh` on the RTX 5060 → replace `runs/v3/merged` → re-measure VLM unit tests (normal/ambiguous/absent).
2. Generate more varied VLA demos (speed, approach direction, failure recovery) and train v4. Measure success rates starting with closed-loop press/pick.
3. Add result verification (new camera observation + comparison against `recycling/truth`) and a 2-retry loop to `sort`.
4. Once the VLM's normal selection is stable, record and replay the full "1 can → can basket" process under the same episode ID.

## 2026-11-29 23:20 additional tests (after deploying rules, retries and approach)

| Test | Result |
|---|---|
| "지금까지 한 거 저장해" ("save what you've done so far", submit) | `save_map` done, `artifacts/maps/map_20261129_231544` created |
| "캔 수거함 앞으로 가" ("go to the front of the can bin") | redirected to `bin_can_approach`, arrived at (6.99,2.95) |
| "작업 매트로 이동해" ("go to the work mat") | `work_mat_approach` (3.3,3.9) |
| "종이 수거함으로 가" ("go to the paper bin") | planned `bin_paper`, used the approach marker |
| VLM retry (can, 640x480) | `hold/absent` all 3 times → pick phase skipped |
| VLM retry (all, 640x480) | once wrongly selected `pet/small_juice` (target 1.43 m), absent on the other run |
| "앞으로 1미터 가" ("go forward 1 meter") → "멈춰" ("stop") | stopped immediately, vel 0, previous task cancelled |
| bag 15 s | 52 topics, 9,508 msgs, 87.5 MB, dropped 0 |

### Confirmed mission blockers
- Even at 640x480, the VLM held a normal can as absent 3 times in a row. This matches the collapse seen in the v1 test (select 40.5%).
- VLA press/pick does not complete within 120 s. Both v1 and v3 either only drive forward or only close the gripper.
- So the full "1 can → can basket" process stops at the VLM selection phase. Even runs that reached the VLA did not get pick to produce held.

## VLA arm_speed measurements

- While running a press goal with the v3 head (9 outputs), `arm_joint_command` was published at **17–19 Hz** (50 ms interval).
  The path that interpolates the existing 4 Hz position commands every 50 ms within the `arm_speed` limit actually works.
- Raw feedback output: `v=0.0526, w=-0.0025, gripper=-0.0034, speed=0.3079`.
- The C++ node also accepts the v1 head (8 outputs) and runs it with a default speed of 0.8 (backward compatible).
- However, the press motion itself did not press the button within 120 s (a model policy problem; see section 2 above).
