# TODO

Compiled from a direct reading of the source code during the full docs refresh on 2026-12-11. Most important first.

## 1. Required brief scope still missing ([documents/brief.md](documents/brief.md))
- [ ] **VLM target selection · hold**: the brief requires "select the target with a VLM, test normal · ambiguous · absent cases, and hold and block follow-up actions when ambiguous or absent".
  The engine does not call a VLM today (commands use word rules; targets come from the detector + distance). Since uncertain items were removed, the simulator `ambiguous` scene is also much like a scene with no target.
- [ ] **Log raw VLA output**: each episode must record raw output → conversion → range check → whether it was executed (check `vla_pilot` logs and bags).
- [ ] **Per-episode bag**: images · instruction · raw model output · TF · execution state in the same episode (`srf_recycling_ws_real --record` MCAP exists — check whether brief item ⑪ can be recomputed from it).

## 2. Real-robot picking (in progress)
- [ ] Real-robot VLA pick success — latest: joint1 offset ±0.05 both failed → cause is closing too late; `execute_steps` 5 → 2, gripper opening 17.5 mm.
- [ ] `vla=smolvla-v10/020000` in `artifacts/configs/ml/model.json` is the 13-state format, but `vla_pilot` sends 9 state values → enabling it as-is makes the server return 400. Match it to the run used on the real robot.
- [ ] Re-measure the grasp-detection current `hold_current_a` 0.30 A on the real Dynamixel.

## 3. Real data (simulator → real gap)
The detector and VLA, trained on synthetic simulator data, have never been evaluated on real camera images.
- [ ] Collect real RealSense color · depth with `data-maker` ([data-maker/README.md](data-maker/README.md)). The engine has no Pi camera topic, so run with `PI_CAMERA=0` (`--no-pi`).
- [ ] Draw boxes with the labeler (`data-maker/run-labeler.sh`) — class names must match `CLASSES` in `ml/detector/train.py`. Keep scenes from different dates or locations separate as test.
- [ ] Real-photo sessions (`artifacts/data-maker/session_*`) do not appear in the labeler list directly (the labeler lists only `labeling/`, import only `engines/`) → add an import path.
- [ ] Real-robot VLA demos: record teleop or scripted picks with state · action · images on one timeline → `ml/vla/to_lerobot.py` format (state 9 / action 6).

## 4. Mismatches with the code (found during analysis, not fixed)
- [ ] The VLA (`tools/vla_server.py`) and VLM servers both use 8766 — they cannot run together on one PC. The `stop-vla-server.sh` comment says 8765.
- [ ] Comments in `ml/vla/setting-venv.sh` · `train-smolvla.sh` · `artifacts/configs/policy/mission/vla-local.yaml` point to a nonexistent `serve_smolvla.py`.
- [ ] `data-maker/make-vlm-data.sh` calls a nonexistent build target `srf_recycling_ws_real_steps`. `./build.sh data-engine` builds `srf_recycling_ws_real`.
- [ ] `data-maker/run-maker.sh` · `stop-maker.sh` look only in `build/`, so they fail on Mac (`build-mac/`). The maker `--help` defaults (0.05 · 1.0) differ from the code (0.12 · 0.6).
- [ ] data-maker arm commands go straight to `arm_joint_command` — in the engine that is the `joint_state_mux` output topic, so they may collide (check on the real robot).
- [ ] Stale comments: `vla_pilot.hpp` "state 13", camera 5/2 Hz in `run.cpp` usage (actually 60/30), `run.hpp` `--disable llm/vlm/vla`, `opencr_serial.hpp` arm watchdog 500 ms (firmware 1500 ms) · "M lines unused",
  `engine.cpp` "four joints ±180°" (joint4 −1.79~2.04), `viz/web` depth "424x240", `mission_manager.hpp` · `goto.cpp` "blockers are pushed aside with the arm", `data_maker.hpp` "14 steps" (actually 18).
- [ ] URDF joint limits were hand-edited in the expanded file — re-expanding the xacro reverts to the old limits ([description README](engine/description/turtlebot3_manipulation_description/README.md)).
- [ ] Marker `bin_3x` height 0.25 m differs from the simulator bin's 0.16 m.
- [ ] `sim/edit add category:"unknown"` creates an item with no parts and accesses `parts[0]` (crash risk).
- [ ] `deliver.square_back_m` is defined but never used.

## 5. To delete — what remains (old sorting-facility leftover code was removed on 2026-12-11)
- [ ] The `sim_graspable` topic and `sim/deck_free` service with no consumers, and the unused `EngineOptions.schedule_dir`.
- [ ] Old maps `artifacts/maps/map_2026112*` (do not match the current maze).
- [ ] `ml/*.sh` (`make-vla-data.sh` etc.) — old copies of the `ml/vla` · `ml/vlm` scripts. The old VLA head code (`ml/vla/data.py` etc.) cannot read the current demo format.
- [ ] If the Pi camera is not used, also `data-maker`'s default `pi_required=true` and `--pi-camera-*` in `run-engine.sh`.
