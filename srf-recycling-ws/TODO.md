# TODO

2026-12-11 문서 전면 갱신 때 소스코드를 직접 읽고 정리했다. 위에서부터 중요한 순.

## 1. 발제 필수 범위 중 아직 없는 것 ([documents/brief.md](documents/brief.md))
- [ ] **VLM 대상 선택 · 보류**: 발제는 "VLM 으로 대상 선택, 정상·모호·부재 시험, 모호·부재면 보류하고 후속 동작 차단"을 필수로 한다.
  지금 엔진은 VLM 을 부르지 않는다 (명령은 단어 규칙, 대상은 검출기 + 거리). 시뮬레이터 `ambiguous` 장면도 불확실 물품을 없앤 뒤로는 대상 없는 장면과 비슷하다.
- [ ] **VLA 원출력 기록**: 원출력 → 변환 → 범위 검사 → 실행 여부를 회차마다 남겨야 한다 (`vla_pilot` 로그·bag 확인).
- [ ] **회차 bag**: 영상·지시·모델 원출력·TF·실행 상태를 같은 회차로 (`srf_recycling_ws_real --record` MCAP 이 있다 — 발제 ⑪ 재계산이 되는지 확인).

## 2. 실기 집기 (진행 중)
- [ ] VLA 집기 실기 성공 — 최근: joint1 offset ±0.05 둘 다 실패 → 원인은 닫는 때가 늦은 것, `execute_steps` 5 → 2, 그리퍼 열림 17.5 mm.
- [ ] `artifacts/configs/ml/model.json` 의 `vla=smolvla-v10/020000` 은 state 13 꼴인데 `vla_pilot` 은 state 9 를 보낸다 → 이대로 켜면 서버가 400. 실기에서 쓰는 런과 맞춘다.
- [ ] 쥠 판정 전류 `hold_current_a` 0.30 A 를 실기 Dynamixel 로 다시 잰다.

## 3. 실제 데이터 (시뮬레이터 → 실물 차이)
시뮬레이터 합성 데이터로 학습한 검출기·VLA 를 실제 카메라 이미지로 평가한 적이 아직 없다.
- [ ] `data-maker` 로 실기 RealSense color·depth 모으기 ([data-maker/README.md](data-maker/README.md)). Pi 카메라 토픽은 엔진에 없으므로 `PI_CAMERA=0` (`--no-pi`) 로 돌린다.
- [ ] 라벨러 (`data-maker/run-labeler.sh`) 로 상자 그리기 — 클래스 이름은 `ml/detector/train.py` `CLASSES` 와 같게. 날짜·위치가 다른 장면은 test 로 따로.
- [ ] 실사진 세션 (`artifacts/data-maker/session_*`) 이 라벨러 목록에 바로 안 뜬다 (라벨러는 `labeling/` 만, 가져오기는 `engines/` 만) → 가져오는 길을 만든다.
- [ ] 실기 VLA 시범: teleop 이나 스크립트 집기를 상태·행동·영상을 같은 시각표로 기록 → `ml/vla/to_lerobot.py` 꼴 (state 9 / action 6).

## 4. 코드와 어긋난 것 (분석 중 발견, 고치지 않음)
- [ ] VLA (`tools/vla_server.py`) 와 VLM 서버가 둘 다 8766 — 한 PC 에서 같이 못 켠다. `stop-vla-server.sh` 주석은 8765.
- [ ] `ml/vla/setting-venv.sh` · `train-smolvla.sh` · `artifacts/configs/policy/mission/vla-local.yaml` 주석이 없는 `serve_smolvla.py` 를 가리킨다.
- [ ] `data-maker/make-vlm-data.sh` 가 없는 빌드 대상 `srf_recycling_ws_real_steps` 를 부른다. `./build.sh data-engine` 은 `srf_recycling_ws_real` 을 빌드한다.
- [ ] `data-maker/run-maker.sh` · `stop-maker.sh` 가 `build/` 만 봐서 맥 (`build-mac/`) 에서 안 뜬다. maker `--help` 기본값 (0.05 · 1.0) 이 코드 (0.12 · 0.6) 와 다르다.
- [ ] data-maker 팔 명령이 `arm_joint_command` 에 직접 간다 — 엔진에서는 `joint_state_mux` 출력 토픽이라 겹칠 수 있다 (실기 확인).
- [ ] 낡은 주석: `vla_pilot.hpp` "state 13", `run.cpp` 사용법의 카메라 5/2 Hz (실제 60/30), `run.hpp` `--disable llm/vlm/vla`, `opencr_serial.hpp` 팔 감시 500 ms (펌웨어 1500 ms)·"M 줄 안 씀",
  `engine.cpp` "네 관절 ±180°" (joint4 −1.79~2.04), `viz/web` depth "424x240", `mission_manager.hpp` · `goto.cpp` "막은 것은 팔로 치운다", `data_maker.hpp` "14단계" (실제 18).
- [ ] URDF 관절 한계는 펼친 파일에서 손으로 고쳤다 — xacro 를 다시 펼치면 옛 한계로 돌아간다 ([description README](engine/description/turtlebot3_manipulation_description/README.md)).
- [ ] 마커 `bin_3x` 높이 0.25 m 와 시뮬레이터 회수통 0.16 m 가 다르다.
- [ ] `sim/edit add category:"unknown"` 이면 부품 없는 물품을 만들고 `parts[0]` 에 접근한다 (크래시 위험).
- [ ] `deliver.square_back_m` 은 정의만 있고 쓰이지 않는다.

## 5. 지울 것 — 옛 선별장 홀 흔적 (효과 없음)
- [ ] `SceneConfig::distractors/people/forklifts` 와 이를 넘기는 `--distractors/--people/--forklifts` (시뮬레이터·snapshot·`recycling/reset`·`dataset.cpp`), 효과 없는 `--arm`.
- [ ] `simulator/world/agents.{hpp,cpp}` (Worker · Forklift), 호출 버튼 (`CallButtonSpec` · `touch` · `request_supply/empty` · `start_next_job`), `cell_state`·`wheelie_drop` 등 빈 필드, 컨베이어 (`add_conveyor_render` · `conveyor_items_`).
- [ ] 수거함 상태 램프가 옛 홀 자리 (x 8.585) 에 그려진다 (`recycling_world.cpp` 1396 근처).
- [ ] 거의 안 쓰는 절차 텍스처 (`render/textures.cpp` 의 concrete · wheelie · crate · sign …), 늘 빈 `BinSpec::texture`.
- [ ] 받는 곳 없는 `sim_graspable` 토픽 · `sim/deck_free` 서비스, 읽지 않는 `detector/*_picam_ignore.json`, 쓰지 않는 `EngineOptions.schedule_dir`.
- [ ] 옛 지도 `artifacts/maps/map_2026112*` (지금 미로와 맞지 않음).
- [ ] `ml/*.sh` (`make-vla-data.sh` 등) — `ml/vla`·`ml/vlm` 스크립트의 옛 사본. 옛 VLA 헤드 코드 (`ml/vla/data.py` 등) 는 지금 시범 꼴을 못 읽는다.
- [ ] Pi 카메라를 쓰지 않는다면 `data-maker` 기본 `pi_required=true` 와 `run-engine.sh` 의 `--pi-camera-*` 도.
