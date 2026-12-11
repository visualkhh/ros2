# 06. 안전 · 실패 · 시험

[아키텍처 목차](README.md)

## 목표

AI 답 · 지도 마커 · 검출이 틀려도 로봇이 다치거나 엉뚱한 곳으로 가지 않게, **움직이기 전과 움직이는 동안** 코드가 직접 검사한다. 모델은 안전 장치가 아니다.

## 코드에 있는 안전 검사

### 팔

- 모든 MoveIt 목표 관절을 한계 안으로 자른다 — joint1~3 ±180°, joint4 (손목) −1.79 ~ 2.04 rad (넘으면 그리퍼가 팔뚝에 닿는다) (`mission_policy.hpp:22-26`, `mission_manager.cpp:2641`).
- 그리퍼는 −10 ~ 17.5 mm. 19 mm 는 끝에 걸려 0.3~0.4 A 로 버티다 과부하였다 (`mission_policy.hpp:154`, `vla_pilot.cpp:25`).
- AI 계획 관절은 **움직이기 전에** 전부 검사: 몸 조정 15° · 6 cm 안, 관절 범위, 그리퍼 범위, 기구학으로 손끝이 바닥 아래로 안 가나. 하나라도 걸리면 쓰지 않는다 (`mission_manager.cpp:2507-2525`).
- 팔 동작 사이 mux 넘김 시간을 기다린다 — 궤적 첫 부분이 묻혀 팔이 튀지 않게 (`:2647-2652`).
- 엔진이 켜지거나 OpenCR 이 다시 켜지면 팔을 접는다 (`:422-455`).

### 바퀴

- VLA 행동 속도는 0.15 m/s · 1.0 rad/s 로 자른다 (학습 데이터의 두 배 안) (`vla_pilot.cpp:26`, `:286-287`). 엔진의 velocity_smoother 가 모든 명령을 0.26 m/s · 1.0 rad/s 로 다시 자른다 (`engine/engine.cpp:418-429`).
- `collision_monitor` 는 Nav2 · teleop 명령은 막지만 `cmd_vel_recycle` 은 보지 않는다 (일부러 붙는 걸음). 대신 미션이 라이다로 직접 선다: 통 앞 0.17 m, lock on 중 돌 자리가 0.28 m 안이면 돌지 않고 물러나거나 앞으로 (`skills/approach.cpp:207-211`), 물러날 때는 뒤 라이다를 본다 (`back_out`).
- 주행 감시: 20 s 제자리, 30 cm 안에서 한 바퀴 넘게 돌기 → 그 목표 포기 (`mission_manager.cpp:1113-1191`).

### 물체

- 들고 가는 동안 걸음마다, 놓기 직전에 쥠을 다시 본다 (`:1211-1221`, `:2110-2116`).
- 놓은 손끝이 통 상자 밖이면 성공으로 세지 않는다 (`:2140-2151`).
- 못 넣은 물체는 공중이 아니라 바닥 가까이 내려놓는다 (`:1522-1532`).

### 시간 한도

| 무엇 | 한도 |
|---|---|
| lock on | 12 s (멀리서 다가가는 중 · 서서 보는 중은 빼고 최대 40 s) |
| VLA 집기 한 번 | 40 s (`pick.vla.timeout_s`), 서버 실패 3번 잇달아면 끝 |
| AI 계획 답 | 300 s (`pick.planner.timeout_s`) |
| 검출 요청 | 5 s (`ObjectDetector::Options.detect_timeout`) |
| 집은 뒤 바닥 다시 보기 | 3 s (`pick.floor_check_s`) |

### 한계 (코드가 하지 않는 것)

- 하드웨어 비상정지 · 모터 드라이버 보호를 대신하지 않는다.
- `cmd_vel_recycle` 걸음은 충돌 감시 밖이다 — 라이다 (바닥 위 13 cm) 에 안 걸리는 낮은 것에는 미션의 라이다 검사도 안 듣는다.
- 회수통이 가득 찼는지는 모른다 (지도 마커로만 안다).

## 실패 결과 읽기

| `state` | 뜻 |
|---|---|
| `done` | 그 스킬의 끝 조건을 채웠다 (분리수거: 세 종류를 넣었거나 탐색 경로 두 바퀴 끝) |
| `failed` | 이유는 `error` (예: "탐색 경로가 없다", "… 회수통 approach 마커가 없다", "팔: MoveIt 실패") |
| `stopped` | 중지 · 새 명령 · action 취소 |
| `rejected` | 같은 자원을 다른 스킬이 쓰는 중 (`skills/status` 의 `rejected` 에 이유) |

분리수거 중 물체 하나를 못 집거나 못 넣는 것은 미션 실패가 아니다 — 그 물체를 넘기고 계속한다 ([04](04-sorting-mission.md#5-재시도--끝)).

## 시험

```bash
cd srf-recycling-ws
./run-tests.sh     # build.sh tests 로 빌드한 뒤 srf_core_tests · srf_simulator_tests · srf_bag_tests · srf_recycling_ws_tests 를 차례로
```

`srf_recycling_ws_tests` 에 드는 파일 (`CMakeLists.txt:330-341`):

| 파일 | 시험 | 보는 것 |
|---|---|---|
| `tests/test_mission_manager.cpp` | `mission_parse_command` · `mission_search_route_and_seen` · `mission_front_point_and_object_at` · `mission_front_extent` · `mission_aim_joints_gripper_faces_object` · `mission_parse_seen` · `mission_visual_servo_step` · `mission_align_push_arc` · `mission_drive_track_joint1` | 명령 해석, 탐색 경로 · 대상 고르기, 라이다 앞 점, 팔 겨누기 · 화면 서보 기하, 누운 것 밀기 호, 주행 트래킹 joint1 |
| `tests/test_mission_policy.cpp` | `mission_policy_schema_matches_code` · `mission_policy_default_file_clean` · `mission_policy_extends_and_errors` | schema 기본값 = 코드 기본값, default.yaml 경고 없음, extends · 덮어쓰기 · 순환 · 잘못된 값 |
| `tests/test_skills.cpp` | `skills_resource_reject_and_states` · `skills_continuous_stop` · `skills_arm_poses_file` · `skills_goto_goal_and_conflicts` · `skills_look_around_new_markers` | 자원 겹침 거부, 계속 스킬 중지, `manipulator.json` 자세, 이동 목표, 둘러보기 새 마커 |
| `tests/test_object_marks.cpp` | `object_marks_average_and_forget` · `_flicker_keeps_track` · `_single_false_detection` · `_removed_object_forgotten` · `_memory_marks` · `_on_floor` · `gripper_mask_covers_fingers_not_gap` · `detect_ignore_per_class` · `detect_ignore_max_box_area` | 트랙 평균 · 확정 · 삭제, 깜빡임, 헛 검출, 기억 마커, 바닥 판정, 그리퍼 마스크, 클래스별 거르기 |
| `tests/test_nav_cell_planner.cpp` | `nav_cell_route_goes_and_comes_back_through_gates` | 칸 · 게이트 경로 왕복 |
| `tests/test_vla_pilot.cpp` | `vla_reply_parse` · `vla_request_parts` · `server_base_url` · `vla_front_window` | VLA 답 해석, multipart 요청, 서버 주소, 앞 라이다 창 |
| `tests/test_opencr.cpp` · `tests/test_align_depth.cpp` | (엔진 기반부) | OpenCR 명령 · 자이로, 깊이 정렬 |

이 시험은 함수 단위다. 미션 전체 흐름 (주행 · lock on · 집기 · 넣기) 은 시뮬레이터에서 화면을 켜고 같이 보며 시험하고, 시뮬레이터 진실값과 로그로 숫자를 맞춰 본다 — 시뮬레이터 통과를 실기 성공으로 치지 않는다.

[이전: 통신 · 취소](05-communication-and-cancel.md) · [아키텍처 목차](README.md)
