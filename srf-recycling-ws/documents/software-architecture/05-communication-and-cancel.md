# 05. 토픽 · 서비스 · 액션과 취소

[아키텍처 목차](README.md)

## 언제 무엇을 쓰나

| 방식 | 쓰는 때 | 예 |
|---|---|---|
| Action | 오래 걸리고 취소 · 결과가 필요한 일 | `recycle`, `vla_pick`, `navigate_through_poses`, `move_action` |
| Service | 짧은 요청 · 답 | `recycle/stop`, `skills/stop`, `object_detector/set_watch` |
| Topic | 상태 · 센서 · 명령 흐름 | `recycle/status`, `object_detector/seen`, `cmd_vel_recycle` |
| HTTP | 엔진 밖 AI 서버 | 검출 · VLA · AI 계획 서버 |

`recycle` · `vla_pick` 의 goal · feedback · result 는 모두 String (JSON 또는 문장) 이다. 네트워크 코덱은 `register_recycle_action_codec()` 로 로봇과 viz-web 이 같이 등록한다 (`mission_manager.hpp:47-75`).

## 이름표

### mission_manager (`mission_manager.cpp:277-457`)

| 종류 | 이름 | 내용 |
|---|---|---|
| action 서버 | `recycle` | goal = 명령 문장 또는 `{"skill", …}` · result = `{command, ok, state, detail|error, policy, …}` |
| service | `recycle/stop` (Trigger) | 모든 스킬 중지 |
| service | `skills/stop` (String `{"skill"}`) | 스킬 하나 중지 |
| service | `recycle/policies` (String) | 정책 파일 목록 `{default, policies:[{name, vla, url, fallback, warnings}]}` |
| 낸다 | `recycle/status` (래치) | `{state, command, detail, phase, target}` |
| 낸다 | `skills/status` (래치, 바뀔 때 + 1 s) | 스킬마다 상태 · 진행 글 · 결과 · 자원, 마지막 거부, 자세 · 행동 목록 |
| 낸다 | `cmd_vel_recycle` | 통 · 물체에 붙는 걸음, lock on, 몸 미세 조정 (twist_mux 50) |
| 낸다 | `arm_joint_command_mission` | 주행 중 고개 (joint_state_mux 50) |
| 낸다 | `arm_servo/joint_target` | lock on · 트래킹 화면 서보 (mux 40) |
| 낸다 | `object_detector/lock` | 붙든 트랙 id (viz LOCK 표시) |
| 낸다 | `buzzer/play` | 단계 소리 (`mission_start` · `mission_pick` …) |
| 받는다 | `map` · `map_markers` · `scan` · `joint_states` · `camera/color/image_raw` · `camera/depth/image_rect_raw` · `object_detector/seen` · `object_detector/tracks` | |
| 부른다 | action `navigate_through_poses` · `move_action` · `vla_pick` | |
| 부른다 | service `object_detector/set_watch` · `remember` · `forget`, `map_marker/upsert` · `remove` (대상 표시 `target_object`) | |

### object_detector (`object_detector.hpp:21-36`)

| 종류 | 이름 | 내용 |
|---|---|---|
| service | `object_detector/watch` (Trigger, 토글) · `set_watch` (SetBool) | 검출 켜기 · 끄기 |
| service | `object_detector/model` (String `{name}` 또는 `{url}`) | 검출 모델 · 서버 고르기 → `model.json` |
| service | `object_detector/remember` · `forget` | 기억 마커 |
| 낸다 | `object_detector/seen` | 영상마다 `{camera, stamp, objects[{category, label, bbox, angle, base, axis_yaw, elongation, size, pose, track{id,state,confidence}, locked?}], tags, gripper, ignore_mask}` |
| 낸다 | `object_detector/tracks` (래치) | 트랙 전부 |
| 낸다 | `object_detector/status` (래치) | 켜짐 · 오류 · 초당 장 수 · 왕복 · 마지막 응답 · 서버 `/health` |
| 낸다 | `camera/fov` (래치) | 화각 (viz 가 그림) |
| 부른다 | `map_marker/upsert` · `remove` | 물체 마커 |

### vla_pilot (`vla_pilot.hpp:19-31`)

| 종류 | 이름 | 내용 |
|---|---|---|
| action 서버 | `vla_pick` | goal `{task, url, target, execute_steps, hz, timeout_s}` · result `{ok, reason, steps, requests, mean_ms}` |
| service | `vla_pilot/model` (String) | VLA 서버 · 모델, 집기 방식 (`pick_mode`), AI 계획 서버 (`planner_url`) 를 `model.json` 에 |
| 낸다 | `vla_pilot/status` (래치) | 진행, 마지막 결과, 요청 · 응답 통계, VLA 서버들 · AI 계획 서버들 `/health` (3 s 마다) |
| 낸다 | `cmd_vel_recycle` · `arm_joint_command_mission` | VLA 행동 |

### nav_cell_planner (`nav_cell_planner.hpp:16-24`)

`nav_cell/plan` · `nav_cell/goto` · `nav_cell/preview` · `nav_cell/cancel` (String JSON). viz 가 칸 경로를 미리 보고 보내는 데 쓴다. 미션은 이 서비스를 거치지 않고 같은 `plan_route()` 함수를 직접 부른다.

### viz 쪽 (`viz/web/main.cpp:184-215`)

브라우저는 SRF 를 직접 못 불러 viz-web 서버 RPC 를 거친다: `recycle/start` (→ action `recycle`), `recycle/stop`, `skills/stop`, `recycle/policies`, `nav_cell/*`, `object_detector/model`, `vla_pilot/model`. 화면은 `recycle/status` · `skills/status` · `object_detector/seen` · `object_detector/status` · `vla_pilot/status` · `map_markers` 를 구독한다 (`viz/web/www/plugins/recycle.js` · `mission.js` · `manipulator.js`).

## 우선순위 mux — 왜

미션 · VLA · Nav2 · MoveIt · 사람 조종이 같은 바퀴와 팔을 몬다. 명령을 끊고 다시 보내는 대신 **우선순위 mux** 로 잠깐 덮는다:

- 바퀴 `twist_mux`: teleop 100 > `cmd_vel_recycle` 50 > `cmd_vel_nav` 10 (timeout 0.5 s · 0.3 s) (`engine/engine.cpp:404-417`). 그래서 미션이 통 앞에 붙는 동안 Nav2 경로는 그대로 둘 수 있다.
- 팔 `joint_state_mux`: teleop 100 > mission 50 > servo 40 > MoveIt 10 (`engine.cpp:197`). 미션은 고개를 쥔 뒤 MoveIt 동작 전에 mux timeout 만큼 (0.6 s, `lockon.release_wait_s`) 기다리고, 주행 트래킹이 servo 를 쓰고 있었으면 1.1 s 기다린다 — 아니면 궤적 첫 부분이 묻혀 팔이 튀었다 (`mission_manager.cpp:2639-2652`).

## 취소와 중지

```mermaid
flowchart LR
  A[recycle/stop] -->|generation_ +1 · 계속 스킬 멈춤 신호| G
  B[skills/stop 팔·바퀴 스킬] -->|generation_ +1| G
  C[새 명령 run_skill] -->|generation_ +1| G
  D[home 명령] -->|generation_ +1 · 자원 풀림 10 s 기다림| G
  E[action 취소] -->|is_cancel_requested| G
  G[alive = false] --> H[nav goal 취소 · MoveIt goal 취소 · vla_pick 취소 · 바퀴 0]
```

- **generation**: `run_skill()` 은 시작할 때 `generation_` 을 올리고 그 값을 들고 다닌다. 모든 기다림 고리에서 `alive(handle, generation)` (= 숫자가 그대로이고 action 취소가 없다) 을 보고, 거짓이면 하위 goal 을 취소하고 빠진다 (`mission_manager.hpp:238`, `:1044-1047`, `:2599-2603`, `:2663-2667`).
- **팔 · 바퀴 스킬은 한 번에 하나**라 generation 하나로 충분하다. 자원을 안 쥐는 계속 스킬 (`detect` · `shape_detect` · `drive_track` · `grip_check`) 은 각자 멈춤 깃발을 쓴다 (`:392-420`).
- `recycle/stop` 은 도는 것이 없으면 `false, "하던 미션이 없다"` 를 돌려준다.
- 멈추면 로봇은 **그 자리에 선다** (팔은 마지막 자세). 처음 자리로 가려면 `중지하고 처음위치로`.
- `vla_pilot` 은 자기 goal 이 취소되면 바퀴를 세우고 `reason: cancel` 로 끝낸다 (`vla_pilot.cpp:399`).

[이전: 분리수거 미션](04-sorting-mission.md) · [다음: 안전 · 시험](06-safety-and-testing.md)
