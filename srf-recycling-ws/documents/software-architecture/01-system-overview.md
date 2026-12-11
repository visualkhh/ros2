# 01. 시스템 구성과 역할

[아키텍처 목차](README.md)

## 목표

한 엔진 프로세스 안에서 "미션 판단", "물체 보기", "길 찾기", "VLA 팔 몰기" 를 서로 다른 노드로 나누고, 무거운 신경망은 PC 의 HTTP 서버로 뺀다. 노드는 맡은 일만 알면 되고, 서버는 GPU 가 있는 곳 어디서든 돈다.

## 노드 지도

```text
엔진 (engine/engine.cpp — 실기는 로봇, 시뮬레이터는 PC 에서 같은 엔진)
├─ mission_manager      분리수거 미션 · 스킬 전부 (판단 · 순서 · 재시도 · 성공 판정)
├─ object_detector      손목 RealSense 영상 → 검출 서버 → 3D 자리 → 물체 마커 (트랙)      [enable_camera 일 때]
├─ vla_pilot            action vla_pick — VLA 서버의 행동 묶음을 바퀴 · 팔로 내보낸다        [enable_camera 일 때]
├─ nav_cell_planner     칸 · 게이트 경로 서비스 (nav_cell/*) — viz 가 부른다                   [enable_nav2 일 때]
└─ (SRF 기반 노드) bt_navigator · planner/controller · costmap · map_marker · move_group (MoveIt)
                   · twist_mux · velocity_smoother · collision_monitor · joint_state_mux · arm_servo …

PC 의 HTTP 서버
├─ tools/detect_server.py         :8768  POST /detect/<모델>  물체 · 박스 bbox (+ OBB 각도 · 윤곽) + AprilTag
├─ tools/vla_server.py            :8766  POST /act/<run>/<step>  SmolVLA 행동 묶음
└─ tools/cloude/cloude_ai_server.py :8769  POST /<provider>/vla  Claude · OpenCode 로 쥘 곳 · 관절 차례
```

근거: 노드 생성 `engine/engine.cpp:126-146` (object_detector · vla_pilot · mission_manager), `:398` (nav_cell_planner). 서버 주소 기본값: `object_detector.hpp:44` (`127.0.0.1:8768/detect`), `mission_policy.hpp:181` (VLA `pa200.local:8766/act`), `:191` (AI `10.42.0.31:8769/opencode-go/vla`). viz 에서 고른 서버 · 모델은 `artifacts/configs/ml/model.json` 에 남아 다시 켜도 그대로다 (`engine/nodes/model_config.hpp`).

## 누가 무엇을 맡나

| 구성요소 | 맡는 일 | 맡지 않는 일 |
|---|---|---|
| `mission_manager` (`engine/nodes/mission/`) | 명령 받기, 스킬 자원 관리, 대상 고르기, 주행 감시, lock on, 집기 (스크립트 · AI 계획), 쥠 확인, 넣기와 성공 판정, 재시도, 상태 보고 | 영상 신경망, 길 계획 알고리즘, 관절 궤적 계획 |
| `object_detector` (`engine/nodes/detect/`) | 영상 보내기 (최대 12장 겹쳐), 그리퍼 · 팔 · 작은 상자 거르기, 깊이로 3D · 긴 축 · 선/누움, 물체 트랙 = 지도 마커 올리고 지우기 | 어느 물체를 집을지 고르기 |
| `vla_pilot` (`engine/nodes/vla/`) | VLA 서버에 관측을 보내고 행동 묶음을 10 Hz 로 바퀴 · 팔에 내기, 관절 offset 적용, 서버 상태 (`/health`) 재기 | 쥠 판정 · 성공 판정 (미션이 한다) |
| `nav_cell_planner` (`engine/nodes/nav/`) | 칸 · 게이트 그래프 최단 경로 (Dijkstra) → 경유점. 같은 함수 `plan_route()` 를 미션이 직접 부른다 | 장애물 회피 (Nav2 costmap 이 한다) |
| Nav2 (`bt_navigator` …) | 경유점 따라 주행, costmap 장애물 층으로 박스 · 사람 피하기 | 목표 고르기 |
| MoveIt (`move_group`) | 팔 관절 목표 · 손끝 목표 궤적 | 어디를 집을지 |
| 검출 서버 | bbox · 종류 · 각도 · 윤곽 · 태그 | 3D · 추적 (엔진이 한다) |
| VLA 서버 | 영상 + 상태 → 행동 50칸 `[v, w, j1~4, grip, done]` | 언제 멈출지 (vla_pilot · 미션이 끊는다) |
| AI 계획 서버 | 영상 + 상태 → 물체 상자 · 선/누움 · 몸 미세 조정 · 관절 차례 | 실행 (미션이 검사 후 실행) |

## 바퀴 · 팔 명령이 섞이지 않게

같은 바퀴와 팔을 여러 노드가 몰기 때문에 우선순위 mux 를 둔다.

- 바퀴: `twist_mux` — teleop 100 > `cmd_vel_recycle` 50 (미션 · vla_pilot) > `cmd_vel_nav` 10 (Nav2) (`engine/engine.cpp:404-417`). 미션이 통 앞으로 붙거나 lock on 할 때는 Nav2 를 끊지 않고 잠깐 위에서 덮는다.
- 팔: `joint_state_mux` — teleop 100 > mission 50 (`arm_joint_command_mission`: 주행 중 고개 · vla_pilot) > servo 40 (`arm_servo/joint_target`: lock on · 트래킹) > MoveIt 10 (`engine.cpp:197`).
- `collision_monitor` 는 `cmd_vel_recycle` 를 보지 않는다 — 물체 · 통에 일부러 붙는 걸음이라 막히면 안 된다. 대신 미션이 라이다로 직접 선다 (`engine.cpp:446-447`).

## 어디서 도나

- 엔진 (모든 노드): 실기는 로봇 (Pi), 시뮬레이터는 PC.
- 서버: 검출 · VLA 는 GPU PC (기본 `pa200`), AI 계획 서버는 PC. 실행 스크립트 `run-detect-server.sh` · `run-vla-server.sh` · `tools/run-cloude.sh`.
- `run-llm-server.sh` · `run-vlm-server.sh` (LLM · VLM 서버) 스크립트는 저장소에 있지만 **지금 엔진 노드 중 이 서버를 부르는 것은 없다** ([03](03-ai-responsibilities.md#llm--vlm)).

[다음: 명령 한 건의 생애주기 →](02-command-lifecycle.md)
