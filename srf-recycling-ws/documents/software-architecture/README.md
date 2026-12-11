# 재활용 워크스페이스 소프트웨어 아키텍처

> 범위: `srf-recycling-ws` 의 미션 · 검출 · 내비 · VLA 노드가 어떻게 협력하는지. 엔진 기반부 (하드웨어 · 센서 · SRF 프레임워크) 는 [../engine.md](../engine.md).
> 모두 지금 소스 코드 기준이다. 미션 규칙 요약은 [../mission.md](../mission.md).

## 먼저 보는 그림

```mermaid
flowchart LR
  UI[viz 웹<br/>분리수거 탭 · 미션 패널] -->|RPC recycle/start| WEB[viz-web 서버]
  WEB -->|action recycle| M[mission_manager]
  UI -->|service recycle/stop · skills/stop| M
  M -->|service object_detector/set_watch| D[object_detector]
  D -->|HTTP POST /detect/모델| DS[(검출 서버<br/>tools/detect_server.py :8768)]
  D -->|topic object_detector/seen · tracks| M
  D -->|service map_marker/upsert · remove| MK[map_marker]
  MK -->|topic map_markers| M
  M -->|plan_route 함수 → action navigate_through_poses| NAV[bt_navigator / Nav2]
  M -->|action move_action| MV[MoveIt move_group]
  M -->|action vla_pick| V[vla_pilot]
  V -->|HTTP POST /act/모델| VS[(VLA 서버<br/>tools/vla_server.py :8766)]
  M -->|HTTP POST /provider/vla| AI[(AI 서버<br/>tools/cloude/cloude_ai_server.py :8769)]
  M -->|topic recycle/status · skills/status| UI
```

### 한 번의 "분리수거해"

1. viz 가 RPC `recycle/start {text}` 를 부르면 viz-web 서버가 action `recycle` 에 goal 을 보낸다 (`viz/web/main.cpp:184-197`).
2. `mission_manager` 가 문장을 스킬 `recycle` 로 바꾸고, 팔 · 바퀴 · 그리퍼를 다른 스킬이 쓰고 있지 않은지 본다 (`engine/nodes/mission/mission_manager.cpp:348-363`, `:483-533`).
3. 정책 YAML · 팔 자세 · 그리퍼 조준 offset 을 다시 읽는다 (`mission_manager.cpp:686-753`).
4. 검출을 켜고 (`object_detector/set_watch`), 지도에 찍힌 찾는 종류 마커가 있으면 그것부터, 없으면 탐색 점으로 간다.
5. 대상 앞에서 손목 카메라로 lock on → 집기 (VLA · AI 계획 · 스크립트 중 정책이 고른 것) → 쥠 확인.
6. 지도 마커로 아는 그 종류 회수통 앞으로 가서 놓고, 손끝이 통 상자 안이었는지 본다.
7. 세 종류를 다 넣으면 `robot_home` 으로 돌아와 팔을 접고 `done`. 진행은 `recycle/status` · `skills/status` 로 계속 나간다.

## 문서 목차

- [01. 시스템 구성과 역할](01-system-overview.md) — 노드 지도, 누가 무엇을 맡나, PC · 로봇 배치
- [02. 명령 한 건의 생애주기](02-command-lifecycle.md) — goal 접수, 스킬 자원 검사, 정책 읽기, 실행, 결과
- [03. AI 서버와의 경계](03-ai-responsibilities.md) — 검출 · VLA · AI 계획 서버가 받는 것과 주는 것, 검출 → 물체 마커
- [04. 분리수거 미션 상세](04-sorting-mission.md) — 대상 고르기, 이동, lock on, 집기, 넣기, 재시도, 스킬 목록, 주요 파라미터
- [05. 토픽 · 서비스 · 액션과 취소](05-communication-and-cancel.md) — 이름표, 속도 · 팔 명령 우선순위, 중지
- [06. 안전 · 실패 · 시험](06-safety-and-testing.md) — 코드에 있는 안전 검사, 시험 목록

## 설계 원칙 (목표 → 이유)

- **판단은 미션 노드 하나가 한다.** `mission_manager` 가 대상 고르기 · 순서 · 재시도 · 성공 판정을 모두 갖는다. AI 서버는 "이 영상에 무엇이 있나" (검출) 와 "다음 팔 동작" (VLA · AI 계획) 만 답한다. 그래야 AI 를 바꾸거나 꺼도 미션 규칙이 그대로다.
- **모든 기능은 스킬이다.** 스킬은 쓰는 자원 (팔 · 바퀴 · 그리퍼 · 카메라) 을 적고, 자원이 겹치면 나중 요청을 거부한다 (`engine/nodes/mission/skills/skills.cpp:16-36`, `:65-76`). 같은 팔을 두 명령이 동시에 움직이는 일을 막는다.
- **숫자는 코드 밖에.** 문턱 · 시간 · 속도는 정책 YAML (`artifacts/configs/policy/mission/`), 팔 자세는 `artifacts/configs/poses/manipulator.json`, 모델 · 서버 선택은 `artifacts/configs/ml/model.json`. 명령마다 다시 읽어 빌드 없이 실기에서 바로 고친다.
- **AI 출력은 그대로 믿지 않는다.** VLA 행동은 관절 한계 · 속도 상한으로 자르고, AI 계획 관절은 움직이기 전에 범위 · 바닥 검사를 하고, 쥠은 그리퍼 전류 · 위치로 다시 확인한다.
- **멀리는 지도, 가까이는 눈.** 길은 지도 마커와 칸 경로로, 쥐기 직전은 손목 카메라 영상으로 다시 잰다.

## 코드에서 따라가기

- 미션: `engine/nodes/mission/mission_manager.hpp` · `mission_manager.cpp` · `mission_policy.hpp` · `skills/*.cpp`
- 검출: `engine/nodes/detect/object_detector.hpp` · `perception.hpp` · `object_marks.hpp` · `gripper_mask.hpp` · `detect_ignore.hpp`
- 내비: `engine/nodes/nav/nav_cell_planner.hpp`
- VLA: `engine/nodes/vla/vla_pilot.hpp`
- 노드를 만드는 곳: `engine/engine.cpp:126-146`, `:398`
- 시험: `tests/test_mission_manager.cpp` 외 ([06](06-safety-and-testing.md#시험))

[워크스페이스 README 로 돌아가기](../../README.md)
