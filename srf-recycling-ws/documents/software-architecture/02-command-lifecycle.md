# 02. 명령 한 건의 생애주기

[아키텍처 목차](README.md)

## 목표

명령 하나가 들어와서 끝날 때까지 (1) 같은 팔 · 바퀴를 두 명령이 동시에 쓰지 않고, (2) 언제든 멈출 수 있고, (3) 진행이 화면에 보이게 한다.

## 시퀀스 (예: "분리수거해")

```mermaid
sequenceDiagram
  actor U as 사용자
  participant W as viz 웹 (recycle.js · mission.js)
  participant S as viz-web 서버 (viz/web/main.cpp)
  participant M as mission_manager
  participant D as object_detector
  participant N as bt_navigator
  participant A as move_group (MoveIt)

  U->>W: 분리수거 버튼
  W->>S: RPC recycle/start {text:"분리수거해"}
  S->>M: action recycle goal (String)
  M->>M: goal 콜백: 스킬 이름 · 자원 검사 (겹치면 거부)
  S-->>W: {accepted, goal_id}
  M->>M: run → skills_.start → run_skill
  M->>M: 팔 자세 · 정책 YAML · 조준 offset · model.json 다시 읽기
  M->>D: service object_detector/set_watch(true)
  D-->>M: topic object_detector/seen · tracks, map_markers
  M->>N: action navigate_through_poses (칸 경유점)
  M->>A: action move_action (자세 · 손끝)
  M-->>W: topic recycle/status (state · phase · detail)
  M-->>W: topic skills/status (스킬 표 · 1 s 마다)
  M-->>S: action result {ok, state, detail|error, policy}
```

## 단계별

1. **접수** — viz 는 SRF action 을 직접 부르지 못해 viz-web 서버의 RPC `recycle/start` 를 거친다. 본문이 `{skill, …}` 이면 JSON 그대로, 아니면 `text` 를 goal 로 보낸다 (`viz/web/main.cpp:191-205`).
2. **goal 콜백 (받을지 말지)** — 문장 → 스킬 이름 (`skill_of`, `mission_manager.cpp:51-57`). 그 스킬이 쓰는 자원 (팔 · 바퀴 · 그리퍼) 을 다른 스킬이 쓰고 있으면 **거부**하고 이유를 `skills/status` 의 `rejected` 에 남긴다. `home` 과 모르는 명령은 일단 받는다 (`mission_manager.cpp:350-362`). 동시에 도는 goal 은 5개까지 (감지 · 주행 트래킹 같은 카메라 스킬이 팔 스킬과 같이 돈다).
3. **실행 (`run`)** — 모르는 명령이면 `failed`. `detect` · `shape_detect` · `grip_check` · `drive_track` · `remember` 는 자원을 안 쥐는 스킬이라 따로 돈다. `home` 은 하던 것을 먼저 멈추게 하고 자원이 풀리길 10 s 까지 기다린다. 나머지는 `skills_.start()` 로 사용중이 되고 `run_skill()` 로 간다 (`mission_manager.cpp:483-533`).
4. **준비 (`run_skill`)** — `generation_` 을 하나 올린다 (하던 run 은 이 숫자가 바뀐 것을 보고 멈춘다). 팔 자세 · 행동 (`manipulator.json`), 정책 YAML, 그리퍼 조준 offset (`artifacts/configs/offset/<real|sim>_vla_gripper_offset.json`), 집기 방식 (`model.json planner.mode`) 을 **명령마다 다시 읽는다** (`mission_manager.cpp:679-753`). 우선순위: 정책 파일 < model.json < 명령 인자.
5. **스킬 실행** — 이름에 맞는 `skill_*` 를 부르거나 (`mission_manager.cpp:764-816`), `recycle` 이면 미션 루프 ([04](04-sorting-mission.md)).
6. **끝** — `finish()` 가 단계를 비우고, `recycle` 이면 완료 · 실패 소리를 내고, `recycle/status` 에 끝 상태를 낸다. 결과 JSON `{command, ok, state, detail|error, policy, …}` 이 action result 로 돌아가고 스킬 표에 완료 · 실패 · 중지로 남는다 (`mission_manager.cpp:670-678`, `:525-532`). 예외가 나도 (예: 자세 없음) 스킬이 사용중으로 남지 않게 잡는다 (`:518-524`).

## 상태 값

| 어디 | 값 |
|---|---|
| `recycle/status` `state` | `idle` · `running` · `done` · `failed` · `stopped` (`mission_manager.hpp:39`) |
| `recycle/status` `phase` | `탐색` · `대상 이동` · `lockon 접근` · `pick` · `picked` · `bin 이동` · `bin 접근` · `place` · `귀환` (스킬마다 `줍기` · `넣기` · `이동` · `치우기` · `둘러보기` …) |
| 스킬 상태 (`skills/status`) | `대기` · `사용중` · `완료` · `실패` · `중지` (`skills/skills.hpp:25-30`) |
| action result `state` | `done` · `failed` · `stopped` · `rejected` |

## 켜질 때

엔진이 켜지거나 OpenCR 이 다시 켜지면 (`joint_states` 가 5 s 넘게 끊겼다 다시 옴) 팔을 접는다 — 자세 스킬 `stow` 를 3 s 간격으로 5번까지 (`mission_manager.cpp:422-455`). 다른 스킬이 팔을 쓰는 중이면 그 스킬에 맡긴다.

[이전: 시스템 구성](01-system-overview.md) · [다음: AI 서버와의 경계](03-ai-responsibilities.md)
