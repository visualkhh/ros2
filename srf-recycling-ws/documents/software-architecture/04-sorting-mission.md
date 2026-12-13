# 04. 분리수거 미션 상세

[아키텍처 목차](README.md) · 규칙 요약: [../mission.md](../mission.md)

미션 루프는 `run_skill()` 의 `recycle` 부분 (`engine/nodes/mission/mission_manager.cpp:818-970`) 이고, 물체 하나는 `collect()` = `pick()` + `deliver()` (`:1476-1535`) 로 처리한다.

## 전체 흐름

```mermaid
flowchart TD
  A[시작: wanted = can·pet·paper<br/>넘김·헛것·실패횟수 비움] --> B[검출 켬 → 2 s → 팔 cruise]
  B --> C{pick_target: 지도의 찾는 종류 마커<br/>넘긴 것 빼고 가장 가까운 것}
  C -->|있음| P
  C -->|없음| D[drive: search_i 로 · 고개 훑기]
  D -->|visible_target / 몸 앞 0.15~0.40 m 마커| P
  D -->|도착| E[i+1 · 쉬던 종류 다시 찾기]
  E --> C
  P[collect] --> P1[pick: 설 자리 → lock on → 집기 → 쥠 확인]
  P1 -->|실패| Q[release · 넘김 · tries+1<br/>6번이면 이 탐색 점에서 쉼]
  Q --> C
  P1 -->|성공| P2[deliver: 회수통 approach → 통 앞 → 놓기 → 통 안?]
  P2 -->|실패| P3[30 cm 물러나 한 번 더 → 그래도 실패면 바닥에 놓고 넘김]
  P3 --> C
  P2 -->|성공| F{wanted 비었고 쉬는 종류 없음?}
  F -->|아니오| C
  F -->|예| G[robot_home → stow → done]
```

## 1. 대상 고르기

- **지도 마커부터** — `pick_target()`: `owner=object_detector` 이고 찾는 종류 (`wanted_`) 인 마커 중 넘긴 것을 빼고 로봇에서 가장 가까운 것. 한 번 본 마커도 고른다 (실기 검출은 깜빡여 두 번 쌓이길 기다리면 지나쳤다). 넘긴 마커는 그 뒤 5번 더 보이면 다시 고른다 (`mission_manager.cpp:241-259`).
- **가는 길에** — 탐색 주행 중 `visible_target()` 이 같은 규칙으로 고르고, 마커가 아직 없으면 지금 영상에서 찾는 종류가 1.2 m (`search.see_range_m`) 안에 보일 때 그 자리 25 cm 안 마커로 바로 간다 (`:1355-1395`).
- **몸 바로 앞** — 라이다 (바닥 위 13 cm) 에 안 걸리는 낮은 물품을 밀고 가지 않게, 몸 앞 0.15~0.40 m · 폭 ±0.17 m 에 찾는 종류 마커가 있으면 서서 그것부터 (`:1228-1255`). 그냥 지나가는 길 (첫 이동 · 귀환) 과 들고 가는 중 · 목표 근처에서는 하지 않는다.
- **헛것 넘기기** — 눈으로 한 번도 못 본 채 놓친 자리를 (종류 · 20 cm) 로 세고, 3번이면 그 둘레 마커를 넘김에 넣는다 (`:933-937`, `:1458-1474`).

## 2. 이동 (`drive`, `:973-1258`)

- 길: `plan_route()` (`engine/nodes/nav/nav_cell_planner.hpp:39-46`) 가 지도의 칸 (`cell`) · 게이트 (`gate`) 구역으로 출발 → 목표를 Dijkstra 로 잇고, 게이트마다 상자의 두 끝을 경유점으로 찍는다. 미션은 그 경유점을 **직접** `bt_navigator` 의 `navigate_through_poses` 로 보낸다 (`nav_cell/*` 서비스는 viz 용). 왜: 좁은 미로에서 Nav2 혼자 길을 내면 벽 모서리를 스치거나 엉뚱한 칸으로 돌았다 — 칸 그래프로 큰 길을 정하고 칸 안은 Nav2 에 맡긴다.
- 장애물: 가는 길의 박스 · 사람은 팔로 치우지 않는다. Nav2 costmap 장애물 층이 돌아간다 (`:1256`). 치우기는 스킬로만 남았다.
- 고개: 대상에 가는 중이면 1.5 m 안에서 joint1 · joint4 로 마커 (또는 눈으로 잡은 자리) 를 겨누고, 탐색 중이면 joint4 를 0.7 (수평) ~ 1.7 (발밑) 로 8 s 주기로 훑는다. 명령은 `arm_joint_command_mission` (mux 50) (`:1048-1112`).
- 눈으로 잡으면 멈춤: 대상에 가는 동안 손목 영상에서 그 물체를 잡아 0.6 m 안이거나 마커와 15 cm 넘게 다르면 Nav2 를 끊고 lock on 으로 넘긴다 (`:1078-1089`).
- 감시: 20 s 동안 5 cm 도 못 가면 → 앞이 칸 가장자리면 벽으로 보고 12 cm 물러남, 마커 없는 것이 막았으면 물러나 costmap 이 돌아가게, 라이다에 안 걸리는 낮은 것이면 20 cm 물러나 카메라로 본다 (각 1번) → 그래도 못 가면 실패. 30 cm 안에서 한 바퀴 넘게 돌면 실패. Nav2 controller 가 "… 초 동안 움직이지 못했다" 로 끝내면 (갇힘) 12 cm 물러나 2번 다시 (`:973-997`, `:1113-1191`).
- 들고 가는 중: 걸음마다 쥠 검사, 빈손이면 차체 위를 팔로 쳐내고 실패 (`:1211-1221`).
- bt_navigator 가 `Succeeded` 여도 `error_code` 가 있으면 실패로 본다 (`:1201-1208`).

## 3. 집기 (`pick`, `:1549-1961`)

```mermaid
flowchart TD
  S[대상 마커] --> A{몸 가까이 standoff+0.2 m 안<br/>· 벽 사이 없음 · 서 있음?}
  A -->|예| L
  A -->|아니오| B[설 자리로 칸 경로<br/>누운 것: 긴 축 뒤 0.4 m / 아니면 지금 쪽 + 재시도 각]
  B --> L[lock on: approach_to]
  L -->|멀다 · 벽 사이| B
  L --> W{윗면이 종류 최대보다 높음?}
  W -->|예| W1[누운 것으로 봄]
  W --> X{벽에 붙은 낮은 것? 물체→벽 12 cm 안}
  X -->|예| X1[팔로 물체 너머에 손끝 → 12 cm 끌어옴 → 다시 lock on]
  X --> R{누운 것 긴 축이 팔 방향과 20° 넘게 어긋남?}
  R -->|move| R1[긴 축 끝으로 몸을 옮겨 다시 lock on, 3번까지]
  R -->|push| R2[팔로 먼 끝을 밀어 세로로]
  R --> V{pick.vla.enabled}
  V -->|예| V1[VLA 3번 → 못 쥐면 fallback 이면 다시 lock on]
  V -->|아니오| C{planner = claude · 첫 시도}
  V1 --> C
  C -->|예| C1[AI 계획 → 검사 통과면 AI 관절로 쥠]
  C -->|아니오| G
  C1 -->|못 쥠| G[스크립트 집기]
  G --> K[carry 자세 · 쥠 확인]
  C1 -->|쥠| OK[성공]
  V1 -->|쥠| OK
  K -->|쥠| OK
```

### 3-1. 설 자리

- 누운 긴 것 (높이 < 8 cm, 길쭉함 ≥ 1.6): 긴 축 두 끝 중 가까운 쪽 뒤 0.4 m (`approach.standoff_m`) — 손목 회전이 없어 손가락은 늘 몸 옆 방향으로 닫히므로 몸이 긴 축을 보고 서야 폭을 쥔다.
- 그 밖: 지금 쪽에서 0.4 m 앞. 다시 집을 때마다 `approach.turns_rad` 각 + ±`jitter_rad` (씨앗 고정 난수) 로 같은 짓을 되풀이하지 않는다.
- 설 자리가 칸 밖이면 0 · ±45° · ±90° · 180° 로 돌려 찾는다 (`:1592-1614`).
- 몸 가까이 (0.6 m 안) 서 있는 것은 길을 내지 않고 lock on 이 천천히 붙는다 (`approach.close_backup`) — 발밑 물체에 Nav2 가 빙 돌아가는 길을 냈다 (`:1631-1652`).

### 3-2. lock on (`skills/approach.cpp:22-214`)

목표: 마커로 고른 물체를 **지금 영상으로 다시 찾아 붙들고** 몸 정면 `stand_x` 에 세운다. `stand_x` 는 VLA 로 집을 때 `pick.vla.start_m`, 아니면 `lockon.pick_x_m` (0.22 m).

- 팔은 주행 자세 (cruise) 그대로 두고 **joint1 만** 물체 쪽으로 (`Tracker.joint1_only`) — lock on 중 팔이 막 움직이면 영상이 흔들렸다. 명령은 `arm_servo/joint_target` (mux 40).
- 물체 자리는 odom 에 두고 검출 사이는 트랙 id + TF 로 이어 간다 (`skills/track.cpp`).
- 못 봤으면: 옆 · 뒤면 몸을 돌리고, 0.6 m 넘으면 그쪽으로 간다. 1.5 s 넘게 못 보고 마커가 지워졌으면 · 6 s 넘게 못 보면 실패 ("한 번도 못 봤다" → 헛것 세기).
- 봤으면: 0.6 m 넘게 멀거나 사이에 지도 벽이 있으면 실패 + `lock_far_` (부른 쪽이 그 자리로 칸 경로, 3번까지). 누운 것은 긴 축 관측을 평균해 몸이 긴 축 선을 따라가게 몬다. 45° 넘게 어긋나면 긴 축 끝으로 다시.
- 섰다: 본 지 0.5 s 안, 옆 오차 < 3 cm, 앞 오차 < 3 cm (막혔으면 < 12 cm). 이때 집는 자리 20 cm 안에서 본 종류를 세어 2장 넘으면 그 종류를 `eyed_category_` 로 — 넣을 통을 정한다.
- 시간: 12 s, 멀리서 다가가는 동안 · 서서 보는 동안은 세지 않음 (최대 40 s). 3 s 동안 안 가까워지면 10 cm 물러나 한 번 더.

### 3-3. 스크립트 집기 (`:1844-1960`)

- 서 있나: 깊이로 잰 윗면 (가운데 높이 × 2) > 8 cm 이고 길쭉하지 않으면 서 있다 (AI 계획이 선/누움을 줬으면 그것).
- 높이 · 손목: 서 있는 것은 윗면 4 cm 아래 (12 cm 까지) 를 손목 88° (위에서), 누운 것은 가운데 − 5 mm (0.8~3 cm) 를 60°.
- 순서: 손이 안 닿으면 몸을 앞뒤로 15 cm 까지 (`fit_reach`) → 집기 준비 자세 (joint1 은 물체 쪽, 그리퍼 열림) → 8 cm 위 → 그리퍼 사이 시야로 맞추기 (`pick.align`) → 내려가기 (IK 실패면 4 cm 물러나 한 번 더) → 누운 것인데 손끝이 1 cm 넘게 높게 멈췄으면 (손가락이 물체 위에 얹힘) 손목을 세워 옆으로 0 · ±1.5 · ±3 cm 비켜 다시 → 닫기 → 쥔 손목 각 그대로 8 cm 들기 → `carry` 자세 → 쥠 확인.

### 3-4. 쥠 확인 (`:1414-1456`, `:1963-1993`)

그리퍼 전류가 있으면 0.30 A 이상이면 쥠. 전류가 없으면 그리퍼가 −8 mm 보다 덜 닫혔으면 쥠, 끝까지 닫혔으면 (얇은 것일 수도) 집은 자리 12 cm 안 트랙이 3 s 안에 다시 보이면 빈손.

## 4. 넣기 (`deliver`, `:2040-2155`)

1. 그 종류의 `role=bin_approach` 마커와 `kind=bin` 구역을 찾는다. 없으면 실패.
2. `carry` 자세로 바꾸고 approach 마커로 칸 경로 (들고 가는 동안 걸음마다 쥠 검사).
3. 라이다 앞 점이 0.17 m (`deliver.bin_stop_m`) 가 될 때까지 3 cm/s 로 붙는다 (`cmd_vel_recycle`). 앞면을 0.25 m 안에서 못 찾으면 실패.
4. 놓기 직전 다시 쥠 검사. 손끝을 **지도 마커의 통 가운데** (몸 기준으로 바꿈), 높이 = 통 높이 + 6 cm 로 → 그리퍼를 열고 cruise 로 든다.
5. 놓은 손끝 (map) 이 통 구역 상자 + 1 cm 안이었으면 성공. 아니면 실패 ("통 밖에 놓았다"). 30 cm 물러난다.

통 앞에 비스듬히 들어가 칸막이에 걸리면 30 cm 물러나 한 번 더 하고, 그래도 못 넣으면 바닥 (몸 앞 0.24 m, 5 cm 높이) 에 내려놓고 넘긴다 — 공중에서 놓으면 굴러갔다 (`:1514-1532`).

## 5. 재시도 · 끝

- 넘길 때마다 그 마커의 지금 `seen` 을 적어 두고 (`skipped_`), 종류별 못 집은 횟수 `tries_` 를 올린다. "마커가 지워졌다" (거기 없었다) 는 세지 않는다. 6번 (`search.max_tries`) 이면 그 종류를 `paused_` 로 — 다음 탐색 점에 도착하면 다시 찾는다 (`:914-962`).
- "가는 길 몸 앞에 다른 물체" 로 미룬 것은 실패로 세지 않고 2번까지 그것부터 (`:916-921`).
- 탐색 점에 못 가면 다음 점으로. 경로를 다 돌았는데 남았으면 처음부터 한 번 더 (총 2바퀴) (`:948-967`).
- 세 종류를 다 넣고 쉬는 종류도 없으면 검출을 끄고 `robot_home` 으로 가 `stow` → `done` (`:900-912`).

## 스킬 목록

`engine/nodes/mission/skills/skills.cpp:16-36`. goal 은 문장 또는 `{"skill": 이름, …}`. 같은 자원 (카메라 빼고) 을 쓰는 스킬이 돌면 거부.

| 스킬 | 이름 | 자원 | 계속? | 하는 일 · 인자 | 코드 |
|---|---|---|---|---|---|
| `recycle` | 분리수거 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 셀마다: 팔로 둘러보다 형태 마커가 생기면 바로 → 다가가기 → (어긋나면 정렬) → 종류 확인 → 줍기 → 넣기. 종류마다 하나, 집기는 5 번까지, 쥔 채로는 다음으로 안 간다 | `skills/recycle.cpp` |
| `home` | 처음 위치로 | 팔 · 바퀴 · 그리퍼 | | 하던 것을 멈추고 `robot_home` → stow | `:772-786` |
| `pick` | 줍기 (MoveIt 로 집는다) | 팔 · 그리퍼 | | `{target, class?}` 형태 마커 (깊이) 를 손 위에서 손끝 아래로 맞추고 (`align_between_fingers`) 내려가 쥔다 — 누운 것은 높이 30 %, 누운 페트는 중심 + 3 cm, 손가락이 얹히면 옆으로 비켜 다시. 쥔 뒤 느리게 들어 들고 가는 자세 | `skills/pick.cpp` |
| `place` | 넣기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | `{category?}` 쥔 것을 그 회수통에 (`deliver`) | `skills/grip.cpp` |
| `approach` | 다가가기 (형태 마커 앞에 쥘 방향으로 선다) | 팔 · 바퀴 · 카메라 | | `{target}` nav_cell 로 설 자리 (누운 것은 긴 축 방향) → 깊이로 다시 재며 미세 접근 5 번 (돌고 · 가고 · 방향, 뒤쪽이면 후진). 정면 (옆 6 cm · 앞 12~32 cm) 에 못 서면 실패 | `skills/approach.cpp` |
| `classify` | 종류 확인 (검출기에 10번 물어 투표) | 팔 · 카메라 | | `{target, n}` 물체를 색 화면에 넣고 (`look_at`) 거리 · 좌우를 바꿔 가며 YOLO 결과를 센다 — 한 종류만 3 표면 바로 끝. 형태 마커에 `class` 로 적는다 | `skills/classify.cpp` |
| `nudge` | 정렬 (팔로 당기기 · 밀기) | 팔 · 그리퍼 | | `{target, mode?}` 벽 가까이면 끌어오고, 긴 축이 어긋나면 먼 끝을 밀고, `mode: stir` 면 휘젓는다 — 건드린 뒤 형태 마커를 새로 잰다 (`object_detector/shape_reset`) | `skills/nudge.cpp` |
| `track` | 트래킹 | 팔 · 그리퍼 · 카메라 | 예 | 팔 네 관절 화면 서보로 물체를 손가락 사이 + 에 | `skills/track.cpp` |
| `drive_track` | 주행 트래킹 | 카메라 | 예 | 주행 자세 그대로 joint1 만 돌려 물체를 + 에 (이동과 같이 돈다) | `skills/drive_track.cpp` |
| `goto` | 이동 | 팔 · 바퀴 · 그리퍼 | | `{x, y, yaw?}` 또는 `{marker}` — 미션과 같은 `drive()` | `skills/goto.cpp` |
| `look_around` | 둘러보기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 팔 세 높이로 joint1 을 끝에서 끝까지, 못 본 쪽 있으면 몸 반 바퀴. 결과 = 새 마커 | `skills/look_around.cpp` |
| `clear` | 치우기 | 팔 · 바퀴 · 그리퍼 · 카메라 | | 몸 앞 0.6 m 안 막은 것에 붙어 깊이로 재고 팔로 옆으로 쓸기 | `skills/clear.cpp` |
| `pose` | 자세 | 팔 · 그리퍼 | | `{name}` — `manipulator.json` 자세 (stow · cruise · carry · home · pick_lying_ready · pick_standing_ready) | `skills/pose.cpp` |
| `action` | 행동 | 팔 · 그리퍼 | | `{name}` — `manipulator.json` actions (push/pull/knock_…) 자세 차례 | `skills/action.cpp` |
| `detect` | 오브젝트 정보 감지 (YOLO · 종류와 자리) | 카메라 | 예 | 검출기로 종류·자리를 알아 `item_*`·`box_*` 마커 · 1 s 마다 확정 트랙 목록 | `mission_manager.cpp:535-581` |
| `shape_detect` | 오브젝트 형태 감지 (깊이 · 보이는 대로 3D 마킹) | 없음 | 예 | 깊이만으로 바닥 위 덩어리의 3D 상자를 `shape_*` 마커로 (검출기 서버 안 씀, `object_detector/set_shape_watch`) | `mission_manager.cpp` · `object_detector.cpp shape_loop` |
| `shape_scan` | 오브젝트 형태 스캔 (팔로 훑어 형태 확정) | 팔 · 카메라 | 아니오 | 형태 마커 (`shape_*`) 마다 팔을 겨눠 세 높이 × 좌우 다섯 각도로 훑으며 깊이를 누적, 끝나면 주행 자세 (형태 감지를 알아서 켠다) | `skills/shape_scan.cpp` |
| `grip_check` | 잡기 확인 | 없음 | 예 | 1 s 마다 잡음 / 빈손 / 모름 + 그리퍼 mm + 쥔 종류 | `skills/grip.cpp` |
| `remember` | 기억 | 없음 | | `{name, x?, y?, yaw?, category?, forget?}` 기억 마커 넣기 · 지우기 | `mission_manager.cpp:583-633` |

`줍기 (VLA)` · `줍기 (Claude)` 같은 viz 버튼은 `pick` 에 `"vla": true` · `"planner": "claude"` 인자를 붙인 것이다 (`mission_manager.cpp:741-751`).

## 주요 파라미터

`artifacts/configs/policy/mission/default.yaml` (설명 · 범위는 `schema.yaml`, 코드 기본값은 `engine/nodes/mission/mission_policy.hpp`).

| 값 | 기본 | 뜻 |
|---|---|---|
| `search.see_range_m` | 1.2 | 지금 영상에서 이 안의 찾는 종류를 바로 대상으로 |
| `search.max_tries` | 6 | 한 종류를 이만큼 못 집으면 이 탐색 점에서 쉼 |
| `search.known_first_m` | 100 | 이 안의 찍힌 마커를 탐색보다 먼저 |
| `search.ghost_min_count` | 3 | 못 본 채 놓친 횟수 → 헛것 |
| `head.search_sweep_period_s` | 8 | 탐색 고개 훑기 주기 |
| `drive.stall_s` / `stall_move_m` | 20 / 0.05 | 제자리 감시 |
| `drive.spin_limit_deg` / `spin_radius_m` | 360 / 0.30 | 제자리 돌기 감시 |
| `approach.standoff_m` | 0.40 | 설 자리 거리 |
| `approach.turns_rad` | [0, 0.35, -0.35, 0] | 다시 집을 때 다가가는 방향 |
| `lockon.pick_x_m` | 0.22 | 스크립트 집기 설 거리 (몸 앞 끝에서 15 cm) |
| `lockon.deadline_s` / `deadline_max_s` | 12 / 40 | lock on 시간 |
| `pick.grip_open` / `grip_closed` | 0.0175 / -0.010 | 그리퍼 (m). 19 mm 는 끝에 걸려 과부하 |
| `pick.hold_current_a` | 0.30 | 쥠 전류 |
| `pick.realign_mode` | move | 누운 것 어긋남: 몸을 옮김 (push = 팔로 밈) |
| `pick.vla.enabled` / `attempts` / `fallback` | false / 3 / true | VLA 집기 |
| `pick.vla.execute_steps` / `hz` / `timeout_s` | 2 / 10 / 40 | VLA 다시 묻는 간격 · 주기 · 한도 |
| `pick.vla.start_m` | 0.15 | VLA 에 넘길 때 물체 거리 (`vla.yaml` 0.55) |
| `pick.vla.url` | `http://pa200.local:8766/act` | VLA 서버 (model.json `vla.url` 이 있으면 그것) |
| `pick.planner.mode` / `url` / `timeout_s` | script / `http://10.42.0.31:8769/opencode-go/vla` / 300 | AI 계획 |
| `pick.planner.max_turn_deg` / `max_forward_m` | 15 / 0.06 | AI 몸 조정 한도 |
| `deliver.bin_stop_m` / `inside_margin_m` / `backoff_m` | 0.17 / 0.01 / 0.30 | 넣기 |

다른 설정 파일: 팔 자세 `artifacts/configs/poses/manipulator.json`, 모델 · 서버 선택 `artifacts/configs/ml/model.json`, 조준 · VLA 관절 offset `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json`, 검출 거르기 · 그리퍼 마스크 `artifacts/configs/detector/`.

[이전: AI 서버와의 경계](03-ai-responsibilities.md) · [다음: 통신 · 취소](05-communication-and-cancel.md)
