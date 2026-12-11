# 미션 명세 — 재활용품 분리수거 (지금 코드 기준)

> 이 문서는 **소스 코드에서 확인한 것만** 적는다. 코드가 바뀌면 이 문서도 같이 고친다.
> 구조·노드 설명: [software-architecture/README.md](software-architecture/README.md)

## 1. 목표 (한 문장)

로봇이 폐쇄형 미로 경기장을 돌며 **캔 · 페트 · 종이를 종류마다 하나씩** 찾아 집고, 그 종류의 회수통에 넣은 뒤 처음 자리로 돌아온다.

- "종류마다 하나": 한 종류를 넣으면 그 종류는 더 찾지 않는다. 세 종류를 다 넣으면 끝 (`engine/nodes/mission/mission_manager.cpp:829`, `:897-911`).
- 로봇: TurtleBot3 Waffle Pi + OpenMANIPULATOR-X (팔 4축 + 그리퍼) + 손목 RealSense D435 (색 · 깊이). 미션 판단에 쓰는 카메라는 **손목 RealSense 뿐**이다 (`mission_manager.cpp:330` — `camera == "realsense"` 만 받는다).

## 2. 경기장과 지도 마커

경기장은 지도 하나 (`artifacts/maps/recycling_facility/markers.yaml`, 지금 고른 지도는 `artifacts/maps/map.json`) 와 그 위의 마커로 정해진다. 로봇은 **회수통을 카메라로 찾지 않는다** — 회수통 자리는 지도 마커로 안다.

| 마커 | 뜻 | 미션이 쓰는 곳 |
|---|---|---|
| 구역 `kind: cell` (9개) | 미로의 칸 | 칸 사이 길 계획 (`engine/nodes/nav/nav_cell_planner.cpp`) |
| 구역 `kind: gate` (10개) | 칸과 칸을 잇는 통로 | 길 계획 경유점 |
| `search_1` … `search_13` (`kind: search`) | 탐색 경로 (번호 순) | `search_route()` (`mission_manager.cpp:60-73`) |
| 구역 `kind: bin` + `category` (can · pet · paper) | 회수통 상자 (자리 · 크기 · 높이) | 넣을 자리 · "통 안에 놓았나" 판정 (`mission_manager.cpp:2052-2057`, `:2140-2151`) |
| `bin_30/31/32_approach` (`role: bin_approach`, `category`) | 회수통 앞 설 자리 | 넣으러 갈 목표 (`mission_manager.cpp:2048-2051`) |
| `robot_home` (`role: start`) | 출발 · 귀환 자리 | 끝나면 돌아온다 (`mission_manager.cpp:905`, `:774-778`) |

검출한 물품 · 박스는 `object_detector` 가 **휘발성 마커** (`item_<종류>_<번호>`, `box_<번호>`, `owner=object_detector`, `kind=dynamic`) 로 지도에 바로 올린다 (`engine/nodes/detect/object_detector.hpp:30-32`). 미션은 이 마커를 보고 대상을 고른다.

## 3. 명령

명령은 action `recycle` 의 goal 글 하나다. 문장 또는 JSON 스킬 (`mission_manager.cpp:34-57`).

| 명령 | 하는 일 |
|---|---|
| `분리수거해` (또는 `recycle`) | 이 문서의 미션 전체 |
| `중지하고 처음위치로` (`처음`+`위치/자리`, `원위치`, `복귀`, `home`) | 하던 것을 멈추고 `robot_home` 으로 간 뒤 팔을 접는다 |
| `{"skill": 이름, …}` | 스킬 하나만 (줍기 · 넣기 · 이동 · 자세 …) — [04 문서](software-architecture/04-sorting-mission.md#스킬-목록) |
| service `recycle/stop` | 모든 스킬 중지 (그 자리에 선다) |

명령 문장에 붙일 수 있는 인자 (`mission_manager.cpp:697-751`):

- `policy=이름` — 정책 파일 `artifacts/configs/policy/mission/<이름>.yaml` (없으면 환경 변수 `SRF_MISSION_POLICY`, 기본 `default`)
- `vla=on|off` — 쥐는 것을 VLA 서버에 맡길지
- `planner=claude|script` — 쥐기 전에 AI 서버에 쥘 곳을 물을지
- `fallback=on|off` — VLA 로 못 쥐면 스크립트 집기로 넘어갈지

## 4. 미션 흐름

```mermaid
flowchart TD
  S[분리수거해] --> W[검출 켜기 · 2 s 기다림 · 팔 주행 자세 cruise]
  W --> K{지도에 찾는 종류 마커가 있나}
  K -->|있다| C[대상 이동: 그 마커 앞으로 칸 경로]
  K -->|없다| R[탐색: 다음 search_N 으로 가며 고개를 위아래로 훑는다]
  R -->|가는 길에 찾는 종류가 보임| C
  R -->|도착| N{탐색 점을 다 돌았나}
  N -->|아니오| K
  N -->|예, 남은 종류 있음, 첫 바퀴| R
  N -->|예, 두 바퀴| D1[done: 넣은 개수 보고]
  C --> L[lock on: 손목 카메라로 붙들고 바퀴로 다가가 몸 앞에 선다]
  L --> P[집기: VLA / AI 계획 / 스크립트]
  P -->|못 쥠| F[넘김 · 실패 횟수 +1] --> K
  P -->|쥠| B[회수통 approach 로 칸 경로 → 라이다로 통 앞 17 cm 까지 → 통 위에서 놓기]
  B -->|통 밖 · 못 넣음| F
  B -->|통 안| X{세 종류 다 넣었나}
  X -->|아니오| K
  X -->|예| H[robot_home 으로 → 팔 접기 → done]
```

단계 이름은 `recycle/status` 의 `phase` 로 나간다 (`mission_manager.cpp:2835-2845`): `탐색` → `대상 이동` → `lockon 접근` → `pick` → `picked` → `bin 이동` → `bin 접근` → `place` → `귀환`. 단계가 바뀔 때 부저 소리도 낸다 (`buzzer/play`).

### 왜 이렇게 했나

- **마커가 있으면 탐색보다 먼저 간다** (`search.known_first_m` 기본 100 m = 지도 전체): 이미 본 물체로 바로 가는 것이 가장 짧다. 탐색 경로는 아직 아무것도 못 봤을 때만 돈다 (`mission_manager.cpp:848-870`).
- **가는 길에 계속 본다**: 탐색 점에 서서 둘러보지 않는다. 주행 중 고개 (joint4) 를 수평 ~ 발밑으로 8 s 에 한 번 훑고, 물체가 있던 칸은 천천히 본다 (공간 관심 지도, `mission_manager.cpp:1092-1106`, `:2776-2813`).
- **멀리서는 지도 마커, 가까이서는 눈**: 마커는 검출이 쌓인 평균 자리라 멀리서 길을 내기에 좋고, 쥐기 직전에는 지금 영상으로 다시 재야 정확하다 (lock on).
- **회수통은 지도로**: 회수통 자리는 바뀌지 않는다. 카메라로 다시 찾을 필요가 없다.

## 5. 성공 · 실패 · 넘김

| 판정 | 기준 (코드) |
|---|---|
| 쥠 | 그리퍼 전류 ≥ `pick.hold_current_a` (0.30 A). 전류 값이 없으면 그리퍼가 끝까지 안 닫혔으면 쥔 것, 끝까지 닫혔으면 집은 자리를 다시 봐서 물체가 아직 있으면 빈손 (`mission_manager.cpp:1414-1456`, `:1963-1993`) |
| 넣음 (성공 1개) | 놓을 때 손끝 (map) 이 회수통 구역 상자 + 1 cm 안 (`deliver.inside_margin_m`) (`mission_manager.cpp:2140-2151`) |
| 들고 가다 떨어뜨림 | 주행 중 매 걸음 쥠 검사 → 빈손이면 차체 위를 팔로 쳐내고 실패로 돌린다 (`mission_manager.cpp:1211-1221`) |
| 미션 `done` | 세 종류를 다 넣고 귀환, 또는 탐색 경로를 두 바퀴 돌고 끝 (넣은 개수 보고) |
| 미션 `failed` | 탐색 경로 마커가 없다, 탐색 점 전부를 잇달아 못 갔다, 팔 자세가 없다 등 |
| 미션 `stopped` | `recycle/stop` · 새 명령 · action 취소 |

**보류 판단은 따로 없다.** 미션은 모르는 것을 "보류" 상태로 멈추지 않고, 그 대상만 넘기고 다른 대상을 찾는다:

- 눈으로 한 번도 못 본 채 놓친 자리가 같은 종류로 3번 (`search.ghost_min_count`) 이면 그 둘레 마커는 헛것으로 보고 넘긴다 (`mission_manager.cpp:933-937`, `:1458-1474`).
- 넘긴 마커는 그 뒤 5번 더 검출되면 다시 고른다 (`mission_manager.cpp:252`).
- 마커 종류와 가까이서 본 종류가 다르면 (집는 자리 20 cm 안에서 2장 넘게) 본 종류의 통에 넣는다 (`skills/approach.cpp:154-161`, `mission_manager.cpp:1500-1505`).

## 6. 재시도

| 무엇 | 어떻게 | 근거 |
|---|---|---|
| 같은 종류를 못 집음 | 다가가는 방향을 바꾼다 (`approach.turns_rad` 0 · +20° · -20° · 0, ±`jitter_rad`), 누운 것은 쥐는 높이를 8 mm 엇갈림. 6번 (`search.max_tries`) 못 집으면 그 종류는 이 탐색 점에서 쉬고 다음 탐색 점에서 다시 | `mission_manager.cpp:1563-1591`, `:939-942`, `:959-962` |
| VLA 집기 | 3번 (`pick.vla.attempts`), 그래도 못 쥐면 `pick.vla.fallback` 이면 스크립트 집기 | `mission_manager.cpp:1786-1806` |
| 회수통에 못 넣음 | 30 cm 물러나 한 번 더. 그래도 못 넣으면 바닥에 내려놓고 넘긴다 | `mission_manager.cpp:1514-1532` |
| 길에 갇힘 | Nav2 가 "움직이지 못했다" 로 끝내면 12 cm 물러나 길을 다시 (2번, `drive.stuck_retries`). 20 s 동안 5 cm 도 못 가거나 30 cm 안에서 한 바퀴 넘게 돌면 그 목표 포기 | `mission_manager.cpp:973-997`, `:1121-1191` |
| 탐색 점에 못 감 | 다음 탐색 점으로. 전부 잇달아 못 가면 실패 | `mission_manager.cpp:948-955` |
| lock on 이 멀다 | 그 물체 앞까지 칸 경로로 다시 (3번까지) | `mission_manager.cpp:1656-1662` |

## 7. 정책 (숫자는 코드 밖)

판단 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기는 YAML 정책에 있다. **분리수거 명령마다 다시 읽으므로** 빌드 없이 파일만 고치면 된다 (`engine/nodes/mission/mission_policy.hpp:3-9`).

- `artifacts/configs/policy/mission/schema.yaml` — 항목 · 형 · 기본값 · 범위
- `default.yaml` — 모든 값 · `vla.yaml` (extends default, VLA 집기 켬) · `vla-local.yaml` (extends vla, 서버 127.0.0.1)
- 집기 방식은 viz VLA 패널에서 고른 `artifacts/configs/ml/model.json` 의 `planner.mode` (script · vla · claude) 가 정책 위에, 명령 인자가 그 위에 온다 (`mission_manager.cpp:734-751`)

주요 값은 [04 문서](software-architecture/04-sorting-mission.md#주요-파라미터) 에 있다.

## 8. 시뮬레이터와 시험

- 시뮬레이터는 같은 엔진 · 같은 미션 노드를 쓴다. 검출기는 시뮬레이터에서 실기처럼 늦게 · 덜 · 헷갈리게 만들 수 있다 (`object_detector.cpp:429-444`, `min_latency` · `item_drop_rate` · `item_flip_rate`).
- 단위 시험: `./run-tests.sh` — 목록은 [06 문서](software-architecture/06-safety-and-testing.md#시험).
