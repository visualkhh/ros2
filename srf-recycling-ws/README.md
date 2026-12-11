# srf-recycling-ws — 재활용품 분리수거

SRF 로 만든 프로젝트 3 미션 워크스페이스. 로봇이 **폐쇄형 미로(2.4 × 2.0 m)** 를 돌며 바닥의 캔·페트병·종이팩을 찾아 집고,
동쪽 벽 앞 **종류별 회수통 3개**에 넣은 뒤 출발 자리로 돌아온다. 길을 막은 골판지 상자는 피해 가고, 로봇 몸이 상자·벽에 닿으면 감점이다.

- 로봇: ROBOTIS TurtleBot3 Manipulation (Waffle Pi + OpenMANIPULATOR-X) + **손목 RealSense D435** — [`engine/description/turtlebot3_manipulation_description`](engine/description/turtlebot3_manipulation_description/README.md)
  (차체 정면 Pi 카메라는 URDF 에 자리만 있고, 지금 엔진·시뮬레이터에는 드라이버·토픽이 없다)
- 새 장비 설정 (빌드 · venv · 모델 · AI 서버 · pak 배포): [documents/setup.md](documents/setup.md)
- 문서 목차: [documents/README.md](documents/README.md) — 미션 흐름 [mission.md](documents/mission.md) · 구조 [architecture.md](documents/architecture.md) · 엔진 [engine.md](documents/engine.md) · 발제 [brief.md](documents/brief.md)

![미로 전경](documents/images/overview.png)

## 한눈에 — 무엇이 어디서 도나

| 부분 | 폴더 | 하는 일 |
|---|---|---|
| 엔진 (로봇 프로그램) | `engine/` | 센서·바퀴·팔 드라이버, SLAM·Nav2·MoveIt, 미션 노드(`mission_manager`), 검출 노드(`object_detector`), VLA 집기(`vla_pilot`) |
| 시뮬레이터 | `simulator/` | 같은 엔진에 MuJoCo 물리 미로·가짜 센서를 꽂아 돌린다 (실기와 같은 코드 경로) |
| 웹 Viz | `viz/web/` | 브라우저 :8080 — 카메라·지도·미션 명령·마커 편집·팔 조작 ([viz/web/README.md](viz/web/README.md)) |
| AI 서버 (PC) | `tools/`, `ml/` | 검출 :8768 · VLA :8766 · AI API 게이트웨이 :8769 — 로봇은 HTTP 로 부른다 ([ml/README.md](ml/README.md)) |
| 데이터 | `data-maker/`, `simulator/tools/` | 실기 사진 모으기 · 라벨링 · 시뮬레이터 자동 정답 데이터 · VLA 시범 기록 |
| 펌웨어 | `firmware/opencr/` | OpenCR (바퀴·팔·그리퍼 Dynamixel, IMU) ([README](firmware/opencr/README.md)) |
| 지도·설정 | `artifacts/maps/`, `artifacts/configs/` | 지도 + 마커, 미션 정책·팔 자세·모델 선택·검출 거르기 |

로봇 스택·하드웨어 스텁·펌웨어·웹 Viz 의 뼈대는 `srf-default-ws` 에서 가져와 이 프로젝트에서 따로 관리한다. 프레임워크 자체는 상위의 `srf` 서브모듈이다.

## 빠르게 돌려 보기

```bash
./build.sh                       # 맥: build-mac/, 리눅스: build/  (대상: all robot simulator tests viz-web data-maker tools)
./run-tests.sh                   # srf + 이 워크스페이스 단위 시험
./run-simulator-vizweb-ai.sh     # 검출 서버(:8768) + 시뮬레이터 + 웹 Viz → http://localhost:8080/  → '분리수거' 패널에서 "분리수거해"
./stop-simulator-vizweb-ai.sh
```

## 미션 — 지금 코드가 하는 것

자세한 흐름·재시도·판정은 [documents/mission.md](documents/mission.md), 단계별 구조는 [documents/software-architecture/](documents/software-architecture/README.md).

1. 명령 ("분리수거해") 을 받으면 캔·페트·종이 셋을 찾는다. 명령은 단어 규칙으로 읽는다 (LLM 없음).
2. 지도에 찾는 종류의 물체 마커가 있으면 그리로, 없으면 탐색 점 `search_1..13` 을 차례로 돌며 손목 카메라로 훑는다 (칸 `cell_*` · 통로 `gate_*` 로 길을 짠다).
3. 물체를 보면 **lock on** 으로 보면서 다가가 → 집기 (기본: 스크립트, 선택: VLA 가 쥐는 순간만) → 그리퍼 전류로 쥠 확인.
4. 그 종류 회수통 앞 자리(`bin_3x_approach` 마커)로 가서 라이다로 붙어 넣는다. 회수통 위치는 **지도 마커로 안다** (인식하지 않는다).
5. 세 종류를 다 넣으면 `robot_home` 으로 돌아와 팔을 접는다.

명령: `분리수거해` · `중지` · `중지하고 처음위치로` (웹 Viz 분리수거 패널). 정책(속도·거리·VLA 켜기 등)은 `artifacts/configs/policy/mission/*.yaml` 에서 고르고 명령마다 다시 읽는다.

## 시뮬레이터 — 프로젝트 3 미로

```bash
./run-simulator.sh                                     # 시드 42, 물품 캔·페트·종이 하나씩, 상자 1~3개
./run-simulator.sh --seed 7 --scene multi --target can --items 4 --obstacles 2
./run-simulator-vizweb.sh                              # 시뮬레이터 + 웹 Viz (:8080)
```

배치 (`simulator/world/recycling_world.hpp` 의 `RecyclingLayout`, 원점 = 테이프 바깥선 왼쪽 아래):

| 것 | 내용 |
|---|---|
| 벽 | 바깥 12장 (높이 0.30 m — 실물 판 높이를 재면 바꾼다) + 안쪽 칸막이 I1 (x 1.575, 남쪽에서 0.455 까지) · I2 (x 0.82, 북쪽에서 1.55 까지), 기둥 14개 |
| 출발 | 출발 구역 (0.10, 0.10)–(0.75, 0.90), 로봇 (0.55, 0.55) 에서 +X 를 본다 |
| 회수통 | x 2.20 에 캔 y 0.5 · 페트 1.0 · 종이 1.5. 실측 안쪽 189 × 239 mm, 높이 160 mm, 입구 턱 25 mm. 안쪽 뒷벽 AprilTag 30 · 31 · 32 |
| 물품 | 콜라 250ml 캔 · 몬스터볼 소다 220ml 페트 (라벨 없는 것·남은 음료) · 초코/말차 에몽 190ml 종이팩. 각각 25 % 찌그러짐, 절반은 누움 (`--lying-ratio`), 무른 몸(MuJoCo flex) |
| 장애물 | 골판지 상자 20.5 × 7 × 20.5 cm, 150 g — 밀리고 넘어진다. `--obstacles N` (기본: 시드로 1~3) |

![회수통](documents/images/bins.png)

장면 (`--scene`, `--target`, `--items`, `--seed` — 같은 시드면 같은 배치):

| 장면 | 만드는 것 |
|---|---|
| `normal` | 대상 지정이 있으면 대상 하나 + 다른 종류, 없으면 캔·페트·종이 하나씩 (4개째부터 무작위) |
| `multi` | 같은 종류 둘 + 나머지 |
| `ambiguous` | 대상이 아닌 종류만 (불확실 물품은 없앴다 — 사실상 `absent` 와 비슷) |
| `absent` | 대상 종류가 없다 (지정이 없으면 미로가 빈다) |

| normal | multi | ambiguous | absent |
|---|---|---|---|
| ![](documents/images/camera_normal.png) | ![](documents/images/camera_multi.png) | ![](documents/images/camera_ambiguous.png) | ![](documents/images/camera_absent.png) |

(위는 `--target can`, 출발 자리 손목 카메라)

물리·센서:
- **MuJoCo** (스텝 2 ms): 쥐기·밀기·넘어짐이 접촉·마찰로 정해진다. 로봇은 URDF 에서 바로 만든다.
- 라이다 360 빔 10 Hz (0.12~3.5 m), IMU·엔코더·바퀴 미끄럼 노이즈, D435 color 640×360 69° · depth σ 5 mm. `--no-noise` 로 다 끈다.
- 검출 흉내: 늦춤 0.55 s · 버림 30 % · 바꿈 8 % (`SRF_SIM_DETECT_LATENCY/DROP/FLIP`).
- 감점: 팔 끝·그리퍼·카메라가 아닌 로봇 몸이 상자·벽에 새로 닿을 때마다 센다.

주요 옵션 (`simulator/main.cpp`): `--seed` `--scene` `--target` `--items` `--lying-ratio` `--obstacles` `--bin-capacity` `--camera WxH` `--no-noise`
`--map NAME` `--no-map` `--slam` `--speed X` (0 = 일시정지) `--headless` `--screenshot PATH` `--duration SEC` `--port` (기본 9000).
`--distractors` `--people` `--forklifts` `--arm` 은 받기만 하고 효과가 없다.

진실값·시험 도구:
- 토픽 `recycling/truth` (String JSON, 250 ms): 물품마다 종류·자리·누움·상태(`work_area` `floor` `held` `on_robot` `bin`)·맞는 통인지 + 로봇·상자·감점 합계.
- 서비스 `recycling/reset` (`{"seed":7,"scene":"multi","target":"can","items":3,"obstacles":2,"robot_home":true}`), `sim/edit` (물품·상자 옮기기·넘어뜨리기·더하기 — 창에서 Ctrl+드래그와 같다).
- `SIM_DEBUG_GRASP=1` 이면 1 s 마다 `[truth]` 로그. 미션 시험 `simulator/tools/recycle_trial.py mission|pick|deliver`, 분석 `simulator/tools/trial_report.py`.
- 헤드리스 그림: `build-mac/srf_recycling_ws_snapshot --seed 7 --scene multi --target can --out DIR` → color·depth·overview·cell·closeup·side·front·truth.json.

## 지도 · 마커

시뮬레이터·실기 모두 켤 때 `--map` > `artifacts/maps/map.json` (마지막 지도) > `recycling_facility` 순으로 지도를 고른다.
`recycling_facility` 는 시뮬레이터 배치를 5 cm 로 그린 **진실 지도** (연습용), 실물은 SLAM 으로 만든다. 자세히: [artifacts/maps/README.md](artifacts/maps/README.md)

| 마커·구역 | 뜻 |
|---|---|
| `robot_home` | 출발·귀환 자리 |
| `search_1..13` | 탐색 순서 |
| `bin_30/31/32` · `bin_3x_approach` | 회수통 자리 · 넣으러 갈 때 서는 자리 |
| `cell_1..9` · `gate_1..10` | 3×3 칸과 칸 사이 통로 — 칸 단위 길 찾기 (`nav_cell_planner`), 검출 "벽 너머" 거르기 |

웹 Viz "미션-마커" 탭에서 고치고 저장한다 (`map_catalog/save_map`).

## AI 서버

로봇(Pi)은 모델을 돌리지 않고 PC 의 서버를 HTTP 로 부른다. 자세히: [ml/README.md](ml/README.md), 주소: [documents/network.md](documents/network.md)

| 서버 | 포트 | 엔진에서 부르는 곳 | 켜기 / 끄기 |
|---|---|---|---|
| 검출 (YOLO-OBB 기본) | 8768 `POST /detect/<모델>` | `object_detector` | `./run-ai-servers.sh` (= `run-detect-server.sh`) / `./stop-detect-server.sh` |
| VLA (SmolVLA) | 8766 `POST /act/<run>/<step>` | `vla_pilot` (정책에서 켰을 때만) | `./run-vla-server.sh [run/step]` / `./stop-vla-server.sh` |
| AI API 게이트웨이 (cloude) | 8769 `POST /<provider>/vla` | `mission_manager` (`planner.mode=claude`) | `tools/run-cloude.sh` / `tools/stop-cloude.sh` ([README](tools/cloude/README.md)) |
| VLM · LLM | 8766 · 8767 | **부르는 곳 없음** (스크립트만 남아 있다) | `run-vlm-server.sh` · `run-llm-server.sh` |

- VLA 와 VLM 이 같은 8766 이라 한 PC 에서 같이 켤 수 없다.
- 쓸 모델은 `artifacts/configs/ml/model.json` (웹 Viz Object Detector · VLA 패널에서 바꾸면 노드가 고쳐 쓴다).
- `./status-ai-servers.sh` (기본 검출만), `./stop-ai-servers.sh` (cloude 는 끄지 않는다).

## 실기

```bash
./tools/cross/ship-pak.sh        # PC 에서 arm64 크로스 빌드 → pak 으로 배포 (build-pi.sh + deploy-pi.sh)
# pak 에서
~/srf-robot/srf-recycling-ws/run.sh     # srf_recycling_ws_real, 마지막 지도·위치에서 시작
./stop.sh
./run-viz-web.sh                 # PC 에서 웹 Viz 를 pak.local:9000 에 붙인다
```

옵션·노드·토픽: [documents/engine.md](documents/engine.md). 데이터 수집: [data-maker/README.md](data-maker/README.md) (실기 사진 · 라벨러 http://127.0.0.1:7860/).

## 실행·정지 스크립트 (워크스페이스 루트)

| 하는 일 | 실행 | 정지 |
|---|---|---|
| 시뮬레이터 (Qt 창) | `./run-simulator.sh` | `./stop-simulator.sh` |
| 시뮬레이터 + 웹 Viz | `./run-simulator-vizweb.sh` | `./stop-simulator.sh` |
| 검출 서버 + 시뮬레이터 + 웹 Viz | `./run-simulator-vizweb-ai.sh` | `./stop-simulator-vizweb-ai.sh` |
| 웹 Viz (실기에 붙기) | `./run-viz-web.sh` | `./stop-viz-web.sh` |
| AI 서버 | 위 표 | `./stop-ai-servers.sh` |
| 실기 (pak) | `run.sh` | `./stop.sh` |
