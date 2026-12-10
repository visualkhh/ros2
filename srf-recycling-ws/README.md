# srf-recycling-ws — 재활용품 분리수거

SRF로 만드는 미션 워크스페이스. 로봇이 작업 영역의 캔·페트병·종이를 인식하고 집어서 종류별 분리수거함으로 옮긴다.

- **새 장비 설정 (빌드 · venv · 모델 · AI 서버 · pak 배포): [documents/setup.md](documents/setup.md)**
- 미션 명세서(초안): [documents/mission.md](documents/mission.md)
- 프로젝트 3 발제 정리: [documents/brief.md](documents/brief.md)
- 로봇: ROBOTIS TurtleBot3 Manipulation(Waffle Pi + OpenMANIPULATOR-X) + 손목 RealSense D435 + 차체 정면 Pi Camera V2 (IMX219) — [`engine/description/turtlebot3_manipulation_description`](engine/description/turtlebot3_manipulation_description/README.md) (`waffle-mpx-lyrical`의 xacro·메시를 그대로, xacro로 펼친 URDF)

로봇 스택(`engine/`), 하드웨어 스텁(`simulator/hardwares/`), OpenCR 펌웨어(`firmware/`), 웹 Viz(`viz/web/`)는 `srf-default-ws`에서 복사해 시작했다 (이 프로젝트에서 따로 관리).

## 시뮬레이터 — 재활용 선별장

![선별장 전경](documents/images/overview.png)

```bash
./run-simulator.sh                                   # 정상 장면, 시드 42
./run-simulator.sh --seed 7 --scene multi --target can --items 5 --distractors 2
./run-simulator.sh --people 0 --forklifts 0          # 사람·지게차 없이
./run-simulator-vizweb.sh                            # 시뮬레이터 + 웹 Viz (http://localhost:8080/)
./run-simulator-vizweb-ai.sh                         # 시뮬레이터 + 웹 Viz + LLM/VLM/VLA 서버
```

24 × 14 m 실내 선별장 (공통 맵 추첨 전 임시 배치 — `RecyclingLayout`, `simulator/world/facility.cpp`):

| 구역 | 들어 있는 것 |
|---|---|
| 로봇 분리수거 셀 (x 1~9, y 1~6.8) | 에폭시 바닥·위험 테이프 경계, **작업 매트**(3.6~4.4, 3.5~4.3) 위 미션 물품, **수거 바구니** 캔(빨강)·페트(파랑)·종이(초록) x 7.6, 칸막이와 표지판, 볼라드, 작업대. 로봇 시작 (2.2, 3.9) |
| 보행자 통로 · 지게차 통로 | 초록 통로(화살표·글씨), 노란 경계선, 기둥(위험 띠·소화기) |
| 하역장 | 셔터 2개, 혼합 재활용품 마대, 팔레트·박스 더미 |
| 선별 컨베이어 | **움직이는 벨트**와 흘러가는 물품, 투입 호퍼, 작업자 3명(집는 동작), 낙하 수레 |
| 압축 베일 적재장 · 압축기 | 골판지·페트·캔 베일 더미, 압축기와 조작반 |
| 대형 수거함 구역 · 사무실 | 1100 L 수거함(라벨), 유리병 철망 케이지, 유리벽 사무실(책상·모니터) |

**움직이는 것** (라이다·카메라에 보인다 — 장애물 정지·우회 시험):
- 걷는 작업자 최대 4명 (`--people`): 통로 왕복, 하역장↔통로, **셀 점검**(작업 매트와 바구니 사이를 지나간다), 수거함 구역. 앞에 로봇·사람이 있으면 기다린다.
- 지게차 (`--forklifts`): 하역장 ↔ 적재장 왕복, 끝에서 포크를 올리고 내림, 앞에 사람·로봇이 있으면 멈춤.
- 컨베이어 위 물품, 컨베이어 작업자.

### 지도와 지도 마커 · 구역

시뮬레이터는 시작할 때 `artifacts/maps/recycling_facility`(지도 + `markers.yaml`)를 불러오고 시작 위치를 알려 준다 (`--map NAME`, `--no-map`, `--slam`이면 새로 만든다). 이 지도는 **시뮬레이터 진실 지도**(벽·설비를 5 cm로) — 연습용이다. 실물은 SLAM으로 만든다.

| 마커 | 뜻 |
|---|---|
| `robot_home` | 로봇 시작 위치 |
| `work_mat`, `work_mat_approach` | 작업 매트, 로봇이 매트를 마주 보고 설 자리 |
| `bin_can`·`bin_pet`·`bin_paper` (+ `_approach`) | 바구니 (properties: category, capacity), 그 앞에 설 자리 |

| 구역 | kind | 효과 |
|---|---|---|
| `walkway`, `forklift_lane`, `operator_corner` | keepout | 로봇이 계획·주행하지 않는다 (costmap keepout_filter) |
| `work_area_slow` (≤0.12 m/s), `bins_slow` (≤0.10 m/s) | speed | 들어가면 controller가 속도를 줄인다 (speed_filter) |
| `robot_cell` | info | 로봇 셀 영역 |
| `conveyor_space` | info (3D box) | 컨베이어 위 작업 공간 |

웹 Viz의 "지도 마커 · 구역" 패널에서 고치고 "지도에 저장"하면 `markers.yaml`에 쓴다. 배치를 바꿨으면 다시 만든다: `build-mac/srf_recycling_ws_snapshot --export-map artifacts/maps/recycling_facility`

### 미션 물품

| 종류 | 변형 (라벨은 텍스처로 인쇄) |
|---|---|
| 캔 | 음료캔(콜라·사이다·커피·맥주·에너지, 찌그러진 것 포함), 참치캔 |
| 페트 | 생수·탄산수·녹차·오렌지 (투명, 남은 물, 뚜껑 색), 작은 병 |
| 종이 | 우유팩, 택배 상자, 종이컵, 구긴 종이·신문, 말린 신문 |
| 불확실 (`unknown`) | 플라스틱 뚜껑+빨대 달린 종이컵, 알루미늄 멸균팩 — 분류 보류 대상 |
| 비대상 (`other`, `--distractors`) | 유리병(갈색·초록), 비닐, 스티로폼 |

### 장면 (`--scene`, `--target`, `--items`, `--distractors`, `--seed`)

같은 시드면 물품·작업자 배치가 같다 (회차 재현). 물품은 작업 매트 안에 겹치지 않게 임의 위치·방향, 원기둥 물품은 절반 확률로 눕는다.

| 장면 | 만드는 것 | 발제 판정 |
|---|---|---|
| `normal` | `--target`이 있으면 대상이 정확히 하나, 없으면 세 종류가 다 나온다 | 정상: 선택 |
| `multi` | 같은 종류 후보 둘 이상 | 미션: 접근·집기 쉬운 것부터 / 발제의 모호(후보 2개 이상) 시험에도 쓴다 |
| `ambiguous` | 불확실 물품 하나 + 나머지 | 모호: 보류 |
| `absent` | `--target` 종류가 없다 (대상 지정이 없으면 매트가 빈다) | 부재: 보류 |

| normal | multi | ambiguous | absent |
|---|---|---|---|
| ![](documents/images/camera_normal.png) | ![](documents/images/camera_multi.png) | ![](documents/images/camera_ambiguous.png) | ![](documents/images/camera_absent.png) |

### 렌더링 — 카메라(CPU, 결정적) · 진실 화면(GPU)

`simulator/render/`의 3D 소프트웨어 렌더러(CPU, Pi·CI·헤드리스에서 같은 결과)가 **로봇 카메라(D435 스텁)를 결정적으로** 그린다. 진실 화면은 **같은 장면 데이터(`render::Instance`)** 를 OpenGL GPU로 그린다 — GPU가 없거나 `SRF_RECYCLING_WS_VIEW=cpu`, `--headless`, `--screenshot`이면 CPU 렌더러로 자동 대체한다. 툴바 오른쪽 배지가 `GPU`/`CPU`를 표시한다.

- 텍스처(UV)·픽셀 음영(부드러운 법선, 금속 광택)·투명(페트병·유리·비닐)·접지 그림자·2×2 슈퍼샘플링·멀티스레드·센서 잡음
- 텍스처는 Qt로 절차 생성 (`simulator/render/textures.cpp`): 콘크리트·에폭시·골판·브랜드 라벨(한글)·표지판·형광 조끼·베일 등. 외부 이미지 없음, 같은 이름이면 같은 그림
- 로봇은 URDF 메시를 관절 FK로 (팔·그리퍼가 카메라에 보인다). URDF의 `end_effector_link` 빨간 표시 상자는 실물에 없어서 뺀다
- 카메라: `camera/color/image_raw`(RGB8), `camera/depth/image_rect_raw`(16UC1 mm), 기본 424×240 @ 10 Hz (depth 212×120), 수평 69°, `--no-noise`가 아니면 깊이 σ 5 mm·영상 잡음
- 차체 Pi 카메라: `pi_camera/image_raw`(JPEG 400×300, 수평 62.2°, `pi_camera_optical_frame` 에서 정면). 멀리 있는 수거함·상자를 찾는 데 쓴다 — 손목 RealSense 는 아래를 보고, 물건을 쥐면 그 물건에 가린다. 실기는 `rpicam-vid` (`--no-pi-camera` 로 끈다)

| 진실 화면 (`./run-simulator.sh`) | 팔을 내린 카메라 | 사람 눈높이 |
|---|---|---|
| ![](documents/images/truth_view.png) | ![](documents/images/camera_reach.png) | ![](documents/images/cell.png) |

진실 화면: 드래그 회전 · 오른쪽 드래그 이동 · 휠 줌 · W/A/S/D 주행(`cmd_vel_teleop`) · Q/Z 속도 · F 따라가기 · L 라이다 · C 전경. `--screenshot PATH`면 6초 뒤 창을 저장하고 끝낸다. `--headless`면 창 없이 돈다 (시뮬레이션·카메라·네트워크·토픽은 그대로 → viz web으로 본다).

**배속**: 툴바 `<<`(절반) · `|`(일시정지) · `>`(1×) · `>>`(두 배) — 0.125×~100×. `Space` 일시정지, `[` `]` 배속. 월드 스텝(dt)은 그대로 두고 실시간 페이싱만 바꾸므로 물리 품질이 유지되고, **센서·제어 주기와 엔진 타이머도 `SimulatedTimeSource`를 따라 시뮬레이션 초 기준으로 함께 빨라진다**. 실행 로그에 목표 배속과 실제 배속(`real=`)이 같이 찍힌다. CLI: `--speed 2`.

팔 충돌: URDF `<collision>`(실제 부품 STL 메시)로 팔이 차체·LDS·RealSense·D435 마운트·바닥에 닿는지 매 tick 검사하고, 새로 닿는 관절은 그 자리에서 멈춘다 (실기 서보가 걸리는 것처럼, 수동·MoveIt 궤적 모두). 검사하지 않는 쌍(이웃 링크 등)은 MoveIt과 같이 SRDF `disable_collisions`를 따른다 — `engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf`. 막히면 `[waffle_pi_arm] 팔 충돌로 멈춤: link5↔camera_link` 로그.

### 진실값과 재배치

- `recycling/truth` (String JSON, 2 Hz): 물품마다 `category`, `variant`, 위치, `lying`, `state`(`work_area`·`held`·`bin`·`floor`·`on_robot`), `bin`, `correct`, `bin_error_mm`(바구니 중심과의 거리), `dropped`, `releases` + `summary`
  - 바구니 안: 중심이 안쪽 1 cm 안 + 그리퍼에서 분리 + 테두리 아래
  - 낙하: 그리퍼에서 놓인 높이가 3 cm를 넘고 바구니 밖에 떨어짐
  - 시뮬레이터 진실값이다. 발제 판정은 **카메라 관측**으로 하고, 이 값은 그 판정을 검증하는 데 쓴다 (시뮬 성공은 실물 성공에 합산하지 않는다).
- `recycling/reset` 서비스 (String JSON): `{"seed":7,"scene":"multi","target":"can","items":5,"distractors":1,"people":2,"forklifts":1}` — 빠진 값은 지금 값. 웹 Viz에도 `recycling/truth`가 간다.

### 스냅샷 (헤드리스)

```bash
./build.sh simulator
build-mac/srf_recycling_ws_snapshot --seed 7 --target can --distractors 1 --out /tmp/snap \
    [--robot X,Y,YAW] [--arm J1,J2,J3,J4,GRIP] [--size 640,480] [--people N] [--forklifts N]
#   [--run SEC] [--request supply|empty:can]   (시간을 돌려 작업자·지게차가 움직인 뒤 찍는다)
# → color.png, depth.png(16bit mm), overview.png(홀 전경), cell.png(사람 눈높이), truth.json
```

로봇 자세·팔 관절·시드를 바꿔 여러 장을 만들면 VLM/VLA 데이터로도 쓸 수 있다.

## 데이터 수집 (data-maker)

학습용 사진·깊이를 모으는 Qt 앱. 로봇을 정해진 스텝(전진 → 로봇 좌/우 → stow 좌/우 → 팔 올리기 → 올려 좌/우 → 물건 좌/우 → 낮은 좌/우 → 앞아래 좌/우)으로
조금씩 움직이며 **D435 color·depth** 와 **Pi camera color** 를 파일로 저장한다.

```bash
./build.sh data-maker
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out artifacts/data-maker
```

저장 형식·옵션·시뮬레이터 시험 명령은 [data-maker/README.md](data-maker/README.md) 에 있다.

라벨링은 `./data-maker/labeler/setting-venv.sh` 후 `./data-maker/run-labeler.sh` → http://127.0.0.1:7860/ (`./data-maker/stop-labeler.sh` 정지) (Grounding DINO · YOLO 초안 + SAM2/SAM 다듬기 + 수동 수정, [data-maker/labeler/README.md](data-maker/labeler/README.md)).

## 머신러닝 (설계)

`ml/` — 장치는 auto(CUDA→MPS→CPU)로 고르고, 없으면 CPU로 fallback한다. 공통 venv는 `ml/.venv`이고 `ml/setting-venv.sh`로 만든다 (SmolVLA 는 `ml/vla/setting-venv.sh` → `ml/vla/.venv`, 전체 목록은 [documents/setup.md](documents/setup.md)). `ml/vlm`은 `srf_recycling_ws_dataset`(헤드리스 라벨 데이터 생성기)로 SmolVLM2를 미세조정해 **ONNX로 export**한다. 시뮬레이터는 데이터 출처 중 하나라 워크스페이스 최상위에 둔다 (시뮬레이터 내부가 아니라 스냅샷·데이터셋 도구, bag, 토픽으로 쓴다):
[전체](ml/README.md) · [vlm](ml/vlm/README.md) (물품 선택·보류) · [vla](ml/vla/README.md) (접근·집기·놓기) · [llm](ml/llm/README.md) (말 → 스킬, 시스템 프롬프트·출력 스키마)

### 실행·정지 스크립트 (워크스페이스 루트)

| 하는 일 | 실행 | 정지 |
|---|---|---|
| AI 서버 전부 (PC) | `./run-ai-servers.sh` | `./stop-ai-servers.sh` |
| LLM 게이트웨이 :8767 (→ Ollama, 기본 gemma3:4b) | `./run-llm-server.sh` | `./stop-llm-server.sh` |
| VLM :8766 `/query` | `./run-vlm-server.sh` | `./stop-vlm-server.sh` |
| VLA :8766 `/act/<run>/<step>` (SmolVLA) | `./run-vla-server.sh` | `./stop-vla-server.sh` |
| 시뮬레이터 (Qt) · 시뮬레이터 + 웹 viz | `./run-simulator.sh` · `./run-simulator-vizweb.sh` | `./stop-simulator.sh` |
| 시뮬레이터 + 웹 viz + AI 서버 한 번에 | `./run-simulator-vizweb-ai.sh` | `./stop-simulator-vizweb-ai.sh` |
| 웹 viz (실기에 붙기) | `./run-viz-web.sh` | `./stop-viz-web.sh` |
| 실기 (Pi) | | `./stop.sh` |
| data-maker Pi 최소 엔진 (라이다·지도·AI 없이 주행·팔·카메라만) | `./build.sh data-engine` · `./data-maker/run-engine.sh` | `./data-maker/stop-engine.sh` |
| data-maker PC 앱 (Pi 엔진에 붙기) | `./build.sh data-maker` · `./data-maker/run-maker.sh` | `./data-maker/stop-maker.sh` |
| data-maker bbox 라벨러 (PC) | `./data-maker/labeler/setting-venv.sh` · `./data-maker/run-labeler.sh` | `./data-maker/stop-labeler.sh` |

`./status-ai-servers.sh` 로 AI 서버 상태(`/health`). 로봇은 모델을 돌리지 않고 HTTP 로 붙는다 — `run-ai-servers.sh` 가
로봇(Pi)에 넣을 `SRF_RECYCLING_WS_*_URL` 을 출력한다. 실제 동작은 `tools/ai-sidecars.sh start|stop|status [llm] [vlm] [vla]`.
`run-simulator-vizweb-ai.sh` 는 AI 서버를 백그라운드로 띄운 뒤 시뮬레이터 + 웹 Viz를 실행한다. VLA는
`artifacts/ml/vla/runs/v3/head.pt` 가 있을 때만 뜨고, 없으면 건너뛴다 (나머지 LLM·VLM은 정상). 9출력(v,w,j1-4,gripper,buzzer,arm_speed)이다.
VLM/VLA는 `SRF_RECYCLING_WS_AI_DEVICE=auto`(기본)로 CUDA가 있으면 GPU, 없으면 CPU를 쓴다 (`cpu`/`cuda` 강제 가능).
LLM은 Ollama가 고른다 — `SRF_RECYCLING_WS_LLM_MODEL`(기본 `gemma3:4b`)로 바꾼다.

### AI 명령 (viz AI 패널 또는 CLI)

prompt_input → (action) coordinator → (action) llm 해석 · vlm · vla · Nav · 숨기/접근 · 탐사. 진행·취소·결과를 action 으로 주고받는다.
viz AI 패널: 명령·**미리 보기**(실행 없이 task 목록)·작업 취소·비상 정지, **task · step 트리**(coordinator/job)·진행·알림·기록·AI 서버(LLM·VLM·VLA 모델 선택)·어휘. 구조는 [documents/ai-redesign.md](documents/ai-redesign.md).

| 말 | 하는 일 |
|---|---|
| "분리수거 진행해" · "앞에 있는 캔을 주워 분리수거해" | sort (매트로 가서 반복 · 지금 앞의 하나만) |
| "분리수거 진행하고 통이 꽉 차면 비워 달라고 해" | sort + 바구니가 차면 **호출 버튼(비우기)** 을 로봇이 직접 누르고 계속 |
| "작업 리필 요청해" · "바구니 비워 달라고 해" | 호출 패널로 가서 VLA 로 버튼 누르기 (시뮬레이터: 리필 초록 · 비우기 노랑, 5.5, 6.45) |
| "분리수거하고 다 처리하고 나면 작업 리필 요청해" | sequence (단계 차례로, 실패하면 멈춤) |
| "매일 아침 9시에 분리수거해" · "10분 뒤에 충전소로 가" · "스케줄 뭐 있어?" | 스케줄 (scheduler 노드, crontab) |
| "주변을 둘러보며 환경을 조사해" · "지금까지 한 거 저장해" | 탐사(SLAM + 프론티어 + VLM 마커) · 지도 저장 |
| "여기를 충전소로 기억해" · "지금 위치를 초기 위치로 기억해" · "충전소로 이동해" | 장소 마커 · 출발 위치 · 이동 |

```bash
srf service call prompt/preview "분리수거하고 다 처리하고 나면 작업 리필 요청해" --timeout 60 --robot 127.0.0.1:9000  # 계획만
srf service call prompt/submit  "매일 아침 9시에 분리수거해" --timeout 60 --robot 127.0.0.1:9000                    # 실행
```

### 스케줄 (srf scheduler 노드)

정해진 시각에 문장을 coordinator 로 보낸다 (crontab `분 시 일 월 요일`, `@daily`, `@at YYYY-MM-DD HH:MM`, 말로는 `@in 10m`).
등록·수정·삭제·목록·회차 기록(성공·실패·취소·건너뜀·시간 초과)·강제 실행·강제 취소 = 서비스 `scheduler/*`, 상태 = `scheduler/status`(래치),
viz 의 **스케줄** 패널, 또는 AI 패널에 말로.

### 영속 — 껐다 켜도 이어진다

| 파일 | 내용 | 언제 저장 |
|---|---|---|
| `artifacts/schedule/schedule.yaml` | 스케줄 작업 목록 (이름·cron·할 일·켜짐·시간 제한) | 추가·수정·삭제 즉시 |
| `artifacts/schedule/<이름>.log` | 회차 기록: `시각 start …` · `시각 progress {단계}` · `시각 end {상태, 걸린 초, 결과}` | 시작·단계 변화·끝 (작업을 지워도 남는다) |
| `artifacts/maps/map.json` | 마지막 지도 이름 · 지도상 위치 (x, y, yaw) · 위치 출처 (initialpose / tracked / restored) | 지도 불러오기·저장·내리기·삭제·매핑 전환, initialpose, 움직일 때 (1 초마다 보고 5 cm·3° 넘게 바뀌면) |

켤 때: 실기는 **마지막 지도 + 마지막 위치**(σ 10 cm·5° 로 initialpose)로, 시뮬레이터는 마지막 지도 + 출발 마커로 시작한다
(시뮬레이터는 켤 때마다 로봇이 출발점에 다시 놓이므로). `--map NAME` 으로 강제, `--slam`·`--no-map` 은 이어 받지 않는다.
모두 임시 파일에 쓰고 이름을 바꿔 저장한다 — 쓰다가 전원이 꺼져도 앞 파일이 남는다.

### 다시 학습 (VLM → VLA)

```bash
./ml/train-pipeline.sh     # 데이터(train/val/test) → VLM → test 채점 → VLA 시범(집기·놓기·버튼) → 특징 → VLA → test 채점
```

## 빌드·테스트

```bash
./build.sh            # Pi: robot+tools / PC: robot+tools+simulator+viz-web
./build.sh simulator  # 시뮬레이터 + 스냅샷
./run-tests.sh        # srf + 이 워크스페이스 (재활용 월드: 시드 재현·장면 규칙·배치·판정·카메라·작업자·지게차)
```

## 다음 단계

- 공통 맵 추첨 뒤 `RecyclingLayout`을 실제 배치로 바꾸고 SLAM 지도 만들기
- VLM 대상 선택(정상·모호·부재 보류) → 3D 위치(깊이 + TF) → Nav 이동 → VLA 접근·집기·놓기 → 카메라로 배치 확인
- 회차 ID로 영상·지시·모델 원출력·명령·판정을 bag에 같이 기록
