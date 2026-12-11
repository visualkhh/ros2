# data-maker — 검출기 학습 데이터 만들기

목표: 검출기(`ml/detector/train.py`)가 배울 **사진 + 정답 상자**를 모은다.
사진은 두 곳에서 오고, 라벨은 한 도구로 단다. 셋 다 같은 **세션 폴더 양식**을 써서, 어디서 온 사진이든 같은 라벨러·같은 내보내기로 학습 데이터가 된다.

| 부분 | 하는 일 | 코드 |
|---|---|---|
| **maker** (PC, Qt 앱) | 실기(또는 시뮬레이터)에 붙어 로봇을 정해진 순서로 움직이며 D435 color · depth(· Pi 카메라)를 저장 | `data-maker/maker/` |
| **engines/engine-pi** | maker 가 붙을 로봇 쪽 최소 엔진 (라이다·지도·Nav2·MoveIt 끔) | `data-maker/engines/engine-pi/` |
| **engines/engine-simulator-detector** | 시뮬레이터로 사진 + 정답 라벨을 한꺼번에 만든다 (로봇 없이) | `data-maker/engines/engine-simulator-detector/` |
| **labeler** (웹) | 세션 사진에 bbox 라벨을 달고 학습 데이터셋(train/val/test)으로 내보낸다 | `data-maker/labeler/` |

왜 이렇게 나눴나: 시뮬 사진은 정답이 공짜지만 실사진과 다르다. 실사진은 손으로 라벨해야 한다.
같은 세션 양식으로 맞춰 두면 둘을 섞어 한 번에 내보낼 수 있다 (`export.py --session 시뮬 실기 …`).

```text
maker ──┐                       ┌─ labeler (검수·수정) ─┐
        ├─ 세션 폴더 ───────────┤                        ├─ export → artifacts/datasets/data-maker/<이름>/{train,val,test}
engine- │  (session.json ·      └────────────────────────┘                 └→ ml/detector/train.py
simulator┘  frames.jsonl · 사진)
```

---

## 1. maker — 실기 사진 모으기

`srf_recycling_ws_data_maker` (Qt 앱). 로봇 SRF 서버(기본 `127.0.0.1:9000`)에 붙어서,
로봇을 조금씩 움직이고 **멈춘 뒤** 한 장씩 저장한다. 손으로 한 장씩 찍지 않고 같은 각도 묶음을 고르게 모으려고 만들었다.

### 실행

```bash
# PC: 빌드 + 실행 (Pi 의 엔진 pak.local:9000 에 붙는다)
./build.sh data-maker
./data-maker/run-maker.sh                            # = data-maker/maker/run-maker.sh
ROBOT=10.42.0.203:9000 ./data-maker/run-maker.sh     # 주소를 바꿀 때
PI_CAMERA=0 ./data-maker/run-maker.sh                # Pi 카메라 없이 (--no-pi)
./data-maker/stop-maker.sh
```

`run-maker.sh` 환경변수: `ROBOT`(기본 `pak.local:9000`) · `OUT`(기본 `artifacts/data-maker`) · `PI_CAMERA`(1 이 아니면 `--no-pi`) · `SETTLE_SEC`(`--settle`).

> 주의 (코드 그대로): `run-maker.sh` · `stop-maker.sh` 는 바이너리를 `build/srf_recycling_ws_data_maker` 에서 찾는다.
> macOS 는 `build.sh` 가 `build-mac/` 에 만들므로 이 스크립트로는 안 뜬다 → macOS 에서는 바이너리를 바로 실행한다:
> `./build-mac/srf_recycling_ws_data_maker --robot pak.local:9000 --out artifacts/data-maker`

시뮬레이터로 시험:

```bash
./run-simulator.sh                                   # 로봇 서버 :9000
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out /tmp/dm --no-pi   # Linux 는 build/
```

짧은 자동 시험 (CI 처럼 끝나면 앱이 닫힌다):

```bash
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out /tmp/dm-smoke --session smoke \
  --forward-distance 0.2 --forward-count 2 --yaw-count 2 --yaw-deg 10 --no-pi --auto-start --exit-when-done
```

### Pi 카메라는 지금 안 나온다

maker 는 `pi_camera/image_raw` 를 구독하지만, **지금 엔진(`engine/`)과 시뮬레이터(`simulator/`)에는 이 토픽을 내는 코드가 없다.**
기본값(`pi_required = true`)이면 "Pi camera 프레임이 없다" 로 20 초 뒤 연결 실패한다. 그래서 지금은 **`--no-pi`(또는 `PI_CAMERA=0`)로 D435 만 저장**한다.

### 로봇 쪽: data-maker 엔진 (Pi)

목표: 데이터 모을 때는 주행·팔·카메라만 있으면 된다. 라이다·지도·Nav2·MoveIt·충돌 감시를 끄면 Pi 가 가볍고 팔을 maker 가 바로 잡을 수 있다.

```bash
./data-maker/run-engine.sh      # = data-maker/engines/engine-pi/run-engine.sh
./data-maker/stop-engine.sh
```

- 같은 로봇 엔진 바이너리 `build/srf_recycling_ws_real` 을 `--profile data-maker` 로 띄운다 (`engine/run.cpp` 의 `data_maker` 분기: 라이다·SLAM·지도·Nav2·MoveIt·충돌 감시·자원 감시 OFF, 팔·상태·D435 ON).
  바이너리가 없으면 `./build.sh robot` 을 먼저 돌린다. (`./build.sh data-engine` 도 같은 `srf_recycling_ws_real` 을 빌드한다. CMake 에는 `srf_recycling_ws_data_engine` 타깃도 있지만 스크립트는 쓰지 않는다.)
- 포트 9000 이 이미 쓰이면 멈춘다 → 먼저 평소 엔진을 끈다.
- D435 기본: 640x360 · 15 fps · color/depth 발행 2 Hz (`CAMERA_FPS` · `CAMERA_WIDTH` · `CAMERA_HEIGHT` · `CAMERA_RATE` · `CAMERA_DEPTH_RATE` · `THREADS`).
- 스크립트는 `--pi-camera-*` 인자와 `SRF_RECYCLING_WS_PI_CAMERA_COMMAND`(=`data-maker/pi_camera_rpicam.sh`)도 넘기지만, 엔진이 이것을 읽는 코드는 지금 없다 (Pi 카메라는 위 설명대로 안 나온다).
- 이 스크립트는 **Pi 에 소스 체크아웃이 있을 때** 쓰는 것이다. `tools/cross/deploy-pi.sh` 로 배포한 pak(`~/srf-robot`)에는 `data-maker/` 가 없으므로, 거기서는
  `cd ~/srf-robot/srf-recycling-ws && ./run.sh --profile data-maker` 처럼 같은 프로필로 띄운다.
- 평소 엔진(`--profile full`)에 붙어도 된다. 다만 그때는 충돌 감시·MoveIt 이 함께 돈다.

### 스텝 (기본값)

시작하면 팔을 **front**(주행 자세: stow 에서 j4 만 들어 손목 D435 가 정면 아래 약 24° 를 봄)로 옮긴 뒤 아래 순서로 찍는다.
번호 = 폴더 이름 = 자동 순서 (`DataMaker::build_phases`, `data-maker/maker/data_maker.cpp`).

| # | 폴더 | 움직임 | 장수 |
|---|---|---|---|
| 1 | `01_forward` | 앞으로 `--forward-distance`(1.5 m) 를 나눠 가며 | `--forward-count` (5) |
| 2–9 | `02_front_left` … `09_top_right` | 팔 자세 front · low · middle · top 마다 joint1 을 좌 / 우로 `--yaw-deg`(30°) 까지 나눠 돌리며 | `--yaw-count` (5) 씩 |
| 10 | `10_forward_more` | `--approach-distance`(0.5 m) 더 전진 | `--forward-count` (5) |
| 11–12 | `11_base_right` · `12_base_left` | 바퀴로 몸통을 우 / 좌 `--yaw-deg` 까지 돌리며 찍고, **찍지 않고** 정면으로 복귀 | `--yaw-count` (5) 씩 |
| 13–18 | `13_top-lookdown_left` … `18_top-forward-lookdown_right` | top-lookdown · middle-forward-lookdown · top-forward-lookdown 자세에서 좌 / 우 | `--yaw-count` (5) 씩 |

끝나면 **stow** 로 접고 세션을 닫는다.

- 한 장마다: 목표 도달 → `--settle`(0.6 s) 정지 → 저장. 바퀴는 `odom` 누적 거리·각도로, 팔은 `joint_states` 로 도달을 본다.
- 바퀴가 2.5 s 동안 안 움직이면(막힘) 또는 한 장에 20 s 가 넘으면 실패로 멈추고 `result.json` 에 남긴다.
- 팔은 관절 허용 오차 안에 못 들어와도, 크게 벗어나지 않았으면 경고만 하고 실제 관절값으로 찍는다 (값은 `frames.jsonl` 에 남는다).
- Pi 사진은 몸통이 움직이는 스텝(전진·몸통 회전)에서만 저장한다. 팔만 돌 때는 Pi 화면이 같아서다.
- `--arm-count` 는 `session.json` 에 기록만 되고 지금 스텝 구성에는 쓰이지 않는다.

### 화면 (UI)

- **● 시작**: 세션을 열고 팔을 front 로 옮긴 뒤 스텝 버튼을 기다린다. **스텝 버튼**(위 18개, 번호 = 자동 순서)을 누를 때마다 그 스텝만 한다.
- **전체 자동**: 18 스텝을 이어서 하고 stow 로 접고 닫는다. **⏸ 일시정지 / P**: 멈춘 사이 손으로 방향을 잡고 이어서 하면 남은 거리·각도는 그대로다.
- **■ 중지**: 멈추고 세션을 닫는다 (`result.json`).
- **수동 주행**: W/S 전후 · A/D 회전 · Q/Z 빠르게·느리게 · Space 정지 (`cmd_vel_teleop` 로 보낸다).
- **팔 자세** 표: stow · front · low · middle · top · footer · *-lookdown · *-forward-lookdown (14개, 도 단위). 고치면 `<저장 폴더>/poses.json` 에 저장되고 다음 실행에도 쓰인다. "이동" · "현재 자세 저장".
- **수동 팔**: 1~5 로 관절 선택, ↑/↓ 로 이동, 관절별 "리셋"(서보 reboot — `arm/reset`).
- 세션이 열려 있는 동안 설정은 잠긴다.

### 저장 형식

저장은 **maker 가 도는 컴퓨터**에 한다 (`--out`, 기본 `artifacts/data-maker`).

```text
artifacts/data-maker/session_YYYYmmdd_HHMMSS/
├── session.json        앱·로봇 주소·토픽·스텝 목록·설정·팔 자세
├── frames.jsonl        한 장에 한 줄
├── result.json         완료/실패 · 메시지 · 장수
├── 01_forward/
│   ├── rs_color/0001.jpg        D435 color (로봇이 JPEG 로 보내면 바이트 그대로)
│   ├── rs_depth/0001.png        16비트 PNG, 단위 mm (0 = 없음)
│   ├── rs_depth_vis/0001.jpg    사람이 보는 깊이 색 (0.2 m 파랑 → 3.0 m 빨강)
│   └── pi_color/0001.jpg        Pi 카메라 (있을 때만)
└── 02_front_left/ …
```

`frames.jsonl` 한 줄의 필드: `index` · `phase` · `phase_title` · `phase_index` · `phase_step` · `phase_count` · `time` ·
`rs_color` · `rs_depth` · `rs_depth_vis` · `pi_color`(없으면 빈 글) · `depth_stats{min_mm,max_mm,valid_ratio}` · `stamp{…}` · `size{…}` ·
`odom{x,y,yaw}` · `path_m` · `target{distance_m | joints,yaw_deg}` · `joints{…}`.

### 인자 (`--help`)

| 인자 | 기본 (코드 `Options`) | 뜻 |
|---|---|---|
| `--robot HOST[:PORT]` | `127.0.0.1:9000` | 로봇 SRF 서버 |
| `--out DIR` | `artifacts/data-maker` | 저장 폴더 |
| `--session NAME` | `session_날짜_시간` | 세션 폴더 이름 (있으면 `_2` 를 붙인다) |
| `--forward-distance M` | 1.5 | 1번 스텝 전진 거리 |
| `--approach-distance M` | 0.5 | 10번 스텝 추가 전진 거리 |
| `--forward-count N` | 5 | 전진 스텝 장수 |
| `--yaw-deg DEG` / `--yaw-count N` | 30 / 5 | 좌·우 스텝 각도 / 장수 |
| `--speed MPS` | 0.12 | 전진 속도 상한 |
| `--settle SEC` | 0.6 | 한 장 찍기 전 정지 대기 |
| `--color-topic` · `--depth-topic` · `--pi-topic` | `camera/color/image_raw` · `camera/depth/image_rect_raw` · `pi_camera/image_raw` | 구독 토픽 |
| `--no-pi` | — | Pi 카메라 없이 진행 |
| `--auto-start` · `--exit-when-done` | — | 창이 뜨면 전체 자동 · 끝나면 종료 (시험용) |

(`--help` 글의 `--speed` 0.05 · `--settle` 1.0 은 코드 기본값과 다르다. 표는 코드 값이다.)

### 로봇에게 바라는 것

- 토픽: `camera/color/image_raw` · `camera/depth/image_rect_raw`(16UC1) · `odom` · `joint_states`. 명령: `cmd_vel_teleop`(바퀴) · `arm_joint_command`(팔).
- 서비스: `controller_manager/switch_controller`(필수 — 시작 때 `arm_command_controller` 켜고 `joint_trajectory_controller` 끔, 끝나면 되돌림) · `arm/set_torque`(없으면 무시) · `arm/reset`(리셋 버튼).

---

## 2. engine-simulator-detector — 시뮬 사진 + 정답

```bash
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
# → artifacts/data-maker/engines/engine-simulator-detector/sim_v13/
```

자세한 것은 [engines/engine-simulator-detector/README.md](engines/engine-simulator-detector/README.md).

## 3. labeler — 라벨 달기와 내보내기

```bash
./data-maker/labeler/setting-venv.sh     # 처음 한 번
./data-maker/run-labeler.sh              # → http://127.0.0.1:7860/   정지: ./data-maker/stop-labeler.sh
```

라벨러는 **`artifacts/data-maker/labeling/` 아래 세션만** 연다.
- 시뮬 세션(`engines/…`)은 라벨러의 **가져오기** 로 `labeling/` 에 복사해 온다 (원본은 건드리지 않는다).
- maker 세션은 `labeling/` 에 직접 저장하거나(`OUT=artifacts/data-maker/labeling ./data-maker/run-maker.sh`) 그리로 옮긴다. 가져오기는 `engines/` 아래만 받는다.

자세한 것은 [labeler/README.md](labeler/README.md).

## 4. VLM 학습 질문·답 만들기 (선택)

```bash
./data-maker/make-vlm-data.sh artifacts/datasets/data-maker/v1     # → artifacts/datasets/data-maker/v1-vlm/{train,val,test}.jsonl
```

labeler 로 내보낸 데이터셋에서 `srf_recycling_ws_real_steps`(없으면 이 스크립트가 빌드) + `ml/vlm/vqa.py` 로 VLM 학습 jsonl 을 만든다 (`ml/.venv` 필요).

> 주의 (코드 그대로): 루트 `CMakeLists.txt` 에 `srf_recycling_ws_real_steps` 타깃이 없어 지금은 빌드 단계에서 실패한다.
