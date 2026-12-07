# data-maker

로봇을 조금씩 움직이면서 **D435 color + depth** 와 **Pi camera color** 를 파일로 저장하는 Qt 앱이다.
학습 데이터를 만들 때 손으로 한 장씩 찍지 않으려고 만들었다.

```
srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out artifacts/data-maker
```

## 구조

```text
data-maker/
  engines/
    engine-pi/         Pi 최소 엔진 (engine 라이브러리 + data-maker 노드 조합)
    engine-simulator-detector/   시뮬레이터 → 검출기 학습 데이터 (train/val/test)
  maker/               PC Qt 앱
  labeler/             bbox 라벨러 (Grounding DINO · YOLO · SAM)
```

- `data-maker/engines/engine-pi`는 `engine/`의 `Engine`/`EngineOptions`를 그대로 쓰고, 노드 조합만
  **라이다·지도·SLAM·Nav2·MoveIt·AI(VLM/VLA/LLM) OFF, 주행·매니플레이터·D435·Pi 카메라 ON**으로 바꾼다.
- `data-maker/engines/engine-simulator-detector`는 시뮬레이터(`simulator/tools/dataset.cpp`)로 검출기 데이터만 만든다.
- `data-maker/maker`는 카메라를 구독해 세션 폴더로 저장하는 Qt 앱이다.

## 스텝

시작 전에 매니플레이터를 **stow** 로 접는다 (그리퍼는 시작할 때 벌어진 값 유지).

| # | 움직임 | 기본 장수 |
|---|--------|-----------|
| 1 | stow(j4 살짝 들어 정면 아래) 로 0 → 1.5 m 전진 (1.5/50 m 씩) | 50 |
| 2 | 로봇 몸통(바퀴) 좌 60° 회전 → 0° 복귀 | 50 |
| 3 | 로봇 몸통 우 60° 회전 → 0° 복귀 | 50 |
| 4 | stow 자세에서 joint1 좌 60° | 50 |
| 5 | 정면으로 돌아온 뒤 joint1 우 60° | 50 |
| 6 | joint2·joint3 을 들어 올리며 | 100 |
| 7 | 올린 자세에서 좌 60° | 50 |
| 8 | 정면으로 돌아온 뒤 우 60° | 50 |
| 9 | joint2~4 로 물건을 보는 자세에서 좌 60° | 50 |
| 10 | 정면으로 돌아온 뒤 우 60° | 50 |
| 11 | 더 아래(가까운 바닥) 물체를 보는 자세에서 좌 60° | 50 |
| 12 | 정면으로 돌아온 뒤 우 60° | 50 |
| 13 | joint2·joint3 을 앞으로 내밀어 앞쪽 아래 물체를 보는 자세에서 좌 60° | 50 |
| 14 | 정면으로 돌아온 뒤 우 60° | 50 |

주행/stow 자세는 stow 에서 **joint4 만 0.30 rad (17.2°)** 들어 손목 D435 가 정면 아래(약 24°, 바닥 0.75 m 앞)를 보게 한다.
로봇 몸통 회전은 60° 밖으로 나가며 찍고 **캡처 없이 0°로 복귀**한다 (Pi 카메라 파노라마, 다음 스텝은 정면).

각 스텝은 **목표에 도달한 뒤 정지(기본 0.2 s) → 저장**한다. 바퀴는 `odom` 누적 거리로,
관절은 `joint_states` 피드백으로 목표 도달을 확인한다. 충돌·정체로 목표에 못 가면 20초 안에 멈추고 실패를 남긴다.

## 수동 스텝 (UI)

- **● 시작**: 세션을 열고 로봇을 stow 로 접은 뒤, 수동 스텝 버튼을 기다린다.
- **수동 스텝 버튼**: `전진`, `로봇 좌`, `로봇 우`, `stow 좌`, `stow 우`, `팔 올리기`,
  `올려 좌`, `올려 우`, `물건 좌`, `물건 우`, `낮은 좌`, `낮은 우`, `앞아래 좌`, `앞아래 우`.
  누를 때마다 그 스텝만 실행하고 세션은 열어 둔다. (세션이 없으면 버튼이 세션을 먼저 연다.)
- **전체 자동**: 14 스텝을 연속 실행하고 stow 로 접은 뒤 세션을 닫는다.
- **■ 중지**: 현재 동작을 멈추고 세션을 닫는다 (`result.json` 기록).
- 세션이 열려 있는 동안에는 설정·시작 버튼이 잠긴다. 다른 세션을 시작하려면 중지한다.

## 저장 형식

```
artifacts/data-maker/session_20261204_153000/
├── session.json                  설정·스텝·자세·토픽 이름
├── frames.jsonl                  한 장마다 odom·관절·파일 경로·타임스탬프
├── result.json                   완료/실패와 장수
├── 01_forward/
│   ├── rs_color/0001.jpg         D435 color (실기는 원본 JPEG 그대로)
│   ├── rs_depth/0001.png         16-bit PNG, 단위 mm (0 = 무효)
│   ├── rs_depth_vis/0001.jpg     사람이 보는 깊이 색 변환 (0.2m 파랑 → 3.0m 빨강)
│   └── pi_color/0001.jpg         Pi camera color
├── 02_base_left/…
├── 03_base_right/…
├── 04_stow_left/…
├── 05_stow_right/…
├── 06_arm_up/…
├── 07_raise_left/…
├── 08_raise_right/…
├── 09_look_left/…
├── 10_look_right/…
├── 11_low_left/…
├── 12_low_right/…
├── 13_front_left/…
└── 14_front_right/…
```

`frames.jsonl` 한 줄 예:

```json
{"index":37,"phase":"01_forward","phase_step":37,"phase_count":100,
 "rs_color":"01_forward/rs_color/0037.jpg","rs_depth":"01_forward/rs_depth/0037.png",
 "rs_depth_vis":"01_forward/rs_depth_vis/0037.jpg","depth_stats":{"min_mm":30,"max_mm":446,"valid_ratio":1.0},
 "pi_color":"01_forward/pi_color/0037.jpg","path_m":0.555,
 "odom":{"x":1.105,"y":0.55,"yaw":0.0},"joints":{"joint1":0.0,"joint2":-1.75,...}}
```

## 실행

### 시뮬레이터

```bash
./build.sh simulator          # 또는 ./build.sh data-maker
./build-mac/srf_recycling_ws_simulator --port 9000 --no-noise --seed 42

./build-mac/srf_recycling_ws_data_maker \
  --robot 127.0.0.1:9000 --out /tmp/data-maker
```

### 검출기 학습 데이터 (시뮬레이터)

```bash
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 \
  ./data-maker/engines/engine-simulator-detector/run.sh
# → artifacts/data-maker/engines/engine-simulator-detector/sim_v13/  (data-maker 세션: session.json · frames.jsonl · labels.jsonl · 01_sim/rs_color/…)

# labeler가 그대로 읽는다. 학습셋은 export로:
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/engines/engine-simulator-detector/sim_v13 \
  --out artifacts/datasets/data-maker/sim_v13 --all
```

자세한 사용법·환경변수는 [engines/engine-simulator-detector/README.md](engines/engine-simulator-detector/README.md).

### 실기 (Pi 최소 엔진 + PC 앱)

Pi에서 data-maker용 최소 엔진:

```bash
./build.sh data-engine
./data-maker/run-engine.sh          # 내부: data-maker/engines/engine-pi/run-engine.sh
./data-maker/stop-engine.sh         # 내부: data-maker/engines/engine-pi/stop-engine.sh
# 기본: color 2Hz · depth 2Hz · D435 15fps · Pi 2fps (PI_CAMERA=0 이면 Pi 끔)
```

PC에서 maker:

```bash
./build.sh data-maker
ROBOT=10.2.15.121:9000 ./data-maker/run-maker.sh   # 내부: data-maker/maker/run-maker.sh
./data-maker/stop-maker.sh                         # 내부: data-maker/maker/stop-maker.sh
# 또는 ROBOT=pak.local:9000
```

- `data-maker/run-engine.sh`는 `srf_recycling_ws_data_engine`을 띄운다 (라이다·지도·AI 없음).
  포트 9000이 이미 사용 중이면 먼저 `./stop.sh`로 기존 엔진을 멈춰야 한다.
- `data-maker/run-maker.sh`는 `build/srf_recycling_ws_data_maker`를 띄운다.
- 전체 엔진(`srf_recycling_ws_real`)에 붙여도 된다. 이때는 `--robot <ip>:9000`만 맞추면 된다.
- 저장 파일은 **maker가 도는 컴퓨터**에 생긴다.

### 시험용 짧은 실행

```bash
./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 \
  --out /tmp/dm-smoke --session smoke \
  --forward-distance 0.2 --forward-count 4 --arm-count 4 --yaw-count 3 --yaw-deg 10 \
  --auto-start --exit-when-done
```

## 인자

`--help` 참고. 주요 값:

- `--robot HOST[:PORT]` 기본 `127.0.0.1:9000`
- `--out DIR` 기본 `artifacts/data-maker`
- `--forward-distance`, `--forward-count`, `--arm-count`, `--yaw-deg`, `--yaw-count` (좌/우 4회 각각)
- `--speed`, `--settle`
- `--no-pi` Pi 카메라가 없어도 D435만 저장
- `--auto-start`, `--exit-when-done` (시뮬레이터/CI 시험용)

## 전제

- `controller_manager/switch_controller` 로 `joint_trajectory_controller` → `arm_command_controller` 전환을 한다.
  MoveIt 이 팔을 잡고 있으면 data-maker 가 전환한다. 끝나면 다시 trajectory 컨트롤러로 돌려놓는다.
- `arm/set_torque` 서비스가 있으면 토크를 켠다 (없으면 무시).
- Pi 카메라가 없으면 기본은 실패한다. `--no-pi` 로 D435만 저장할 수 있다.
- 실기에서 1.5 m 앞에 벽·사람이 있으면 충돌 감시가 먼저 멈춘다. 그때는 실패 로그에 현재 거리가 남는다.


## labeler (자동 라벨 + 수정)

```bash
./data-maker/labeler/setting-venv.sh      # 최초 1회 (torch/transformers 는 ml/.venv 재사용)
./data-maker/run-labeler.sh               # 내부: data-maker/labeler/run-labeler.sh
./data-maker/stop-labeler.sh              # 내부: data-maker/labeler/stop-labeler.sh
# → http://127.0.0.1:7860/
```

Grounding DINO · YOLO 로 bbox 초안을 잡고, 필요하면 SAM2/SAM 으로 박스를 다듬은 뒤
`<세션>/labels.jsonl`(ml/detector/train.py 형식)로 저장한다. 자세한 사용법은
[labeler/README.md](labeler/README.md).
