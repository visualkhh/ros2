# 새 장비 설정 — PC · pa200 · pak

목표: 처음 받은 사람이 이 문서만 따라 하면 **빌드 · AI 서버 · 시뮬 시험 · 로봇 배포**까지 되게 한다.
주소 · 무선은 [network.md](network.md). 명령은 모두 `srf-recycling-ws/` 에서 돌린다.

| 장비 | 하는 일 | 할 절차 |
|---|---|---|
| **PC** (개발, Linux 또는 macOS) | 빌드 · 시뮬레이터 · 웹 Viz · data-maker · pak 크로스 빌드·배포 · (필요하면) AI 서버 | 1 ~ 7 |
| **pa200** (GPU 서버) | 검출기 서버 `:8768` · VLA 서버 `:8766` · 학습 | 1 · 2 · 4 · 5 · 6 (빌드는 안 해도 된다) |
| **pak** (로봇, Raspberry Pi) | 로봇 엔진만. **소스가 없다** — PC 가 크로스 빌드한 바이너리를 받는다 | 7 (PC 에서 한다) |

왜 pak 에 소스를 두지 않나: Pi 에서 빌드하면 느리고, 고친 코드가 장비마다 갈라진다. 코드는 PC 에서 고쳐 git 으로 옮기고(pa200 은 `git pull`), pak 은 PC 가 만든 결과물만 받는다.

## 1. 준비 (Ubuntu 24.04 기준)

```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git rsync curl \
  qt6-base-dev libgl1-mesa-dev libegl1-mesa-dev libx11-dev libxkbcommon-x11-0 libxcb-cursor0
curl -LsSf https://astral.sh/uv/install.sh | sh      # venv 스크립트가 uv 를 쓴다 (ml/vla 는 uv 필수)
```

- CMake 3.25 이상, C++20 컴파일러 (`CMakeLists.txt`). CMake 4 면 `build.sh` 가 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` 를 알아서 붙인다.
- 시뮬레이터 · data-maker 는 Qt6 Widgets 가 있어야 한다 (`build.sh` 가 `pkg-config Qt6Widgets` 로 확인).
- D435 를 쓰는 로봇 빌드는 librealsense2 + libjpeg 가 있을 때만 카메라를 넣는다 (없으면 카메라 없이 빌드).
- pak 크로스 빌드를 할 PC 는 **Docker** 가 필요하다 (`tools/cross/build-pi.sh`).
- GPU 장비는 `nvidia-smi` 가 떠야 한다. venv 스크립트가 이것으로 CUDA 판을 고른다.
- macOS 도 빌드된다. 결과물은 `build/` 대신 `build-mac/` 에 생긴다 (`paths.sh`).

## 2. 소스

```bash
git clone git@github.com:visualkhh/ros2.git && cd ros2
git submodule update --init srf          # srf 프레임워크 — srf-recycling-ws 는 ../srf 를 쓴다
cd srf-recycling-ws
```

## 3. 빌드 · 시험 (PC)

```bash
./build.sh            # PC: robot + tools + simulator + viz-web   (Pi 에서 돌리면 robot + tools)
./run-tests.sh        # srf + 이 워크스페이스 시험
```

| `./build.sh <대상>` | 만드는 것 |
|---|---|
| `robot` | `srf_recycling_ws_real` (로봇 엔진) |
| `simulator` (PC) | `srf_recycling_ws_simulator` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` |
| `viz-web` (PC) | `srf_recycling_ws_viz_web` (→ `../srf/build/viz/web/`) |
| `data-maker` (PC) | `srf_recycling_ws_data_maker` |
| `data-engine` | `robot` 과 같다 (data-maker 프로필은 같은 바이너리를 `--profile data-maker` 로 쓴다) |
| `tools` | `srf` 명령 (bag · topic) |
| `tests` | 시험 바이너리 |

빌드 폴더: Linux `build/` · `../srf/build/`, macOS `build-mac/` · `../srf/build-mac/`. 병렬 수 `SRF_RECYCLING_WS_JOBS`, 빌드 전 `git pull` 은 `SRF_RECYCLING_WS_PULL=1`.

## 4. Python 환경 (venv) — 장비마다 한 번

venv 는 git 에 없다. 쓰는 일마다 따로 만든다 — torch · lerobot 버전이 서로 달라 한 venv 에 못 넣는다.

| venv | 만들기 | 쓰는 곳 |
|---|---|---|
| `tools/.venv` | `./tools/setting-venv.sh` (`--cpu` · `--cuda`) | 검출기 서버 `tools/detect_server.py` `:8768` |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv 필수, lerobot 0.7.0 · torch 2.15.0 cu128) | VLA 서버 `tools/vla_server.py` `:8766` · SmolVLA 학습 `ml/vla/train-smolvla.sh` |
| `ml/.venv` | `./ml/setting-venv.sh` (`--cpu` · `--cuda`) | 검출기 학습 `ml/detector/train.py` · 시뮬 데이터 정리 (`engine-simulator-detector/run.sh`) · `make-vlm-data.sh` |
| `data-maker/labeler/.venv` | `./data-maker/labeler/setting-venv.sh` | bbox 라벨러 (torch 는 `ml/.venv` 것을 빌려 쓴다 — `ml/.venv` 를 먼저 만들면 디스크를 아낀다) |

### 검출기 GPU — `tools/.ort-cuda12`

목표: 검출기가 GPU 로 돈다. 지금 받아지는 onnxruntime-gpu 는 CUDA 13 을 찾는데 같은 venv 의 torch 는 CUDA 12 라서, 그대로 두면 오류 없이 **CPU 로 내려간다.**
그래서 `tools/setting-venv.sh` 는 CUDA 일 때 onnxruntime-gpu **1.26.0 (CUDA 12 용)** 을 `tools/.ort-cuda12` 에 따로 깐다.
`ml/common/devices.py` 의 `use_cuda12_onnxruntime()` 이 이 폴더가 있으면 먼저 쓴다 (git 에 없다 — 장비마다 깐다).

```bash
# 예전 venv 에 이것만 더할 때
uv pip install --python tools/.venv/bin/python --target tools/.ort-cuda12 --no-deps onnxruntime-gpu==1.26.0
```

CPU 로 내려가면 `artifacts/logs/detect_server.log` 에 `[detector] … 실행 실패 → cpu` 가 찍힌다.

### (선택) AI API 게이트웨이 — `tools/cloude`

집기 방식 `cloude-ai`(viz VLA 패널)를 쓸 PC 만: `cp tools/cloude/.env.example tools/cloude/.env` 로 키 · 모델 · 시간당 상한을 넣고 `./tools/run-cloude.sh` (`:8769`, 정지 `./tools/stop-cloude.sh`).
`tools/.venv` 가 없으면 시스템 `python3` 으로 돈다.

## 5. 모델 · 데이터 — git 에 없다, 있는 장비에서 가져온다

| 무엇 | 자리 | 누가 읽나 |
|---|---|---|
| 검출기 | `artifacts/models/detector/<이름>/detector.onnx` (+ `classes.json` …) | `tools/detector.py` — `detector.onnx` 가 있는 폴더가 고를 수 있는 모델 |
| SmolVLA 체크포인트 | `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model` | `tools/vla_server.py` — 모델 이름은 `<run>/<step>` |
| Hugging Face 캐시 | `artifacts/ml/hf-cache` | `tools/run-vla.sh` 가 `HF_HOME` 으로 쓴다 (`HF_HUB_OFFLINE=1`) |
| 쓸 모델 선택 | `artifacts/configs/ml/model.json` (git 에 있다) | 엔진 — viz 에서 고르면 로봇이 고친다 |
| SAM 체크포인트 (라벨러) | `artifacts/models/sam2/…` · `artifacts/models/sam/…` | [labeler README](../data-maker/labeler/README.md) |

```bash
R=pa200@pa200.local:<pa200 의 srf-recycling-ws 경로>
rsync -a $R/artifacts/models/detector/ artifacts/models/detector/
rsync -a $R/artifacts/ml/hf-cache/ artifacts/ml/hf-cache/
rsync -a $R/artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/ artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/   # 필요한 step 만
```

지금 `model.json`: 검출기 `yolo_obb_sim_v3` · VLA `smolvla-v10/020000`. 이 이름의 폴더가 서버 장비에 있어야 한다.

## 6. AI 서버 띄우기 (pa200, 또는 시험용으로 PC)

```bash
./run-ai-servers.sh            # 검출기 :8768 (= tools/run-all.sh → tools/run-detect.sh)   정지 ./stop-ai-servers.sh
./run-vla-server.sh            # VLA :8766 (= tools/run-vla.sh, 모델은 엔진이 /load 로 올린다)   정지 ./stop-vla-server.sh
./status-ai-servers.sh         # 검출기 상태 (VLA 까지: ./tools/ai-sidecars.sh status detect vla)
curl -s http://127.0.0.1:8768/health      # models · loaded
curl -s http://127.0.0.1:8766/health      # models (<run>/<step>) · loaded · loading
```

- 서버는 `0.0.0.0` 에 붙는다 (`SRF_RECYCLING_WS_AI_BIND`). VLA 포트는 `SRF_RECYCLING_WS_VLA_PORT`. 로그 `artifacts/logs/*.log`, pid `artifacts/run/*.pid`.
- 검출기 서버에는 기본 모델이 없다. 부르는 쪽이 `POST /detect/<모델>` 로 고른다 (엔진은 `model.json` · viz 에서 고른 것).
- 모델 바꾸기는 viz 의 Object Detector · VLA 패널(분리수거 탭에도 같은 줄)에서 한다. 엔진 노드가 서버에 요청하고 `model.json` 에 남긴다.

## 시뮬레이터로 시험 (PC)

```bash
./run-simulator-vizweb-ai.sh                 # 검출기 :8768 + 시뮬레이터 :9000 + 웹 Viz :8080 → http://localhost:8080/
./stop-simulator-vizweb-ai.sh
SRF_MISSION_POLICY=vla-local ./run-simulator-vizweb.sh     # 정책을 바꿔서 (검출기 서버는 따로)
```

- 시뮬레이터 검출기 주소는 `SRF_RECYCLING_WS_DETECT_URL` (기본 `http://127.0.0.1:8768/detect`).
- 미션 정책 `artifacts/configs/policy/mission/*.yaml`: `default`(스크립트 집기) · `vla`(pa200 VLA) · `vla-local`(이 PC 의 VLA `127.0.0.1:8766`). 기본은 `SRF_MISSION_POLICY` (없으면 `default`), viz 분리수거 탭에서도 고른다.
- 시뮬 검출은 실기처럼 늦고 가끔 놓친다: `SRF_SIM_DETECT_LATENCY`(0.55 s) · `SRF_SIM_DETECT_DROP`(0.30) · `SRF_SIM_DETECT_FLIP`(0.08).

## 7. pak (로봇) 배포 — PC 에서

```bash
./tools/cross/build-pi.sh      # Docker 로 arm64 빌드 (처음 한 번 pak 의 librealsense2 를 ~/.cache/srf-cross/pi 로 가져온다)
./tools/cross/deploy-pi.sh     # pak:~/srf-robot/srf-recycling-ws/ 로 — 실행 중인 엔진은 다시 켜야 반영
# 또는 한 번에: 커밋된 코드(origin/main)로 빌드 → 배포 → 엔진 다시 켜기 → 떴나 확인
./tools/cross/ship-pak.sh [ref]
```

- `PI_HOST`(기본 `pak`, ssh 이름) · `PI_ROOT`(기본 `/home/pak/srf-robot`). ssh 로 `pak` 에 비밀번호 없이 들어갈 수 있어야 한다.
- 배포되는 것: `build/srf_recycling_ws_real`(strip) · `bin/srf` · `engine/description/` · `artifacts/maps/`(이미 있는 파일은 안 덮음) · `artifacts/configs/`(pak 에서 고친 더 새 파일은 안 덮음) · `run.sh`.
- pak 에서 엔진 켜기: `cd ~/srf-robot/srf-recycling-ws && ./run.sh` (`ship-pak.sh` 는 로그를 `artifacts/logs/engine.log` 에 남기며 띄운다).
- `run.sh` 는 검출기를 `http://pa200.local:8768/detect` 로 부른다 (`SRF_RECYCLING_WS_DETECT_URL` 로 바꿈) → pak 에서 `pa200.local` 이 풀려야 한다 ([network.md](network.md)).
- 웹 Viz 는 PC 에서 `./run-viz-web.sh` (pak.local:9000 에 붙는다). `ship-pak.sh` 는 viz 가 바뀌었으면 끝에 알려 준다.

## 8. SmolVLA 학습 (pa200)

```bash
VERSION=v11 STEPS=20000 BATCH=16 nohup ./ml/vla/train-smolvla.sh > artifacts/logs/train-smolvla.log 2>&1 &   # ssh 가 끊겨도 계속
# 기본 VERSION=v11 (집기만 꼴). 옛 v10 꼴은 FORMAT=v10 을 붙인다. 시범 데이터: artifacts/datasets/vla/<VERSION>
```

체크포인트는 2000 step 마다 `artifacts/ml/vla/runs/smolvla-<버전>/checkpoints/<step>` 에 쌓이고, VLA 서버 `/health` 의 `models` 에 바로 보인다.
시범 데이터와 자세한 것은 [ml/vla/README.md](../ml/vla/README.md).
