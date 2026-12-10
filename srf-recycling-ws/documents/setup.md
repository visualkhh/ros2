# 새 장비 설정 — PC · pa200 · pak

처음 받은 사람이 이 문서만 따라 하면 빌드 · AI 서버 · 시뮬 시험 · 실기 배포까지 되게 적는다.
네트워크 (Wi-Fi · 주소 · `/etc/hosts`) 는 [network.md](network.md).

| 장비 | 하는 일 | 필요한 것 |
|---|---|---|
| **PC** (개발) | 빌드 · 시뮬레이터 · 웹 viz · pak 크로스 빌드 · (필요하면) AI 서버 | 1 ~ 6 전부 |
| **pa200** (GPU 서버, RTX 5060) | 검출기 `:8768 /detect` · SmolVLA `:8766 /act` · 학습 | 1 · 2 · 4 · 5 · 6 (빌드는 안 해도 된다) |
| **pak** (로봇, Raspberry Pi 4) | 로봇 엔진만. **소스 없음** — PC 가 만든 바이너리를 받는다 | 7 |

코드는 git 으로만 옮긴다: PC 에서 고쳐 push → pa200 에서 `git pull`. pa200 · pak 에서 직접 고치지 않는다.

## 1. 준비 (PC · pa200, Ubuntu 24.04)

```bash
sudo apt install -y build-essential cmake ninja-build pkg-config git rsync curl \
  qt6-base-dev libgl1-mesa-dev libegl1-mesa-dev libx11-dev libxkbcommon-x11-0 libxcb-cursor0
curl -LsSf https://astral.sh/uv/install.sh | sh      # Python 3.12 는 uv 가 받아 온다
nvidia-smi                                            # GPU 장비: 드라이버가 떠야 한다 (pa200 · PC 둘 다 580 이상, CUDA 13 까지)
```
pak 크로스 빌드를 할 PC 는 Docker 도 필요하다 (`tools/cross/build-pi.sh` 가 이미지를 만든다).

## 2. 소스

```bash
git clone git@github.com:visualkhh/ros2.git && cd ros2
git submodule update --init srf          # srf 프레임워크 (srf-recycling-ws 가 ../srf 를 쓴다)
git submodule status                     # srf 앞에 - 나 + 가 없어야 한다
cd srf-recycling-ws
```
이 문서의 나머지 명령은 모두 `srf-recycling-ws/` 에서 돌린다.

## 3. 빌드 · 시험 (PC)

```bash
./build.sh            # robot + tools + simulator + viz-web
./run-tests.sh        # srf + 이 워크스페이스 시험
```

## 4. Python 환경 (venv) — 장비마다 한 번

venv 는 git 에 없다. 쓰는 일마다 따로 만든다 (torch · lerobot 버전이 서로 달라서).

| venv | 만들기 | 쓰는 곳 |
|---|---|---|
| `tools/.venv` | `./tools/setting-venv.sh` | 검출기 서버 `:8768` · 시뮬 도구 (`simulator/tools/*.py`) |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` | SmolVLA 학습 (`ml/vla/train-smolvla.sh`) · 추론 서버 `:8766` |
| `ml/.venv` | `./ml/setting-venv.sh` | 예전 VLM · 행동 헤드 학습 (`ml/vlm`, `ml/vla/train.py`) |
| `data-maker/labeler/.venv` | `./data-maker/labeler/setting-venv.sh` | bbox 라벨러 |

GPU 가 있으면 스크립트가 알아서 CUDA 판을 깐다 (`--cpu` 로 CPU 강제).

### 검출기 GPU — `tools/.ort-cuda12`

`tools/setting-venv.sh` 는 공식 배포판 **onnxruntime-gpu 1.26.0 (CUDA 12 용)** 을 `tools/.ort-cuda12` 에 따로 깐다 (우리가 만든 것이 아니다).

- 왜: 지금 받아지는 onnxruntime-gpu (1.32 ~) 는 CUDA 13 라이브러리를 찾는데, 같은 venv 의 torch 는 CUDA 12 라이브러리를 가져온다. 둘이 어긋나면 검출기가 오류 없이 **CPU 로 내려간다**.
- 어떻게 쓰나: `ml/common/devices.py` 의 `use_cuda12_onnxruntime()` 이 이 폴더가 있으면 먼저 쓰고, torch 가 가져온 CUDA 12 cuBLAS · cuDNN 을 미리 올린다. 없으면 아무 일도 안 한다.
- 예전에 만든 venv 에 이것만 더할 때:
  ```bash
  uv pip install --python tools/.venv/bin/python --target tools/.ort-cuda12 --no-deps onnxruntime-gpu==1.26.0
  ```
- 확인: 검출기를 띄운 뒤 `grep "detect_server\] v" artifacts/logs/detect_server.log` 가 `(CUDAExecutionProvider)` 여야 한다. `(CPUExecutionProvider)` 면 이 폴더가 없거나 드라이버가 안 뜬 것.

## 5. 모델 · 데이터 — git 에 없다, pa200 에서 가져온다

| 무엇 | 자리 | 크기 |
|---|---|---|
| 검출기 | `artifacts/models/detector/<v11 등>/detector.onnx` (가장 최근 폴더를 쓴다) | 수십 MB |
| SmolVLA 체크포인트 | `artifacts/ml/vla/runs/smolvla-v10/checkpoints/<step>/pretrained_model` | 하나에 869 MB |
| Hugging Face 캐시 (smolvla_base · SmolVLM2) | `artifacts/ml/hf-cache` (`HF_HOME`) | 2.8 GB |

```bash
R=pa200@pa200.local:khh/source/ros2/srf-recycling-ws
rsync -a $R/artifacts/models/detector/ artifacts/models/detector/
rsync -a $R/artifacts/ml/hf-cache/ artifacts/ml/hf-cache/
rsync -a $R/artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/ artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/   # 필요한 step 만
```
`artifacts/ml/*/runs/*/merged` 는 지우지 않는다 (예전 VLA 서버가 불러 쓴다).

## 6. AI 서버 띄우기 (pa200, 또는 시험용으로 PC)

```bash
./tools/run-detect.sh                     # 검출기 :8768 /detect   정지: ./tools/stop-detect.sh
curl -s http://127.0.0.1:8768/health

HF_HOME=$PWD/artifacts/ml/hf-cache HF_HUB_OFFLINE=1 ml/vla/.venv/bin/python ml/vla/serve_smolvla.py \
  --model artifacts/ml/vla/runs/smolvla-v10/checkpoints/020000/pretrained_model --port 8766   # SmolVLA :8766 /act
curl -s http://127.0.0.1:8766/health      # name · models (고를 수 있는 체크포인트)
```
- 두 서버 모두 GPU 를 쓴다 (검출기 수백 MB, SmolVLA 약 1.2 GB). 학습 (약 6.7 GB) 과 같이 돌리면 8 GB 가 빠듯하다.
- 모델 바꾸기는 viz 분리수거 탭의 "Detect 모델" · "VLA 모델" 에서 한다 (엔진 노드가 서버에 요청한다).

## 시뮬레이터로 시험 (PC)

```bash
SRF_MISSION_POLICY=vla-local SRF_RECYCLING_WS_DETECT_URL=http://127.0.0.1:8768/detect \
  build/srf_recycling_ws_simulator --port 9100 --seed 42
../srf/build/viz/web/srf_recycling_ws_viz_web --robot 127.0.0.1:9100 --port 8180   # 브라우저 http://127.0.0.1:8180 → 분리수거 탭
```
- 미션 정책: `artifacts/configs/policy/mission/*.yaml` — `default` (스크립트 집기) · `vla` (pa200 의 VLA) · `vla-local` (이 PC 의 VLA). 탭의 "미션 정책" 에서 골라도 된다.
- 시뮬 검출은 실기처럼 일부러 늦고 (최소 0.55 초) 가끔 놓친다 — `SRF_SIM_DETECT_LATENCY` · `SRF_SIM_DETECT_DROP` · `SRF_SIM_DETECT_FLIP`.

## 7. pak (로봇) 배포 — PC 에서

pak 에는 소스가 없다. PC 에서 크로스 빌드해 바이너리와 실행에 필요한 것만 `~/srf-robot` 에 놓는다.
```bash
./tools/cross/build-pi.sh      # Docker 로 arm64 빌드 (처음 한 번 pak 의 librealsense2 를 가져온다)
./tools/cross/deploy-pi.sh     # pak:~/srf-robot/srf-recycling-ws/ 로 (실행 중인 엔진은 다시 켜야 반영)
```
pak 의 엔진은 검출기를 `http://pa200.local:8768/detect` 로 부른다 — pak 의 `/etc/hosts` 에 pa200 이 있어야 한다 ([network.md](network.md)).

## 8. SmolVLA 학습 (pa200)

```bash
VERSION=v10 STEPS=20000 BATCH=16 nohup ./ml/vla/train-smolvla.sh > artifacts/logs/train-smolvla.log 2>&1 &   # ssh 가 끊겨도 계속 (pa200 에 tmux 없음)
# 시범 → LeRobot 변환 → 추가 학습, 2000 step 마다 artifacts/ml/vla/runs/smolvla-<버전>/checkpoints/<step>
```
시범 데이터 (`artifacts/datasets/vla/<버전>`) 는 PC 에서 시뮬로 만들어 rsync 로 보낸다 ([ml/vla/README.md](../ml/vla/README.md)).
