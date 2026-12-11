# ml — 로봇이 쓰는 AI 모델을 만드는 곳

**목표**: 로봇(Pi)이 손목 카메라 영상만 보고 ① 캔·페트·종이와 수거함을 찾고 ② 팔로 집게 한다.
모델은 무겁기 때문에 로봇이 아니라 **PC(GPU)의 HTTP 서버**에서 돌고, 로봇 엔진은 영상을 보내 답만 받는다.
이 폴더는 그 모델을 **만드는** 쪽(데이터 변환 → 학습 → 평가 → ONNX)이고, 서버는 `tools/` 에 있다.
개념(왜 이렇게 나눴나)은 [CONCEPTS.md](CONCEPTS.md).

## 한눈에 — 모델과 지금 쓰임

| 모델 | 입력 → 출력 | 학습 코드 | 서버 (포트) | 엔진에서 누가 부르나 |
|---|---|---|---|---|
| **검출기** (YOLO-OBB · YOLO-seg · CenterNet) | 영상 한 장 → 물체 상자 `[{category, label, bbox 0~1000, angle?}]` + AprilTag | `ml/yolo-obb/` · `ml/yolo-seg/` · `ml/detector/` | `tools/detect_server.py` (:8768) | `object_detector` 노드 (늘) |
| **VLA** (SmolVLA) | 손목 color + depth + 팔 상태 9 + 지시문 → 행동 묶음 `[v, w, j1~4, grip, done] × 50` | `ml/vla/` (lerobot) | `tools/vla_server.py` (:8766) | `vla_pilot` 노드 (정책 `pick.vla.enabled` 일 때) |
| **AI API 쥘 곳** (Claude · OpenCode) | 손목 영상 + 상태 JSON → 쥘 계획 JSON | 학습 없음 | `tools/cloude/cloude_ai_server.py` (:8769) | `mission_manager` (정책 `pick.planner.mode: claude` 일 때) |
| VLM (SmolVLM2 LoRA) | 영상 + 질문 → 글(JSON) | `ml/vlm/` | `tools/vlm_server.py` (:8766) | 없음 (서버·학습 코드만 남아 있다) |
| LLM (Ollama 게이트웨이) | 대화 → 글 | 학습 없음 | `tools/llm_server.py` (:8767) | 없음 |

- 근거: 엔진 노드는 `engine/nodes/{detect,mission,nav,status,vla}` 뿐이고, `:8767` · `/query` 를 부르는 코드는 engine·viz·tests 어디에도 없다.
- 기본 집기는 **스크립트 집기**다 (`artifacts/configs/policy/mission/default.yaml` 의 `pick.vla.enabled: false`, `pick.planner.mode: script`). VLA 와 AI API 는 고를 수 있는 다른 방법이고, 실패하면 스크립트 집기로 돌아간다 (`pick.vla.fallback: true`).
- 쓸 모델 이름은 `artifacts/configs/ml/model.json` (`{"detector": {"model": …}, "vla": {"model": "<run>/<step>"}}`) — viz 에서 고르면 노드가 이 파일을 고친다 (`engine/nodes/model_config.hpp`).

## 폴더

| 폴더 | 내용 |
|---|---|
| `common/` | `devices.py` (cuda → gpu(mps·rocm·directml) → cpu 폴백, onnxruntime 제공자), `smol.py` (SmolVLM2 로드·생성), `report.py` (학습 `metrics.csv` · `report.html`) |
| `detector/` | `train.py` — 직접 짠 CenterNet 식 검출기. **클래스 목록 `CLASSES` 의 정본** (YOLO 변환도 이것을 쓴다) |
| `yolo-obb/` | 회전 상자 YOLO (지금 기본 검출기) — [README](yolo-obb/README.md) |
| `yolo-seg/` | 윤곽(다각형) YOLO — `convert.py` · `train.py` (끝나면 `artifacts/models/detector/yolo_seg_<name>/` 에 바로 넣는다) |
| `vla/` | SmolVLA 집기 학습 (시범 → LeRobot → lerobot-train) + 옛 행동 헤드 코드 — [README](vla/README.md) · [VLA.md](vla/VLA.md) · [teacher.md](vla/teacher.md) |
| `vlm/` | SmolVLM2 LoRA 학습 — [README](vlm/README.md) · [VLM.md](vlm/VLM.md) · [CUDA.md](vlm/CUDA.md) |
| `llm/` | 문서만 — [README](llm/README.md) |
| `*.sh` (이 폴더 바로 아래) | `make-vlm-data.sh` · `train-vlm.sh` · `make-vla-data.sh` · `train-vla.sh` · `train-pipeline.sh` · `stop-*.sh` — `vlm/` · `vla/` 안 스크립트의 **옛 사본**이다. 예: `ml/make-vla-data.sh` 는 기본 `v3` 에 `--pick-only` 가 없다. 새로 돌릴 때는 `ml/vla/*.sh` · `ml/vlm/*.sh` 를 쓴다 |

## 학습 데이터는 어디서 오나

`ml/` 은 시뮬레이터 코드를 링크하지 않고 **결과 파일만** 읽는다.

| 데이터 | 만드는 것 | 형식 | 쓰는 곳 |
|---|---|---|---|
| 검출 데이터 | `simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) · data-maker 라벨러 (`data-maker/README.md`) | `<폴더>/{train,val,test}/labels.jsonl` + 이미지 (물체 `bbox` · `polygon` · `visible_ratio` · 지도 마커 `bin_*` · `tag_*`) | `ml/detector` · `ml/yolo-*/convert.py` · `ml/vlm/vqa.py` |
| VLA 시범 | `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`, 조교가 진실값으로 집는다) | `episodes.jsonl` + `episodes/<번호>/{rgb,depth_aligned}/*`, `steps.jsonl` (10 Hz) | `ml/vla/to_lerobot.py` |

## Python 환경 (venv 3개)

| venv | 만드는 법 | 무엇에 |
|---|---|---|
| `ml/.venv` | `./ml/setting-venv.sh [--cuda\|--cpu]` (+ YOLO 는 `./ml/yolo-obb/setup.sh` 로 ultralytics 추가) | 검출기 · VLM 학습, `ml/vla/train.sh` (옛 헤드) |
| `ml/vla/.venv` | `./ml/vla/setting-venv.sh` (uv, `lerobot[smolvla]==0.7.0`, torch 2.15.0 cu128) | SmolVLA 변환·학습, **VLA 서버** |
| `tools/.venv` | `./tools/setting-venv.sh [--cuda\|--cpu]` (CUDA 면 `tools/.ort-cuda12` 에 CUDA 12 용 onnxruntime-gpu 도) | 검출 · VLM · LLM 서버 |

VLA 만 따로인 까닭: lerobot 이 torch 버전을 묶어 버려 다른 학습 환경과 함께 둘 수 없다 (`ml/vla/setting-venv.sh` 주석).
AI API 서버(`tools/cloude`)는 표준 라이브러리만 쓴다 — `tools/.venv` 가 없으면 `python3` 로 돈다 (`tools/run-cloude.sh:8-9`).

## 서버 실행 · 정지

| 서버 | 포트 · 주요 경로 | 켜기 / 끄기 | 로그 |
|---|---|---|---|
| 검출 | :8768 `POST /detect/<모델>` | `./run-ai-servers.sh` (= `./run-detect-server.sh`) / `./stop-detect-server.sh` | `artifacts/logs/detect_server.log` |
| VLA | :8766 `POST /act/<run>/<step>` · `/load/<run>/<step>` | `./run-vla-server.sh [<run>/<step>]` / `./stop-vla-server.sh` | `artifacts/logs/vla_server.log` |
| AI API | :8769 `POST /<provider>/{llm,vlm,vla}` | `./tools/run-cloude.sh` / `./tools/stop-cloude.sh` (최상위 래퍼 없음) | `artifacts/logs/cloude_ai_server.log` · `cloude_usage.jsonl` |
| VLM | :8766 `POST /query` | `./run-vlm-server.sh` / `./stop-vlm-server.sh` | `artifacts/logs/vlm_server.log` |
| LLM | :8767 `POST /api/chat` | `./run-llm-server.sh` / `./stop-llm-server.sh` | `artifacts/logs/llm_server.log` |

- `./run-ai-servers.sh` 는 **검출 서버 하나만** 켠다 (분리수거 미션이 늘 쓰는 것). `./stop-ai-servers.sh` 는 VLA → VLM → 검출 → LLM 을 끈다 (AI API 는 안 끈다).
- `./status-ai-servers.sh [llm] [detect] [vlm] [vla]` — 이름을 안 주면 detect 만, 각 서버의 `GET /health` 를 보여 준다.
- **VLM 과 VLA 는 둘 다 8766** 이라 한 PC 에서 같이 못 켠다. VLA 포트는 `SRF_RECYCLING_WS_VLA_PORT` 로 바꿀 수 있다.
- 켜는 스크립트는 `nohup` 으로 띄우고 PID 를 `artifacts/run/<이름>.pid` 에 둔다. 끄는 스크립트는 PID 파일 → 없으면 그 포트를 듣는 프로세스를 찾아 끈다.
- 공통 환경변수: `SRF_RECYCLING_WS_AI_BIND` (기본 `0.0.0.0` — 로봇이 LAN 으로 붙는다), `SRF_RECYCLING_WS_AI_DEVICE` (`auto|cuda|gpu|mps|cpu`), `SRF_RECYCLING_WS_AI_PYTHON`.
- 서버 로그 한 줄 형식은 `tools/server_log.py`: `시각 [서버] REQUEST|RESPONSE|ERROR|EVENT {json}`, 영상 base64 는 길이만 남긴다.
- 그 밖의 도구: `tools/gripper-mask/` — 손목 화면에 비치는 그리퍼 자리를 재어 검출 무시 영역 JSON (`artifacts/configs/detector/{real,sim}_realsense_gripper_ignore_mask.json`) 을 만든다 (`make_mask.py` 맨 위 주석에 순서).

## 산출물 위치

| 폴더 | 무엇 |
|---|---|
| `artifacts/datasets/…` | 학습 데이터 (검출 · VLA 시범 · LeRobot 변환본 · VLM 질문답) |
| `artifacts/ml/<detector\|yolo-obb\|yolo-seg\|vla\|vlm>/runs/<이름>/` | 학습 결과 (체크포인트 · 그림 · `test.txt` · ONNX) |
| `artifacts/models/detector/<이름>/` | **검출 서버가 읽는 모델**: `detector.onnx` + `classes.json` (`classes` · `width` · `height` · `format` · `description`) + `test.txt` |
| `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/` | **VLA 서버가 읽는 모델** (`model.safetensors` 가 있는 것만 목록에 나온다) |
| `artifacts/models/vlm/<이름>/` | VLM 서버가 고를 수 있는 ONNX 폴더 (`decoder_model_merged.onnx` 가 있는 것) |
| `artifacts/ml/hf-cache` · `artifacts/ml/vlm/hf-cache` | Hugging Face 캐시 (VLA · VLM) |

모델 파일은 PC 서버만 읽는다. 로봇(Pi)에는 복사하지 않는다 — 엔진은 HTTP 로 묻기만 한다.
**학습 전에는 같은 GPU 를 쓰는 서버를 끈다** (`./stop-ai-servers.sh`).
