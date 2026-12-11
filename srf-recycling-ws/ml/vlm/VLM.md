# VLM — 영상 + 질문 → 글(JSON)

**목표**: 사진 한 장과 영어 질문을 받아 "무엇이 어디 보이나" 를 JSON 글로 답하는 작은 시각-언어 모델.
작은 공개 모델(SmolVLM2-500M)을 처음부터 만들지 않고, 시뮬레이터가 자동으로 만든 정답으로 조금만 고쳐(LoRA) 우리 물품을 알아보게 한다.

## 0. 지금 위치

- **엔진은 VLM 을 부르지 않는다.** 엔진 노드는 `engine/nodes/{detect,mission,nav,status,vla}` 이고 `/query` 를 부르는 코드가 없다.
- 물체 찾기는 **검출기**(`ml/yolo-obb`, `tools/detect_server.py`)가 한다. 까닭: VLM 이 글자로 내는 bbox 는 IoU 가 낮아 위치로 쓰기 어렵고(`ml/detector/train.py` 주석: IoU 2~6 %), 검출기는 작고 빨라 CPU 로도 돈다.
- 그래서 이 폴더는 "영상 + 글" 질문이 다시 필요할 때 쓸 수 있게 남겨 둔 학습·서버 코드다. 큰 상용 모델에 영상 질문을 하는 길은 따로 있다: `tools/cloude` 의 `POST /<provider>/vlm`.

## 1. 학습 방법

| 항목 | 값 (근거) |
|---|---|
| 베이스 | `HuggingFaceTB/SmolVLM2-500M-Video-Instruct` (`ml/common/smol.py BASE_MODEL`) |
| 고치는 곳 | 언어 모델의 q/k/v/o · gate/up/down 에 LoRA (rank 16, alpha 32, dropout 0.05). 비전 인코더는 그대로 (`train.py:159-162`) |
| 손실 | 답 글자(토큰)에만 — 질문 쪽은 `-100` 으로 가린다 |
| 보고서 | `<out>/metrics.csv` 에 쌓고 `<out>/report.html` 을 계속 다시 쓴다 (`ml/common/report.py`) |
| 이어 학습 | `--resume auto`: 중간 체크포인트 · 끝난 에폭 다음부터 |

## 2. 데이터와 과제

`simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`) 가 장면·로봇 자세·카메라·조명을 무작위로 바꿔 찍고 정답을 붙인다 (`labels.jsonl`: 물체 bbox · polygon · 보이는 비율 · 지도 마커 상자).
`vqa.py` 가 이것을 질문·답으로 바꾼다.

| 과제 | 질문 | 답 |
|---|---|---|
| **detect** | `Map markers in view: …` 한 줄 + `List every object you can see on the work mat in JSON.` | `[{"category","label","bbox":[x0,y0,x1,y1]}]` (왼쪽부터, 0~1000 정수) |
| step | 라벨에 `steps` 가 있을 때만 | 지금 `dataset.cpp` 는 `steps` 를 쓰지 않는다 → **detect 과제만 나온다** (`vqa.py` 가 경고를 찍는다) |

- 보이는 비율 0.3 미만인 물체는 "보인다" 고 치지 않는다 (`MIN_RATIO`).
- 맥락 줄 `Map markers in view:` 는 40 % 확률로 `none` 으로 바꾼다 — 지도 없이도 물체를 보게.
- bbox 를 0~1000 정수로 쓰는 까닭: 해상도가 달라도 같은 글자(토큰)가 되게.

## 3. 서버 — `tools/vlm_server.py` (:8766, `tools/.venv`)

| 경로 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "model": 라벨, "name", "models": [고를 수 있는 ONNX 폴더]}` |
| `GET /models` · `GET /` | 목록 JSON · 고르는 페이지 |
| `POST /query` | `{"image_b64", "encoding": jpeg\|png\|rgb8\|bgr8, "width", "height", "question"}` → `{"ok", "answer"}` |
| `POST /model` | `{"name"}` → `artifacts/models/vlm/<name>` 의 ONNX 로 바꾼다 |

- 질문에 `List every object you can see` 가 들어 있으면 VLM 대신 **검출기**가 답한다 (`artifacts/models/detector/` 에서 가장 최근 폴더, `SRF_RECYCLING_WS_DETECTOR=0` 이면 끔, `SRF_RECYCLING_WS_DETECTOR_DIR` 로 지정).
- 켜기: `./run-vlm-server.sh`. 모델 고르는 순서 (`tools/run-vlm.sh`): `SRF_RECYCLING_WS_VLM_ONNX` → `SRF_RECYCLING_WS_VLM_NAME` (= `artifacts/models/vlm/<이름>`) → `artifacts/models/vlm/` 에서 가장 최근 ONNX 폴더 → `artifacts/ml/vlm/runs/v3/onnx` → torch `artifacts/ml/vlm/runs/v3/merged` (`SRF_RECYCLING_WS_VLM_MODEL`).
- VLA 서버와 같은 8766 을 쓴다 — 한 PC 에서 같이 못 켠다.

## 4. 한계

- 시뮬 영상으로만 배운다. 실물 사진 평가 세트가 없다.
- 글자로 내는 bbox 는 위치로 믿기 어렵다 (§0).
- step 과제를 만들던 데이터 경로(`ai::step_prompt` · `ai::rule_steps`, `data-maker/make-vlm-data.sh` 의 `srf_recycling_ws_real_steps`)는 지금 빌드에 없다.
