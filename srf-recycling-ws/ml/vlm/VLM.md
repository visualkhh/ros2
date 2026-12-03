# VLM — 영상 + 상황 → 다음 step · 보이는 물체

SmolVLM2-500M(`HuggingFaceTB/SmolVLM2-256M-Video-Instruct`)을 시뮬레이터가 자동으로 만든 라벨로 LoRA 미세조정한다.
입력은 **이미지 한 장 + 글**, 출력은 **글(JSON)** 이다. 로봇 센서 원본은 넣지 않고 엔진이 요약한 글만 넣는다.

## 1. 엔진에서 하는 일

| 엔진 action | 무엇을 | 모델을 쓰나 |
|---|---|---|
| `vlm/step` | task + 영상 + 로봇 상태 + 이력 → step 목록. coordinator 는 **첫 step 만** 실행하고 매번 다시 묻는다 | `step_policy=model` 일 때만. 기본 `rule` 은 규칙 `ai::rule_steps` |
| `vlm/detect` | 영상 → 보이는 물체 `[{category,label,bbox}]` → 깊이로 3D 위치 | **항상** 모델 |

- `step_policy=model` 에서 답이 JSON 이 아니거나 어휘 밖이면 vlm 노드가 규칙으로 대신한다 (`source=rule_fallback`, job 에 fallback 이벤트).
  coordinator 는 같은 step 이 3번 연달아 실패하면 task 를 멈춘다. 환경변수 `SRF_RECYCLING_WS_STEP_POLICY=rule|model`.
- **step 어휘**: navigate(marker) · pick(category,bbox) · place(bin) · press(button) · turn(degrees) · wait(seconds) · done(reason) · fail(reason).
  정본은 `engine/nodes/ai/vocabulary.cpp` (LLM 어휘·VLA 지시문과 같은 표). 검증 step 은 따로 없다 — 끝나면 새 영상 + 결과 이력으로 다시 묻는다.
- **물체 3D 위치** (`vlm.cpp find_object`): VLM bbox 는 믿지 못하므로(§6) bbox 로 "어느 덩어리인지"만 고르고, 바닥 위 1.5~25 cm 로 솟은 깊이 덩어리의 중심을 쓴다.
- **fixtures**: `vlm/detect`(탐사·주기 관찰)는 물체 질문 뒤에 fixtures 질문을 한 번 더 한다 (규칙 정책의 물체 고르기는 건너뜀). 바구니는 솟은 덩어리 → 없으면 앞면 깊이, 매트는 바닥 깊이로 3D 위치를 구해 `vlm/objects` 의 `fixtures` 로 낸다.
- **주기 관찰**: vlm 노드가 5 초마다(`observe_period`, 0=끔, 작업 중엔 건너뜀) 스스로 detect 해서 래치 토픽 `vlm/objects` 를 낸다. 탐사는 3 초마다 `vlm/detect` 를 부른다.
  이 토픽을 `ObjectMarkers` 노드가 받아 지도 마커로 유지한다 (§5).
- 서버: `tools/vlm_server.py`(:8766) — `/query` 로 이미지+질문을 받아 글을 돌려준다. ONNX 를 쓰고 `artifacts/models/vlm/<이름>` 폴더를 `/model`·`vlm/model`·viz 패널로 바꾼다. 로그 `artifacts/logs/vlm_server.log`.

## 2. 과제 4가지 (v7 부터 fixtures 추가)

| 과제 | 질문 | 답 |
|---|---|---|
| **step** | `ai::step_prompt` 가 만든 글: `Task: sort target=can` · `Steps: navigate(marker) pick(category,bbox) …` · `Robot: near=work_mat_approach holding=none` · `Bins: …` · `History: …` · `What are the next steps? Reply in JSON.` | `{"steps":[{"step":"pick","category":"can","bbox":[x0,y0,x1,y1]},{"step":"navigate","marker":"bin_can_approach"},{"step":"place","bin":"bin_can"}]}` |
| **detect** | `List every object you can see on the work mat in JSON.` | `[{"category":"pet","label":"small_tea","bbox":[..]}, ...]` (왼쪽부터) |
| **fixtures** (v7) | `List every bin and the work mat you can see in JSON.` (맥락은 항상 `none`) | `[{"name":"bin_can","bbox":[..]},{"name":"work_mat","bbox":[..]}]` — 지도 없이 탐사해도 회수통·매트 위치를 알게 |
| **where** | `Where is the can bin? Reply in JSON.` | `{"name":"bin_can","visible":true,"bbox":[..]}` |

- bbox 는 글자다: 이미지 크기에 대한 0~1000 정수 `[x0,y0,x1,y1]`.
- 질문 앞에 **맥락 한 줄**: 지금 화면 안에 있는 지도 마커(매트·바구니·호출 패널·버튼)의 상자 (`Map markers in view: …`). 엔진 `marker_context` 가 지도 마커 + TF + 카메라 화각으로 똑같이 만든다 — 형식이 한 글자라도 다르면 학습한 것을 못 쓴다.
  지도 없이 탐사할 때는 마커가 없다는 맥락이 들어가고, v6 은 그런 샘플도 학습했다.
- 지시 문장은 영어 고정 템플릿이다 (작은 모델은 한국어가 약하다). 사람의 한국어는 LLM 이 task 로 바꾼다.
- 질문·정답 글은 **엔진과 같은 C++ 함수**(`ai::step_prompt`, `ai::rule_steps`)가 데이터 공장에서 만든다. 학습과 실행의 글이 어긋날 수 없다.

## 3. 데이터 공장

`simulator/tools/dataset.cpp` (`srf_recycling_ws_dataset`, 헤드리스, ≈0.16 s/장) → `ml/vlm/vqa.py` → 질문·답 jsonl.

- 장면은 무작위: 유형(정상·다수·모호·부재), 지시 대상, 물품 수·자세·종류, 방해물, 사람·지게차, 로봇 위치(매트를 봄 70 % · 바구니 앞 20 % · 아무 데 10 %), 팔 자세, 조명, 잡음.
- 로봇 자세의 30 % 는 매트 접근 자세, 10 % 는 바구니 접근 자세 (Nav 가 데려다 놓은 자리 ± 오차).
- 이력은 처음 · 집기 실패 · 다시 보기 · 한 개 넣고 돌아옴 등으로 섞는다.
- 정답은 **그 이미지에서 실제로 보이는 것**으로 만든다: 물체 ID 버퍼 픽셀 ≥ `--min-pixels`, 가려지지 않은 비율 ≥ 0.3. 그래서 가림·화면 밖이 정답에 반영된다.
- step 정답 = 규칙 정책: 매트 앞이면 보이는 대상 중 화면 아래(가까운) 것을 pick, 쥐었으면 그 바구니로 이동·place, 바구니가 차면 비우기 버튼 또는 fail, 안 보이면 두 번 더 보고 done absent.
- `labels.jsonl` 한 줄 = 이미지 하나: 카메라 파라미터, 로봇·팔, 장면, 물체마다 종류·변형·누움·좌표·`bbox`(보이는 부분)·`visible_ratio`, 지도 마커·구역의 투영 상자, `steps`(step 샘플).

| 버전 | train / val / test (이미지 → 샘플) | 비고 |
|---|---|---|
| v5 | 4000 / 300 / 300 → 12421 / 923 / 934 | step 과제 첫 학습 |
| v6 | 〃 | + 지도 마커가 안 보이는 장면(탐사) 샘플 |

train·val·test 는 시드를 달리해 장면이 안 겹친다. 위치: `artifacts/datasets/vlm/<VERSION>/` (`train/ val/ test/` 이미지 + `*.jsonl`).

## 4. 학습 · 평가 · 내보내기

```bash
./ml/setting-venv.sh && ./ml/make-vlm-data.sh && VERSION=v6 ./ml/train-vlm.sh     # 데이터 → 학습 → test → ONNX
```

- **학습** (`train.py`): 비전 인코더·커넥터는 얼리고 언어 모델 attention(q/k/v/o)에만 LoRA (rank 16). 손실은 **답 토큰에만**. 4 에폭, batch 6, bf16. 에폭·step 마다 체크포인트(이어 학습), `metrics.csv` + `report.html`(자동 새로고침)에 손실·검증 손실·판단 정답률.
  끝나면 LoRA 를 합친 `merged/`. GPU 메모리가 모자라면 AI 서버부터 멈춘다.
- **평가** (`evaluate.py`, 발제 지표): 유형별 **최초 판단 정답률** — 첫 step 이 이름과 대상(marker·bin·button·category·reason)까지 같은가. 그 밖에 pick bbox IoU≥0.5, detect 정밀도·재현율(종류 같고 IoU≥0.5), where 보임 판단·IoU.
  `--records` 로 회차마다 이미지·질문·정답·원출력·판정을 남긴다. 최종 점수는 test 만, 고치는 동안은 val.
- **ONNX** (`export_onnx.py`): 공식 SmolVLM2 와 같은 3개 파일·같은 입출력 — `vision_encoder` · `embed_tokens` · `decoder_model_merged`(KV 캐시). `--check` 로 torch 와 ONNX 가 **글자까지 같은 답**인지 확인한다.
  생성 루프: 이미지·프롬프트 → vision_encoder → embed_tokens → `<image>` 자리에 image_features → decoder 를 한 토큰씩(greedy) → `<end_of_utterance>`.

## 5. 결과 (test 934 샘플, RTX 5060 Laptop, ≈1 s/샘플)

| | v5 | **v6** |
|---|---|---|
| JSON 파싱 | 86.1 % | **100 %** |
| 다음 step 전체 | 89.2 % | 88.9 % |
| navigate | 98.4 | 98.4 |
| pick | 81.5 | 83.1 |
| place | 100 | 100 |
| wait | 64.7 | 60.8 |
| fail | 0/3 | 0/3 |
| pick bbox IoU≥0.5 | 5.7 % | 1.9 % |
| 검출 정밀도 / 재현율 | 3.2 / 3.2 % | 4.0 / 4.7 % |
| where 보임 판단 / IoU≥0.5 | 91.7 / 100 % | 90.7 / 69.8 % |

- v5 의 JSON 실패는 detect 답이 토큰 상한(128)에 잘려서였다. 상한을 384 로 올리고 v6 으로 다시 학습했다.
- 지도 마커가 없는 장면에서 검출 12/12 (v6).
- 규칙 정답과의 일치율이지 **로봇이 일을 해내는 비율이 아니다**. `step_policy=model` 로 실제 분리수거를 같은 시드 여러 번 돌려 규칙과 비교한 결과는 아직 없다.

## 6. 알고 있는 한계

- **bbox 가 못 쓸 수준이다** (IoU 2~6 %, 검출 4 %). 256M 모델이 좌표를 글자로 내기 어렵다. 그래서 위치는 깊이 덩어리로 구하고 bbox 는 후보 고르기에만 쓴다. 한계: 고른 덩어리가 VLM 이 말한 물체와 다른 물체일 수 있다.
- **종류·라벨 환각**: 같은 물체를 can/other/unknown 으로 오간다. ObjectMarkers 가 같은 자리 득표로 누른다. 마커 검증은 "있나 없나"만 보고 종류는 검증하지 않는다.
- wait 60 %, fail 0/3 — 드문 step 은 못 배웠다 (fail 은 3개뿐). press 는 테스트에 없다.
- 시뮬 영상만으로 학습했다. 실물 평가 세트 없음. 시뮬 성공은 실물 성공에 합산하지 않는다.

## 7. ObjectMarkers — VLM 이 본 물체를 지도 마커로

**바구니·매트** (`fixtures`): 같은 노드가 `bin_can`·`bin_pet`·`bin_paper`·`work_mat` 마커(kind drop/pick, `owner=object_marker`, `dynamic=true`)와 `<이름>_approach` 접근 자세(바구니 0.42 m · 매트 0.70 m 앞, 처음 본 로봇 쪽에서 시설을 바라봄)를 만든다. 자리가 0.3 m 넘게 바뀌면 따라가고, 바구니는 깊이로 4번 못 보면 지운다(매트는 평평해서 깊이로 확인할 수 없어 지우지 않는다). 지도에 원래 있던(owner 없는) 같은 이름 마커는 건드리지 않는다. 그래서 지도 없이 탐사한 뒤에도 "분리수거해"가 갈 곳을 안다.

물체:

`engine/nodes/object_marker` 는 탐사(SLAM)든 지도에서 위치 추정이든 **항상** 돈다. `vlm/objects` 를 받아 `map_marker/upsert` · `map_marker/remove` 서비스만 부른다 (`markers.yaml` 을 쓰는 건 `map_marker` 하나).

- 마커: `seen_<종류>_<번호>`, `kind=dynamic`, `owner=object_marker`, `persistent=true` (마지막 위치를 지도에 남긴다). 자기가 만든(owner 가 자기인) dynamic 마커만 검증한다.
- 같은 자리(0.15 m 안, 종류가 달라도)면 같은 물체: 위치는 이동 평균, 종류는 많이 본 쪽.
- **깊이로 직접 확인** (2 Hz): 마커가 화면 안(0.3~1.6 m)이면 그 자리를 깊이 이미지에서 본다. 솟은 덩어리가 12 cm 안에 있으면 확인하고 위치를 절반쯤 덩어리 쪽으로 옮긴다. 없으면 `depth_missed++`, **4번 연속이면 지운다**. 깊이값이 절반 이상 비면(가림·반사) 판단을 보류한다.
- 깊이가 한 번도 안 들어오면 VLM 이 3번 못 잡을 때 지운다 (대체 경로).
- 알려진 문제: 시뮬레이터 시험에서 마커 위치가 `recycling/truth` 와 많이 달랐다 (실제 물체인지 좌표계 어긋남인지 아직 모른다).

## 물체 검출은 검출기가 한다 (2026-12-02, v9/v10)

VLM(SmolVLM2-500M)이 글자로 내는 bbox 는 v9 평가에서 검출 정밀도 4 % · 재현율 6 % · pick IoU 0 % 였다 (종류는 맞히고 위치가 엉뚱하다).
Pi 카메라에는 depth 가 없어 bbox 가 곧 위치라서 못 쓴다. 그래서 같은 데이터셋으로 작은 CenterNet 검출기(`ml/detector/train.py`, 3.3 M)를 학습했다:
test 정밀도 88 % · 재현율 85 % (IoU≥0.5, 종류까지). `tools/vlm_server.py` 가 "List every object you can see…" 질문에만 검출기(`artifacts/models/detector/<최신>`)로 답하고,
나머지(step)는 VLM 이 한다 (다음 step v9 test 96 %). 엔진은 모델이 고른 step 이 pick 이면 bbox 를 검출 결과로 바로잡고(`model+detector`),
모델이 wait(look_again)/done(absent)만 하는데 검출기가 물체를 보면 규칙의 선택으로 대신한다. 아무것도 안 보이면 규칙이 제자리에서 72° 씩 돌며(5번) 찾는다.
- 학습: `ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/vlm/vN --out artifacts/ml/detector/runs/vN` → ONNX 를 `artifacts/models/detector/vN` 에 복사.
- 끄기: `SRF_RECYCLING_WS_DETECTOR=0` (VLM 이 detect 에도 답한다).
