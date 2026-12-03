# data-maker labeler

data-maker가 저장한 세션(`artifacts/data-maker/session_...`)을 열어 **bbox 라벨**을 달는 도구다.
처음 보는 사진은 **Grounding DINO**(`IDEA-Research/grounding-dino-tiny`, transformers)가 자동으로 박스를 잡고,
사람이 박스를 옮기거나 크기를 고치고 클래스를 바꾼다.

- 브라우저 UI: 표준 라이브러리 `http.server`만 써서 서버를 띄운다 (Flask/Gradio 설치 불필요).
- 자동 라벨은 **초안**이다. 클래스 이름·가려진 물체·작은 태그는 사람이 고친다.
- 저장: `<세션>/labels.jsonl` — `ml/detector/train.py` 가 그대로 읽는 형식.
- 클래스 목록은 `ml/detector/train.py` 의 `CLASSES` 를 읽어 쓴다 (학습 클래스와 자동으로 맞춤).

## 실행

```bash
cd srf-recycling-ws
./data-maker/run-labeler.sh
# → http://127.0.0.1:7860/
```

`ml/vlm/.venv` 를 쓴다 (torch·transformers·torchvision·Pillow 가 이미 있다).
다른 파이썬을 쓰려면:

```bash
SRF_LABELER_PYTHON=/path/to/python ./data-maker/run-labeler.sh
# 필요 패키지: torch transformers>=4.38 torchvision Pillow numpy
```

첫 자동 라벨 때 모델을 내려받는다 (`IDEA-Research/grounding-dino-tiny`, 약 700MB).
Apple Silicon은 MPS, 없으면 CPU로 돈다. 모델 로딩은 첫 회 수십 초, 이미지당 1초 안팎(M1 실측 0.75s).

주소/루트 바꾸기:

```bash
./data-maker/run-labeler.sh --port 7861 --root artifacts/data-maker
```

## 쓰는 순서

1. 실행하면 `artifacts/data-maker` 아래 세션들이 자동으로 뜬다. 최신 세션이 먼저 선택된다.
   다른 곳이면 상단 **루트**에 경로를 넣고 **새로고침**.
2. 왼쪽에서 **카메라**(RealSense color / Pi color)와 **스텝**을 고른다.
3. 첫 사진은 라벨이 없으면 자동으로 Grounding DINO가 돌고, `자동 결과 저장`이 켜져 있으면 바로 저장된다.
4. **박스 그리기**: 빈 곳에서 드래그 → 새 박스. 박스 클릭 → 선택, 끌기 → 이동, 모서리 핸들 → 크기.
   **클래스** 드롭다운으로 선택 박스의 클래스를 바꾼다. `Delete`/박스 삭제.
5. **저장**: `S` 또는 저장 버튼. 다른 사진으로 넘어가도 미저장분은 자동 저장된다.
6. **미라벨 전체 자동**: 현재 카메라·스텝의 미라벨 사진을 순서대로 자동+저장한다.
   진행 중 **중지** 가능. 끝나면 사람이 훑으며 고친다.

키: `←/p` 이전, `→/n` 다음, `s` 저장, `a` 자동, `Delete` 박스 삭제, `Esc` 선택 해제.

## 자동 라벨 설정

- **프롬프트**: Grounding DINO에 넣는 문장. 기본은
  `aluminum can. crushed aluminum can. plastic bottle. milk carton. cardboard box. recycling bin. april tag.`
  특정 물체만 잡고 싶으면 이 문장을 고친다 (예: `plastic bottle. aluminum can.`).
- **박스/텍스트 임계**: 낮추면 많이 잡고(오탐↑), 높이면 적게 잡는다. 기본 0.30 / 0.25.
- 자동 결과의 클래스는 **대표 variant**로만 매핑된다:
  - can → `can/coca_cola_250ml` (찌그러진 캔은 사람이 `can/crushed_...`)
  - bottle → `pet/monster_ball_soda_220ml`
  - carton → `paper/choco_emong_190ml`
  - box → `obstacle/cardboard_box`
  - bin → `bin/can`, tag → `tag/30` (종류·번호는 사람이 수정)
- 모델이 놓친 물체·가려진 물체는 직접 그린다. **보이는 물체는 빠짐없이** 그리는 규칙(학습 때 "없음"으로 배우지 않게).

## 저장 형식

`<세션>/labels.jsonl` 한 줄:

```json
{"image":"01_forward/rs_color/0001.jpg","width":640,"height":480,
 "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[120,210,178,290],
             "visible":true,"visible_ratio":1.0,"score":0.42}],
 "source":"labeler"}
```

- `bbox`는 원본 이미지 픽셀 `[x0,y0,x1,y1]`.
- `category`는 variant 앞부분(`can`/`pet`/`paper`/`obstacle`/`bin`/`tag`)이고, detector는 `variant`를 쓴다.
- Pi 카메라 사진도 같은 파일에 `02_.../pi_color/...` 키로 저장된다.
- 기존 `labels.jsonl`이 있으면 읽어서 이어 쓴다. 저장 전 `.bak`을 남긴다.

## 학습으로 연결

```bash
ml/vlm/.venv/bin/python ml/detector/train.py \
  --data artifacts/data-maker/session_20261204_070044 \
  --out artifacts/ml/detector/runs/data-maker-v1 --epochs 40
```

`load_rows`는 `labels.jsonl`의 `objects[].visible`, `bbox`, `visible_ratio`, `variant`를 읽는다.
`min_ratio`(0.3)보다 많이 가려진 물체는 자동으로 빠진다. 학습 전에 클래스가 `ml/detector/train.py`의 `CLASSES`와 같은지 확인한다.

## 한계

- 자동 라벨은 장면 이해가 아니라 **텍스트 프롬프트 기반 후보**다. 특히 작은 AprilTag·가려진 물체·다른 브랜드는 놓칠 수 있다.
- 16-bit depth 원본(`rs_depth/`)은 학습용이고, 화면 확인은 `rs_depth_vis/`(8-bit 색 변환)를 쓴다.
- 라벨 도구는 data-maker 세션 구조(`*/rs_color`, `*/pi_color`)만 읽는다. 다른 형식은 변환 후 사용.
