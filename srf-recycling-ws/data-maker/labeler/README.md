# labeler — data-maker bbox 라벨러 (Grounding DINO · YOLO · SAM)

data-maker가 저장한 세션(`artifacts/data-maker/session_...`)을 열어 **bbox 라벨**을 단다.
처음 보는 사진은 모델이 초안을 잡고, 사람이 박스·클래스를 고친다.

- 코드: `data-maker/labeler/labeler.py` · UI: `data-maker/labeler/labeler.html`
- 실행: `./data-maker/labeler/run-labeler.sh` → `http://127.0.0.1:7860/`
- 저장: `<세션>/labels.jsonl` — `ml/detector/train.py` 가 그대로 읽는 형식

## 설치

```bash
./data-maker/labeler/setting-venv.sh              # torch/transformers 는 ml/.venv 것을 .pth 로 재사용
./data-maker/labeler/setting-venv.sh --with-sam   # SAM1(segment-anything) 추가
./data-maker/labeler/setting-venv.sh --with-sam2  # SAM2(facebookresearch/sam2) 추가
```

`ml/.venv` 가 없으면 labeler venv 안에 torch/transformers까지 설치한다.
기본 venv: `data-maker/labeler/.venv`.

## 실행

```bash
./data-maker/labeler/run-labeler.sh
# 다른 포트/루트
./data-maker/labeler/run-labeler.sh --port 7861 --root artifacts/data-maker
```

SAM2:

```bash
SAM2_CHECKPOINT=artifacts/models/sam2/sam2.1_hiera_tiny.pt \
SAM2_CONFIG=configs/sam2.1/sam2.1_hiera_t.yaml \
./data-maker/labeler/run-labeler.sh
```

SAM1:

```bash
SAM_CHECKPOINT=artifacts/models/sam/sam_vit_b_01ec64.pth ./data-maker/labeler/run-labeler.sh
```

체크포인트:

```text
SAM2 tiny  https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt
SAM1 vit_b https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth
```

체크포인트를 아래 기본 경로에 두면 환경변수 없이 자동으로 쓴다 (저장소에는 올리지 않는다).

```text
artifacts/models/sam2/sam2.1_hiera_tiny.pt
artifacts/models/sam/sam_vit_b_01ec64.pth
```

현재 이 PC에는 SAM2 tiny 체크포인트와 `segment-anything`(SAM1)이 설치되어 있어
`SAM로 다듬기`가 바로 동작한다. 다른 체크포인트는 `SAM2_CHECKPOINT`/`SAM_CHECKPOINT`로 지정한다.

## 모델

| 모델 | 쓰임 | 비고 |
|---|---|---|
| **Grounding DINO** | 텍스트 프롬프트로 bbox 초안 | `IDEA-Research/grounding-dino-tiny`, 첫 실행 시 ~700MB 다운로드 |
| **YOLO** | bbox 초안 | Ultralytics. 기본 `yolo11n.pt`(COCO). 직접 학습한 `.pt/.onnx` 권장 |
| **우리 검출기** | 우리 13 variant 를 바로 낸다 (콜라/찌그러진 콜라, 초코/말차 등) | `artifacts/models/detector/<버전>` (`ml/detector/train.py` 결과, ONNX). `tools/detector.py` 그대로 사용. 시뮬 학습이라 실사진은 놓칠 수 있다 |
| **SAM2 / SAM1** | 선택한 박스를 마스크로 다듬기 | `SAM로 다듬기` 버튼 / `R` |

- YOLO 기본 COCO 모델은 `bottle → pet`, `cup/can → can`, `book/carton → paper`, `box → obstacle` 정도만 매핑한다.
  `person`·`bus`처럼 우리 클래스가 아닌 검출은 **버린다** (틀린 박스를 만들지 않는다).
  우리 데이터로 학습한 YOLO는 클래스 이름을 `can/coca_cola_250ml` 처럼 두면 그대로 쓴다.
- SAM은 **자동 검출기가 아니라 다듬기**다. 박스를 먼저 선택한 뒤 `SAM로 다듬기`를 누른다.
- 모델은 첫 사용 때 로딩된다. `/api/health` 의 `backends` 에서 상태를 볼 수 있다.

## 자동 라벨 필터

자동 라벨 결과는 서버에서 한 번 더 정리한다.

- **포함 목록**: UI의 `포함`에 쉼표로 적는다. 값이 있으면 여기에 걸리는 객체만 남긴다.
  기본값은 `can, pet, paper, bin, tag, cardboard` → 재활용 3종 + 회수통·AprilTag·상자(가상벽). 비우면 포함 필터를 쓰지 않는다.
- **제외 목록**: UI의 `제외`에 쉼표로 적는다. `variant`·`category`·원본 라벨(`source_label`)에
  부분 문자열로 걸리면 버린다. 기본값은 `round box` (Grounding DINO의 둥근 상자 오탐).
  선택한 박스를 `선택 제외` 버튼으로 바로 목록에 넣을 수도 있다.
- **그립퍼 손가락 오탐 제거** (D435 `rs_color`만): 박스의 60% 이상이 그립퍼 영역 안이고 화면 아래 끝에 붙어 있으면 버린다
  (DINO가 손가락을 `cardboard box`·`recycling bin`으로 잡는다).
- **걸러진 것 회색**: 위 필터들에 걸려 버려진 검출을 회색 점선(`원래 단어 → variant 점수`)으로 보여 준다. 저장하지 않는다.
  회색 박스를 오른쪽 클릭 → `이 박스 쓰기`(라벨로 채택) 또는 `포함 목록에 추가`(다음 자동부터 남김, 제외에 걸렸던 단어는 뺀다).
  남은 박스와 거의 같은 자리(IoU>0.5)인 중복은 회색으로도 안 그린다.
- 클래스가 달라도 거의 같은 박스(IoU>0.75)는 점수 높은 하나만 남긴다 (DINO가 한 종이팩에 `milk carton`·`aluminum`을 같이 낸다).
- **박스 안 박스 제거**: 큰 박스가 작은 박스를 감싸면(작은 박스 면적의 80% 이상 포함) 큰 박스를 버리고
  **안쪽 박스만** 남긴다. 예: 큰 `cardboard box` 안의 캔 → 캔만 남는다. UI 체크박스로 끌 수 있다.
- **그립퍼 검출**: D435는 손목에 달려 있어 그립퍼가 항상 화면 아래 같은 위치에 보인다.
  UI의 `그립퍼 검출 (D435)`가 켜져 있으면 `obstacle/gripper` 박스를 하나 추가한다.
  정적 ROI(0.28,0.46~1.0,1.0, 두 손가락 모두)라서 팔 자세가 바뀌어도 같은 위치에 잡힌다.
  기본 켜짐. `SRF_LABELER_GRIPPER_DETECT=0`으로 끌 수 있다.
  `obstacle/gripper`는 `ml/detector/train.py` 의 `CLASSES` 맨 뒤에 들어 있어 학습 대상이다.
  D435 사진을 검수 라벨링해 `train.py`로 학습하면 `우리 검출기`가 그립퍼를 모양으로 잡는다
  (지금 v10/v11 은 그립퍼 없이 학습한 모델이라 고정 박스만 나온다).
- **초코/말차 색 판별**: `paper/choco_emong_190ml`(찌그러진 `paper/crushed_choco_emong_190ml` 포함)로 잡힌 종이팩 bbox 안에서
  초록색 픽셀 비율이 0.5 이상이면 `...matcha_emong_190ml`로 바꾼다.
- **찌그러진 종이팩**: DINO가 `crushed milk carton`으로 잡으면 `paper/crushed_choco_emong_190ml`(초록이면 말차).
  멀쩡한 팩이 찌그러진 쪽으로 잡히기도 하니 검수할 때 확인한다. 우리 검출기·시뮬에는 이 클래스 데이터가 없다.
  기준은 `SRF_LABELER_MATCHA_GREEN_RATIO`(기본 `0.5`)로 조절한다.

```bash
SRF_LABELER_MATCHA_GREEN_RATIO=0.45 ./data-maker/labeler/run-labeler.sh
SRF_LABELER_INCLUDE="can,pet,paper" ./data-maker/labeler/run-labeler.sh
SRF_LABELER_EXCLUDE="round box,person" ./data-maker/labeler/run-labeler.sh
```

## 쓰는 순서 (빠른 검수 흐름)

data-maker 는 한 스텝 안에서 조금씩 움직이며 찍으므로 **바로 앞 사진의 라벨이 거의 맞다.**

1. `새 사진` = `이전 라벨 복사 (없으면 자동)` 으로 둔다.
2. 스텝 첫 사진: 자동 라벨 → 박스·클래스 고침 → **Enter** (검수 완료 저장 + 다음 미검수 사진).
3. 다음 사진은 앞 라벨이 복사돼 있다. 조금 밀린 박스만 끌거나 `Shift+화살표`(1px)로 맞추고 **Enter**.
4. `보기: 미검수` 로 자동/복사만 된 사진을 모아 다시 볼 수 있다.

목록 점: 초록 = 검수 완료, 주황 = 자동·복사 그대로(미검수), 회색 = 라벨 없음.
오른쪽 박스 패널에서 박스별 클래스 변경·삭제, **많이 가림** 체크(= `visible_ratio 0.2`, 학습 `MIN_RATIO 0.3` 미만이라 빠진다).

## 쓰는 순서 (기존)

1. 실행하면 `artifacts/data-maker` 아래 세션이 뜬다. 최신 세션이 먼저 선택된다.
2. 왼쪽에서 **카메라**(RealSense color / Pi color)와 **스텝**을 고른다.
3. 모델을 고르고 **자동 라벨**. Grounding DINO는 프롬프트/박스/텍스트 임계, YOLO는 모델/신뢰도.
4. **박스 그리기**: 빈 곳 드래그 → 새 박스. 박스 클릭/끌기/모서리 핸들. 클래스 드롭다운으로 변경. `Delete` 삭제.
5. 필요하면 박스를 선택하고 **SAM로 다듬기**.
6. **저장**: 자동 라벨·이전 복사 결과는 바로 저장(미검수)되고, 손으로 고친 것(그리기·옮기기·크기·클래스·삭제·가림·되돌리기)도 그 즉시 저장된다 (끄는 중이면 놓는 순간) (검수 상태는 그대로). `S`/저장 버튼/`Enter` 는 **검수 완료**로 저장한다.
7. **전체 검수완료** 버튼: 지금 목록(카메라·스텝 필터)의 미검수 사진을 박스 그대로 한꺼번에 검수 완료로 바꾼다 (라벨 없는 사진은 건너뜀). 눈으로 다 확인한 뒤에 누른다.
8. **미라벨·미검수 전체 자동**: 현재 카메라·스텝에서 라벨 없음 + 미검수(자동·복사 그대로) 사진을 순서대로 자동+저장. 검수 완료와 손으로 고친 사진(`"edited": true`)은 건너뛴다.

키: `Enter` 검수 완료 후 다음 **미검수** 사진, `Shift+Enter` 검수 완료 후 목록의 **바로 다음** 사진, **휠** 확대/축소(마우스 위치 기준, 1~8배), **가운데 버튼·Space+드래그** 이동, `f` 원래 크기, 박스 **오른쪽 클릭** = 그 자리 클래스 메뉴, `Enter` 검수 완료·다음 미검수, `1~9,0` 선택 박스 클래스(없으면 새 박스 클래스), `c` 이전 라벨 복사, `Ctrl+Z` 되돌리기,
`Tab` 다음 박스, `Shift+화살표` 박스 1px 이동, `L` 누움/서 있음, `[`/`]` 긴 축 ∓5°, `Shift+L` 각도 지움, `←/p` 이전, `→/n` 다음, `s` 검수 완료 저장, `a` 자동, `Shift+A` 미라벨·미검수 전체 자동, `r` SAM 다듬기, `Delete` 박스 삭제, `Esc` 선택 해제.

## 방향 (누움·긴 축)

누운 물품은 집는 방향이 있다 → 박스마다 `lying`(누움)과 `axis_deg`(화면 속 긴 축)를 단다. 분홍 선이 긴 축이다.

- **자동**: `SAM로 다듬기`(`R`) 때 마스크 픽셀 좌표의 PCA로 정한다. 긴 축/짧은 축(표준편차 비) ≥ 1.6 이면 누움 + 큰 고유벡터 방향, 아니면 서 있음(`axis_deg` null).
  자동 라벨(DINO·YOLO·우리 검출기)은 마스크가 없어서 방향을 **채우지 않는다** (추측하지 않는다).
- **손으로**: 오른쪽 패널의 `서`/`누움`/`30°` 버튼(`L`)으로 누움·서 있음을 바꾼다. 누이면 박스 긴 변 방향(0° 또는 90°)에서 시작한다.
  선택 박스의 분홍 선 끝점을 끌어 돌리거나 `[`/`]`로 5°씩 돌린다. `∅` 버튼(`Shift+L`)은 각도만 지운다 (누움 · 방향 모름).

## 가져오기 (원본은 건드리지 않는다)

`artifacts/data-maker/engines/…` 의 엔진 세션은 라벨러가 열지도 쓰지도 않는다.
헤더의 **가져오기** 로 폴더를 통째로 `artifacts/data-maker/labeling/<이름>` 에 복사해 오고, 라벨러는 그 복사본만 연다·저장한다.
같은 이름이 이미 있으면 거부한다 (덮어쓰지 않음). 엔진을 다시 돌려도 검수한 복사본은 그대로다.
학습 데이터 내보내기도 `labeling/` 복사본만 대상이다.

## 면 오버레이 (front/back/left/right/top/bottom)

`면 front/back/left/right/top/bottom` 체크(기본 켜짐)를 켜면 물체 로컬 면을 색·풀네임으로 그린다.
시뮬레이터 세션처럼 라벨에 3D 자세(`world`·`yaw`·`roll`·`camera`)가 있을 때만 나온다.

| 표시 | 원통(캔·페트) | 박스·종이팩 | 색 |
|---|---|---|---|
| **front** | 로고(배) 쪽 | +yaw 앞면 | 빨강 |
| **back** | 로고 반대쪽 | -yaw 뒷면 | 파랑 |
| **left** | 로고를 봤을 때 왼쪽 | 로컬 +y | 초록 |
| **right** | 로고를 봤을 때 오른쪽 | 로컬 -y | 노랑 |
| **top** | 뚜껑 (축 +) | 월드 위 | 자홍 |
| **bottom** | 바닥 (축 -) | 월드 아래 | 청록 |

- 화면에서 실제로 보이는 면은 진하게, 가려진 면은 반투명 점선.
- 풀네임 글자는 **선택한 박스에만** 쓴다 (여러 박스에서 겹치지 않게). 나머지는 점만.
- top/bottom이 시선 방향이라 화면 이동이 거의 없으면 박스 위/아래 배지로 그린다.
- 방향·3D 값이 없는 라벨(실사진·옛 라벨)은 **bbox 만으로 그대로** 표시·저장·학습된다. 면 표시만 생략된다.
- labeler에서 저장해도 `direction`·`world`·`yaw`·`roll`·`camera_xyz`는 같은 박스(IoU≥0.5) 기준으로 보존된다.

## 저장 형식

`<세션>/labels.jsonl` 한 줄:

```json
{"image":"01_forward/rs_color/0001.jpg","width":640,"height":480,
 "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[120,210,178,290],
             "visible":true,"visible_ratio":1.0,"score":0.42,"lying":true,"axis_deg":30.0}],
 "source":"labeler"}
```

- `source`: `labeler` = 사람이 검수함, `auto` = 자동·복사 결과 그대로. `train.py`는 둘 다 읽는다.
- `bbox`는 원본 이미지 픽셀 `[x0,y0,x1,y1]`.
- `category`는 variant 앞부분, detector는 `variant`를 쓴다.
- `lying`: 바닥에 누움(`true`, 방향이 뜻이 있다) / 서 있음(`false`, 위에서 보면 방향이 없다).
- `axis_deg`: 긴 축 방향(도). 원본 화면 +x 에서 +y(아래)로 잰다, `(-90, 90]`. 서 있거나 모르면 `null`. `train.py`가 누운 것만 읽는다.
- 두 필드가 없는 옛 라벨은 `lying: false`, `axis_deg: null` 로 읽는다.
- 기존 `labels.jsonl`이 있으면 이어 쓰고, 저장 전 `.bak`을 남긴다.

## 학습으로 연결 (그립퍼 포함)

**labeler 상단 `학습 데이터 만들기` 버튼**: 세션을 고르고(기본: 지금 세션) 이름(기본: 다음 빈 vN)을 정해 `내보내기`를 누르면
`artifacts/datasets/data-maker/<이름>/{train,val,test}` 가 만들어지고 클래스별 박스 수와 학습 명령이 나온다 (`학습 명령 복사`).
검수 완료(초록)한 사진만 들어가고(`미검수 포함` 체크 시 전체), 이미 있는 이름은 덮어쓰지 않는다. 아래는 같은 일을 터미널에서 하는 방법이다.


`train.py` 는 `<data>/{train,val,test}/labels.jsonl` 만 읽는다 → `export.py` 로 세션 라벨을 바꾼다.

```bash
# 1) 검수(Enter)한 사진만 데이터셋으로. 스텝 단위로 train/val/test 를 나눈다 (스텝%10: 8=val, 9=test)
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/session_A artifacts/data-maker/session_B \
  --out artifacts/datasets/data-maker/v1          # --all: 미검수(자동·복사)도 넣는다

# 2) 학습 (시뮬 데이터셋이 있으면 같이: --data artifacts/datasets/vlm/vN artifacts/datasets/data-maker/v1)
ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/v1 \
  --out artifacts/ml/detector/runs/dm-v1 --epochs 40

# 3) labeler·detect_server 가 쓰게 복사
mkdir -p artifacts/models/detector/v12 && cp artifacts/ml/detector/runs/dm-v1/{detector.onnx*,classes.json,test.txt} artifacts/models/detector/v12/
```

- 그립퍼(`obstacle/gripper`)는 `CLASSES` 맨 뒤(14번째)에 있다. **rs_color 사진마다 그립퍼 박스가 있어야** 배운다
  (빠진 사진은 "그립퍼 아님"으로 배운다). 자동 라벨의 `그립퍼 검출 (D435)` 을 켜 두고 손가락에 맞게 고친다.
- 시뮬 데이터셋을 섞을 때, 시뮬 D435 사진에 그립퍼가 보이는데 라벨이 없으면 위와 같은 이유로 서로 싸운다.
- `min_ratio`(0.3)보다 많이 가려진 물체(`많이 가림` 체크)는 자동으로 빠진다.

## 한계

- 자동 라벨은 초안이다. 작은 AprilTag·가려진 물체·다른 브랜드는 놓칠 수 있다.
- YOLO COCO 모델은 우리 클래스와 맞지 않는다. 실사용은 직접 학습한 YOLO 또는 Grounding DINO 프롬프트를 쓴다.
- 16-bit depth 원본(`rs_depth/`)은 학습용이고, 화면 확인은 `rs_depth_vis/`를 쓴다.
- 라벨 도구는 data-maker 세션 구조(`*/rs_color`, `*/pi_color`)만 읽는다.
