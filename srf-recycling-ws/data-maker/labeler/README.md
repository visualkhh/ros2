# labeler — 세션 사진에 bbox 라벨 달기

목표: data-maker 세션(실기 maker · 시뮬 engine-simulator-detector)의 사진에 **검출기 정답 상자**를 빠르게 달고,
`ml/detector/train.py` 가 읽는 학습 데이터셋으로 내보낸다.

왜 이렇게: 사람이 상자를 처음부터 그리면 느리다. 모델(Grounding DINO · YOLO · 우리 검출기)이 초안을 잡고,
사람은 고치고 **검수 완료**만 누른다. 한 스텝 안 사진은 거의 같아서 바로 앞 사진 라벨을 복사하면 대부분 맞는다.

- 서버: `data-maker/labeler/labeler.py` (표준 라이브러리 `http.server`) · 화면: `data-maker/labeler/labeler.html`
- 주소: `http://127.0.0.1:7860/` (기본 `--host 127.0.0.1` — 다른 컴퓨터에서 열려면 `--host 0.0.0.0`)
- 저장: `<세션>/labels.jsonl`

## 설치 (처음 한 번)

```bash
./data-maker/labeler/setting-venv.sh              # auto: NVIDIA 있으면 CUDA, 없으면 CPU (--cpu · --cuda)
./data-maker/labeler/setting-venv.sh --with-sam   # SAM1 (segment-anything) 추가
./data-maker/labeler/setting-venv.sh --with-sam2  # SAM2 (facebookresearch/sam2, git clone) 추가
```

- venv: `data-maker/labeler/.venv` (`SRF_LABELER_VENV` 로 바꿈). 파이썬 기본 `python3.12` (`PYTHON=`).
- torch · transformers 는 `ml/.venv` 가 있으면 `.pth` 로 그것을 쓴다 (디스크 절약). 없으면 이 venv 에 설치한다.
- 이 venv 에 넣는 것: `ultralytics` (+ 선택 SAM). `requirements.txt` 참고.
- SAM 체크포인트는 아래 자리에 두면 환경변수 없이 쓴다 (git 에 없다):
  - `artifacts/models/sam2/sam2.1_hiera_tiny.pt` (<https://dl.fbaipublicfiles.com/segment_anything_2/092824/sam2.1_hiera_tiny.pt>)
  - `artifacts/models/sam/sam_vit_b_01ec64.pth` (<https://dl.fbaipublicfiles.com/segment_anything/sam_vit_b_01ec64.pth>)

## 실행 · 정지

```bash
./data-maker/run-labeler.sh                                 # = data-maker/labeler/run-labeler.sh
./data-maker/labeler/run-labeler.sh --port 7861 --root artifacts/data-maker
./data-maker/stop-labeler.sh                                # --port N 도 받는다
```

| 인자 / 환경변수 | 기본 | 뜻 |
|---|---|---|
| `--host` · `--port` | `127.0.0.1` · `7860` | 서버 주소 |
| `--root` | `artifacts/data-maker` | 세션 상위 폴더 (화면의 "루트" 칸에서도 바꾼다) |
| `--yolo-model` / `SRF_LABELER_YOLO` | `yolo11n.pt` | YOLO 기본 모델 (이름 또는 `.pt`/`.onnx` 경로) |
| `--sam2-checkpoint` · `--sam2-config` / `SAM2_CHECKPOINT` · `SAM2_CONFIG` | 위 기본 자리 · `configs/sam2.1/sam2.1_hiera_t.yaml` | SAM2 |
| `--sam-checkpoint` / `SAM_CHECKPOINT` | 위 기본 자리 | SAM1 |
| `SRF_LABELER_PYTHON` | `data-maker/labeler/.venv/bin/python` | run-labeler.sh 가 쓸 파이썬 |
| `SRF_LABELER_INCLUDE` | `can, pet, paper, bin, tag, cardboard` | 자동 라벨에서 남길 것 |
| `SRF_LABELER_EXCLUDE` | `round box` | 자동 라벨에서 버릴 것 |
| `SRF_LABELER_GRIPPER_DETECT` | `1` | D435 사진에 `obstacle/gripper` 고정 상자 넣기 |
| `SRF_LABELER_MATCHA_GREEN_RATIO` | `0.5` | 종이팩 초코 → 말차로 바꾸는 초록 비율 |

## 어떤 세션이 보이나 — `labeling/` 작업 복사본만

```text
artifacts/data-maker/
├── engines/<엔진>/<세션>/     엔진 원본 — 라벨러가 열지도 쓰지도 않는다
└── labeling/<세션>/           라벨러가 여는 작업 복사본
```

목표: 엔진을 다시 돌려 원본을 덮어써도 사람이 검수한 라벨은 남아야 한다. 그래서 원본과 작업본을 나눴다.

- 세션 목록 = `<루트>/labeling/` 아래 (세 단계까지) `session.json` 이나 `frames.jsonl` 이 있는 폴더.
- **가져오기**: `<루트>/engines/` 아래 세션을 골라 `labeling/<이름>` 으로 통째 복사한다. 같은 이름이 있으면 거부한다 (덮어쓰지 않는다). 복사본에 `imported_from.txt` 로 원본 자리를 남긴다.
- **원본 복구 · 전체 원본 복구**: 가져온 세션의 라벨을 원본 `labels.jsonl` 로 되돌린다 (사진 몇 장 또는 전체).
- maker 실사진 세션은 가져오기 대상이 아니다 (`engines/` 아래만 받는다) → maker 를 `--out artifacts/data-maker/labeling` 으로 돌리거나 세션 폴더를 `labeling/` 로 옮긴다.

## 자동 라벨 모델

| 고르기 | 쓰임 | 비고 |
|---|---|---|
| **Grounding DINO** | 글 프롬프트로 상자 초안 | `IDEA-Research/grounding-dino-tiny`, 처음 쓸 때 내려받는다 |
| **YOLO** | 상자 초안 | Ultralytics. 이름이 우리 클래스(`can/coca_cola_250ml` 꼴)면 그대로, COCO 이름은 몇 개만 바꾸고 나머지는 버린다 |
| **우리 검출기** | 우리 variant 를 바로 낸다 | `artifacts/models/detector/<버전>/detector.onnx` (`tools/detector.py` 를 그대로 쓴다) |
| **SAM2 / SAM1** | 고른 상자를 마스크로 다듬기 (자동 검출기가 아니다) | `SAM로 다듬기` · `R`. 설치 + 체크포인트가 있으면 자동 라벨 상자마다 윤곽(polygon)도 채운다 |

장치는 CUDA → MPS → CPU 순서. 클래스 목록은 `ml/detector/train.py` 의 `CLASSES` 를 그대로 읽는다 (못 읽으면 코드 안 기본 목록).
모델 상태는 `GET /api/health` 의 `backends`.

### 자동 라벨 뒤 정리 (서버)

- **포함 / 제외 목록**: 포함이 있으면 거기 걸리는 것만, 제외에 걸리면 버린다 (`variant` · `category` · 원래 단어에 부분 일치).
- **박스 안 박스**: 큰 상자가 작은 상자를 감싸면 큰 것을 버린다 (체크박스로 끔).
- **같은 자리 중복**: 거의 같은 상자는 점수 높은 하나만.
- **그립퍼 손가락 오탐 제거** (D435 `rs_color` 만): 화면 아래 그립퍼 자리에 붙은 상자를 버린다.
- **그립퍼 상자 넣기** (D435 `rs_color` 만): `obstacle/gripper` 고정 상자 (정규화 0.28,0.46 ~ 1.0,1.0) 를 하나 더한다.
- **초코/말차**: 종이팩 상자 안 초록 비율로 정한다.
- 걸러진 것은 회색 점선으로 보여 준다 (저장 안 함). 오른쪽 클릭 → `이 박스 쓰기` · `포함 목록에 추가`.

## 쓰는 순서

1. 세션 · 카메라(RealSense color / Pi color) · 스텝 · 보기(전체 / 미라벨 / 미검수 / 검수 완료)를 고른다.
2. `새 사진` = `이전 라벨 복사 (없으면 자동)` 으로 둔다.
3. 첫 사진: **자동 라벨 (A)** → 상자·클래스 고침 → **Enter** (검수 완료 저장 + 다음 미검수 사진).
4. 다음 사진: 앞 라벨이 복사돼 있다. 밀린 상자만 끌거나 `Shift+화살표`(1px) → **Enter**.
5. 다 본 목록은 **전체 검수완료** (지금 필터의 미검수 사진을 상자 그대로 검수 완료로).
6. 많은 사진은 **미라벨·미검수 전체 자동 (Shift+A)** — 검수 완료 · 손으로 고친 사진(`edited`)은 건너뛴다.

저장: 자동 · 복사 결과와 손으로 고친 것은 바로 저장된다(검수 상태는 그대로). `S` · 저장 · `Enter` · `✓ 검수·다음` 은 **검수 완료**로 저장한다.
목록 점: 초록 = 검수 완료, 주황 = 자동·복사 그대로, 회색 = 라벨 없음.

키: `Enter` 검수·다음 미검수 · `Shift+Enter` 검수·바로 다음 · `←/p` `→/n` 이전·다음 · `a` 자동 · `Shift+A` 전체 자동 · `c` 이전 복사 · `s` 저장 ·
`r` SAM · `Delete` 상자 삭제 · `Tab` 다음 상자 · `1~9,0` 클래스 · `Ctrl+Z` 되돌리기 · `L` 누움/서 있음 · `[` `]` 긴 축 ∓5° · `Shift+L` 각도 지움 ·
휠 확대 · 가운데 버튼/Space+끌기 이동 · `f` 원래 크기 · `Esc` 선택 해제 · 상자 오른쪽 클릭 = 클래스 메뉴.

### 방향 (누움 · 긴 축)

누운 물건은 집는 방향이 있어서 상자마다 `lying` · `axis_deg` 를 단다 (분홍 선).
SAM 으로 다듬을 때 마스크 모양(PCA)으로 정하고, 손으로도 바꾼다 (`L` · `[` `]` · 선 끝 끌기). 자동 라벨은 마스크가 없으면 방향을 채우지 않는다.
**방향 자동** 버튼은 긴 축 기준 기본 방향(front/top)을 채운다.

### 면 표시 (시뮬 세션)

라벨에 3D 자세(`world` · `yaw` · `roll` · `camera`)가 있으면 물체 면(front/back/left/right/top/bottom)을 색으로 그린다.
실사진 라벨에는 이 값이 없어 면 표시만 빠진다. 사람이 저장해도 같은 상자(IoU ≥ 0.5)의 `direction` · `world` · `yaw` · `roll` · `camera_xyz` 는 남긴다.

## 저장 형식 — `<세션>/labels.jsonl`

```json
{"image":"01_forward/rs_color/0001.jpg","width":640,"height":360,
 "objects":[{"category":"can","variant":"can/coca_cola_250ml","bbox":[120,210,178,290],
             "visible":true,"visible_ratio":1.0,"score":0.42,"lying":true,"axis_deg":30.0,
             "polygon":[[x,y],...]}],
 "source":"labeler"}
```

- `bbox`: 원본 픽셀 `[x0,y0,x1,y1]`. `polygon`: 보이는 윤곽 (원본 픽셀, 선택).
- `source`: `labeler` = 사람이 검수, `auto` = 자동·복사 그대로. `edited: true` = 손으로 고침.
- `axis_deg`: 화면 +x 에서 +y(아래)로 잰 긴 축, `(-90, 90]`. 서 있거나 모르면 `null`.
- 저장 전 기존 파일을 `labels.jsonl.bak` 으로 남긴다. 깨진 파일은 `labels.jsonl.broken` 으로 옮기고 새로 시작한다.

## 학습 데이터로 내보내기

화면 위 **학습 데이터 만들기**: 세션을 고르고 이름(기본 다음 빈 `vN`)을 정해 **내보내기** →
`artifacts/datasets/data-maker/<이름>/{train,val,test}/labels.jsonl` 과 클래스별 상자 수, 학습 명령(**학습 명령 복사**)이 나온다.
기본은 검수 완료 사진만, `미검수 포함` 을 켜면 전부. 같은 이름이 있으면 덮어쓰지 않는다.

터미널에서 같은 일:

```bash
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/labeling/session_A artifacts/data-maker/labeling/sim_v13 \
  --out artifacts/datasets/data-maker/v1          # --all: 미검수(source=auto)도 넣는다

ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/v1 \
  --out artifacts/ml/detector/runs/dm-v1 --epochs 40
```

- 나누기는 **스텝(폴더) 단위**: 세션 안 스텝을 이름순으로 세어 `순번 % 10 == 8` → val, `== 9` → test, 나머지 train.
  한 스텝 안 사진은 거의 같아서, 사진 단위로 나누면 val/test 가 train 을 베끼기 때문이다.
- 사진 파일이 지워진 라벨은 뺀다. `image` 는 절대 경로로 쓴다.
- 그립퍼(`obstacle/gripper`)는 학습 클래스다. D435 사진마다 그립퍼 상자가 있어야 "그립퍼 아님"으로 잘못 배우지 않는다.

학습한 모델을 검출기 서버·라벨러가 쓰게 하려면 `artifacts/models/detector/<버전>/` 에 `detector.onnx` 등을 둔다 (`tools/detector.py` 는 `detector.onnx` 가 있는 폴더를 모델로 본다).

## 한계

- 자동 라벨은 초안이다. 작은 AprilTag · 가려진 물체는 놓친다.
- 사진은 세션의 `*/rs_color` · `*/pi_color` 만 읽는다. 깊이는 `rs_depth_vis` 를 옆에 보여 주기만 한다.
