# engine-simulator-detector — 시뮬레이터로 검출기 학습 데이터 만들기

목표: 로봇 없이 **사진 + 정답 상자**를 대량으로 만든다. 시뮬레이터는 물체가 어디 있는지 알기 때문에 라벨이 공짜다.
출력은 **data-maker 세션 양식**이라 실기 사진과 같은 라벨러 · 같은 `export.py` 로 다룬다.

- 스크립트: `data-maker/engines/engine-simulator-detector/run.sh`
- 생성기: `simulator/tools/dataset.cpp` → `srf_recycling_ws_dataset` (헤드리스, 없으면 스크립트가 `./build.sh simulator` 로 빌드)
- 세션 정리(아래 형식으로 모으기)는 `ml/.venv` 파이썬이 한다 (없으면 멈춘다 — `./ml/setting-venv.sh`).

```bash
./data-maker/engines/engine-simulator-detector/run.sh
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
SESSION=sim_v13_custom JOBS=4 ./data-maker/engines/engine-simulator-detector/run.sh
FORCE=1 ./data-maker/engines/engine-simulator-detector/run.sh     # 같은 세션이 있으면 지우고 다시
DEPTH=0 ./data-maker/engines/engine-simulator-detector/run.sh     # 깊이 영상을 남기지 않는다
```

## 어떻게 만드나

1. train · val · test 마다 장수를 `JOBS` 개로 나눠 `srf_recycling_ws_dataset` 을 동시에 돌린다 (scene seed: train 11 · val 99 · test 123 기반, 조각마다 다름 → 셋이 겹치지 않는다).
2. 조각 결과를 한 세션으로 모은다. phase 이름이 곧 나누기다:
   train → `01_sim` ~ `08_sim` 에 돌려 담고, val → `09_sim`, test → `10_sim`.
   왜: `export.py` 는 "스텝 순번 % 10 == 8 → val, == 9 → test" 로 나눈다. 이 규칙에 맞춰 폴더를 정했다.
3. 물체는 보이고 · 상자가 있고 · 30 % 넘게 가려지지 않은 것만 남긴다. 모든 줄은 `source: auto` (라벨러에서 미검수 = 주황).

카메라는 손목 D435 (640x360) 하나다. 스크립트가 `--sensor` 를 넘기지 않아 Pi 카메라 사진은 만들지 않는다.

## 결과

`artifacts/data-maker/engines/<ENGINE_NAME>/<SESSION>/` (기본 `artifacts/data-maker/engines/engine-simulator-detector/sim_v1/`)

```text
session.json                       app · version · steps · settings · counts
frames.jsonl                       사진마다 phase · odom · joints · scene
labels.jsonl                       사진마다 objects[] · markers[] · camera …
01_sim/rs_color/000001.png         color (PNG)
01_sim/rs_depth/000001.png         DEPTH=1: 16비트 mm, 실기 D435 처럼 왼쪽 IR 자리 (color 와 픽셀이 안 맞는다)
01_sim/rs_depth_aligned/000001.png DEPTH=1: color 에 맞춘 깊이 (빈 곳 0)
…
09_sim/…  (val)   10_sim/…  (test)
```

`labels.jsonl` 물체 필드: `category` · `variant` · `bbox` · `visible` · `visible_ratio` · `score` · `lying` · `axis_deg` · `direction`(U/D/L/R) · `polygon`(보이는 윤곽) ·
3D 값(`world` · `yaw` · `roll` …). 줄마다 `camera`(fx · fy · cx · cy · world_from_optical), `markers[]`(회수통 · AprilTag 정답), DEPTH=1 이면 `depth` · `depth_aligned` · `depth_camera`.
`axis_deg` 는 누운 물체와 상자(`obstacle/…`)에만 넣는다 — 서 있는 원기둥은 방향이 없다.

## 환경변수

| 이름 | 기본 | 뜻 |
|---|---|---|
| `VERSION` | `v1` | 세션 이름 기본값 (`sim_<VERSION>`) |
| `SESSION` | `sim_$VERSION` | 세션 폴더 이름 |
| `ENGINE_NAME` | `engine-simulator-detector` | 경로의 엔진 이름 |
| `DATA_MAKER_DIR` | `artifacts/data-maker` | 상위 폴더 |
| `TRAIN_COUNT` / `VAL_COUNT` / `TEST_COUNT` | 4000 / 300 / 300 | 장수 |
| `JOBS` | 코어 수 전부 | 동시에 돌릴 조각 수 |
| `DEPTH` | `1` | 깊이 영상 남기기 |
| `FORCE` | `0` | 1 이면 같은 세션을 지우고 다시 |
| `PYTHON` | `ml/.venv/bin/python` | 세션 정리용 파이썬 |

## 라벨러 · 학습으로

```bash
./data-maker/labeler/run-labeler.sh     # http://127.0.0.1:7860/ → 위 "가져오기" 로 labeling/ 에 복사해 연다
```

라벨러는 `engines/` 원본을 직접 열지 않는다. **가져오기**로 `artifacts/data-maker/labeling/<이름>` 에 복사해 고친다.
정답이 이미 맞으니 그대로 학습에 쓰려면 원본에 바로 `export.py --all` 을 해도 된다:

```bash
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/engines/engine-simulator-detector/sim_v13 \
  --out artifacts/datasets/data-maker/sim_v13 --all          # source=auto 라서 --all

ml/.venv/bin/python ml/detector/train.py --data artifacts/datasets/data-maker/sim_v13 \
  --out artifacts/ml/detector/runs/v13 --epochs 40
```

실사진 세션(`data-maker/maker`)과 같은 양식이라 `--session` 에 둘을 같이 넘길 수 있다.
