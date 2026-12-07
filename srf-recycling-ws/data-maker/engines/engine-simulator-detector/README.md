# engine-simulator-detector — 시뮬레이터 검출기 데이터 (data-maker 세션)

시뮬레이터(헤드리스)로 검출기 학습 데이터를 만든다. 출력은 **data-maker 세션 양식**이라
`data-maker/labeler`가 그대로 읽고, `labeler/export.py`로 학습 데이터셋을 만든다.
생성기는 `simulator/tools/dataset.cpp`.

```bash
./data-maker/engines/engine-simulator-detector/run.sh
VERSION=v13 TRAIN_COUNT=30000 VAL_COUNT=1000 TEST_COUNT=1000 ./data-maker/engines/engine-simulator-detector/run.sh
SESSION=sim_v13_custom JOBS=4 ./data-maker/engines/engine-simulator-detector/run.sh
FORCE=1 ./data-maker/engines/engine-simulator-detector/run.sh      # 기존 세션을 지우고 다시
```

결과 (`artifacts/data-maker/engines/engine-simulator-detector/<SESSION>/`):

```text
session.json                 스텝(phase) 목록·장수·설정
frames.jsonl                 사진마다 phase·odom·관절·scene
labels.jsonl                 사진마다 objects[]·markers[] (data-maker 라벨 형식)
01_sim/rs_color/000001.png   ← train (01~08)
01_sim/pi_color/000001.png
...
09_sim/...                   ← val
10_sim/...                   ← test
```

엔진 이름(`engines/<엔진>`)까지 경로에 들어간다 — 엔진별 데이터가 섞이지 않는다.
labeler는 `artifacts/data-maker` 아래 한두 단계 들어간 세션도 같이 찾는다.

- `sensor: d435` → `rs_color`, `sensor: pi` → `pi_color` (PNG).
- `objects[]`: `category`·`variant`·`bbox`·`visible`·`visible_ratio`·`lying`·`axis_deg` (긴 축 화면 각도)·`direction` (U/D/L/R).
  `axis_deg`는 누운 물체와 박스(장애물)에 들어간다. `direction`은 +yaw가 화면에서 향하는 쪽이다.
- labeler의 `면 front/back/left/right/top/bottom` 오버레이가 `world`·`yaw`·`roll`·`camera`로 면을 그린다.
  원통(can/pet)은 top=뚜껑, bottom=바닥, front=로고, back=반대, left/right=로고 기준 좌우. 박스는 top/bottom=월드 위/아래.
- `markers[]`: 회수통·AprilTag 정답 (`bin/can`·`tag/30` …). labeler에서 저장해도 보존된다.
- `source: auto` (시뮬레이터 자동 라벨) → labeler에서 **미검수(주황)** 로 보인다.
- 깊이(`rs_depth`)는 만들지 않는다 — 검출기는 color+bbox만 쓴다.

## labeler로 보기

```bash
./data-maker/labeler/run-labeler.sh      # http://127.0.0.1:7860/
```

세션 목록에 `sim_<VERSION>`이 뜬다. 자동 라벨은 이미 정답이라, 그대로 쓰려면 export만 하면 된다.

## 학습 데이터셋으로

```bash
# 시뮬 자동 라벨은 미검수(source=auto) → --all
data-maker/labeler/.venv/bin/python data-maker/labeler/export.py \
  --session artifacts/data-maker/engines/engine-simulator-detector/sim_v13 \
  --out artifacts/datasets/data-maker/sim_v13 --all

ml/.venv/bin/python ml/detector/train.py \
  --data artifacts/datasets/data-maker/sim_v13 \
  --out artifacts/ml/detector/runs/v13 --epochs 40
```

export의 train/val/test 분할은 **phase 번호**를 따른다 (`phase_index % 10 == 8` → val, `== 9` → test).
그래서 engine-simulator-detector는 train을 `01~08`, val을 `09`, test를 `10`에 넣는다.

## 환경변수

| 이름 | 기본값 | 뜻 |
|---|---|---|
| `VERSION` | `v1` | 세션 이름 기본값 (`sim_<VERSION>`) |
| `SESSION` | `sim_$VERSION` | 세션 폴더 이름 |
| `DATA_MAKER_DIR` | `artifacts/data-maker` | 상위 폴더 (세션은 `engines/engine-simulator-detector/<SESSION>`) |
| `TRAIN_COUNT` / `VAL_COUNT` / `TEST_COUNT` | 4000 / 300 / 300 | 장수 |
| `JOBS` | nproc/8 (1~4) | shard 병렬 수 |
| `FORCE` | 0 | 1이면 기존 세션을 지우고 다시 |
| `PYTHON` | `ml/.venv/bin/python` | 세션 정리에 쓰는 파이썬 |

실사진은 `data-maker/maker` + `labeler`로 모은다 (`artifacts/data-maker/session_*`). 같은 세션 양식이라
`export.py --session`에 시뮬·실기를 같이 넘길 수 있다.
