# ml/vla — 행동 헤드 학습

개념·구조·결과·한계는 **[VLA.md](VLA.md)**, 조교와 파라미터는 **[teacher.md](teacher.md)**. 여기는 파일과 실행법만 적는다.

| 파일 | 하는 일 |
|---|---|
| `data.py` | 시범 읽기, 상태 29 · 행동 9 벡터, 물리 범위 정규화, 행동 청크(8 스텝) — 엔진 vla 노드와 같은 순서 |
| `features.py` | 얼린 VLM 으로 스텝마다 장면 벡터(576) + 깊이 격자(768) → 회차마다 `features.npz` |
| `train.py` | 헤드 학습, 회차 단위 80/10/10 분할, `metrics.csv` · `report.html`, 최고 val 의 `head.pt` |
| `evaluate.py` | test 회차 오프라인 채점 (v·ω·관절·그리퍼·부저, phase 별) |
| `export_onnx.py` | `vla_head.onnx` + `vla_head.json` |
| `teacher.json` | 조교 파라미터 (`simulator/tools/vla_demos.cpp` 가 읽는다) |

```bash
./ml/make-vla-data.sh                                   # artifacts/datasets/vla/<VERSION>/ (없을 때만, FORCE=1 이면 다시)
VERSION=v5 VLM_MODEL=artifacts/ml/vlm/runs/v5/merged ./ml/train-vla.sh    # 특징 → 학습 → test → ONNX   (--help)
```

수동:

```bash
P=ml/.venv/bin/python; D=artifacts/datasets/vla/v5; R=artifacts/ml/vla/runs/v5-vlm5
$P ml/vla/features.py $D --vlm artifacts/ml/vlm/runs/v5/merged
$P ml/vla/train.py $D --out $R
$P ml/vla/evaluate.py $D --head $R/head.pt             # 최종 = test
$P ml/vla/export_onnx.py --head $R/head.pt --out $R/onnx
```

SmolVLA 집기만 (pick, 몸은 서 있다):

```bash
./ml/vla/teacher-eval.sh                                  # 조교 시험장: --pick-only --eval (영상 없이) 2400 회 → 구간별 성공률 표 (teacher_report.py)
VERSION=v11 VLA_EPISODES=1000 ./ml/vla/make-data.sh       # 시범 (--pick-only, 코어 전부) → artifacts/datasets/vla/v11
VERSION=v11 ./ml/vla/train-smolvla.sh                     # to_lerobot --format pick → lerobot-train (옛 꼴은 FORMAT=v10)
```
pick 꼴 (`to_lerobot.FORMATS`): 카메라 realsense 640x360 · depth (color 에 맞춘 640x360), state 9 = j1-4 · grip · 그리퍼 전류 · 대상 xyz (base_link, 학습 때 잡음), action 6 = j1-4 · grip · done.
`serve_smolvla.py` 는 행동 길이로 꼴을 알고 늘 8 칸 (`v, w` = 0) 으로 답한다.

시범 직접 생성: `$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out DIR --episodes 200 --seed 1 --dart 0.5 [--teacher ml/vla/teacher.json] [--view]` (`./build.sh simulator` 후).
학습한 ONNX 는 `artifacts/models/vla/<이름>/` 에 링크하고, 서버는 `SRF_RECYCLING_WS_VLA_NAME=<이름>` 으로 고르거나 viz 패널의 "VLA model" 로 바꾼다. VLM 을 다시 학습했으면 특징을 다시 뽑아 헤드를 다시 학습한다.
