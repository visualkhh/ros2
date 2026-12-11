# ml/vla — SmolVLA 집기 학습

**목표**: 로봇이 물체 앞에 서면, 손목 영상과 팔 상태만 보고 팔·그리퍼를 움직여 집는 정책(VLA)을 만든다.
개념·입출력·한계는 **[VLA.md](VLA.md)**, 정답 행동을 만드는 조교는 **[teacher.md](teacher.md)**. 여기는 파일과 실행법만.

## 지금 쓰는 길 (SmolVLA)

```bash
./ml/vla/setting-venv.sh                                   # ml/vla/.venv (uv, lerobot[smolvla] 0.7.0 · torch 2.15.0 cu128)
./build.sh simulator                                       # 시범 생성기 srf_recycling_ws_vla_demos
./ml/vla/teacher-eval.sh                                   # (선택) 조교 시험: 영상 없이 2400 회 → 구간별 성공률 표
VERSION=v11 VLA_EPISODES=1000 ./ml/vla/make-data.sh       # 시범 → artifacts/datasets/vla/v11 (--pick-only, 코어 전부)
VERSION=v11 STEPS=20000 BATCH=16 ./ml/vla/train-smolvla.sh # LeRobot 변환 → lerobot-train (CUDA, tmux 안에서 권장)
./run-vla-server.sh smolvla-v11/020000                    # :8766 서버, 이 체크포인트를 미리 올린다
```

| 파일 | 하는 일 |
|---|---|
| `make-data.sh` | 시범 생성기를 shard 로 나눠 병렬 실행 → `episodes.jsonl` + `episodes/<번호>/` 로 합친다. 환경변수 `VERSION`(v11) · `VLA_EPISODES`(200) · `VLA_DATA_JOBS`(코어 수) · `VLA_PICK_ONLY`(1) · `VLA_TEACHER` · `FORCE` |
| `to_lerobot.py` | 시범 → LeRobot 데이터셋. **성공 회차만**. `--format pick`(기본) · `v10`(옛 꼴). 대상 xyz 에 잡음(회차마다 치우침 σ 2 cm + 스텝마다 σ 5 mm). depth 는 가까울수록 밝은 3채널 (2 m 이상·값 없음 = 0) |
| `train-smolvla.sh` | `to_lerobot.py` (없을 때만) → `lerobot-train --policy.path=lerobot/smolvla_base`, 카메라 이름을 `camera1·2(·3)` 으로 바꿔 넣고, 2000 스텝마다 저장. 결과 `artifacts/ml/vla/runs/smolvla-<VERSION>/checkpoints/<step>/pretrained_model` |
| `teacher-eval.sh` · `teacher_report.py` | `vla_demos --pick-only --eval` (그림 없이 빠르게) 로 조교 성공률을 거리·좌우 각·누움·벽 거리·종류별 표로 (`artifacts/datasets/vla/teacher-eval/report.md`) |
| `teacher.json` | 조교 파라미터 (`vla_demos` 가 읽는다) — [teacher.md](teacher.md) |
| `setting-venv.sh` | VLA 전용 venv. 서버 `tools/vla_server.py` 도 이 venv 로 돈다 |
| `stop.sh` | 돌고 있는 시범 생성 · 학습 프로세스를 멈춘다 (`ml/stop-vla.sh`) |

시범을 직접 만들 때: `$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out DIR --episodes 20 --seed 1 [--pick-only] [--dart 0.5] [--camera 640x360] [--max-steps 350] [--teacher ml/vla/teacher.json] [--view] [--eval]`.

## 옛 행동 헤드 코드 (지금 데이터로는 안 돈다)

`data.py` · `features.py` · `train.py` · `evaluate.py` · `export_onnx.py` · `train.sh` 는 "얼린 SmolVLM2 특징 + 작은 MLP 헤드" 를 학습하던 코드다 (`ml/.venv` 사용).
`data.py` 는 `state.target_xyz` · `state.bin_xyz` · `action.buzzer` 를 읽는데, 지금 `vla_demos` 는 대상 위치를 `truth.target_xyz` 에만 쓰고 바구니·부저 값은 쓰지 않는다 → 지금 시범으로 돌리면 키가 없어 멈춘다.
이 헤드의 ONNX 를 읽는 서버·엔진 노드도 없다 (`tools/vla_server.py` 는 SmolVLA 체크포인트만 올린다).
