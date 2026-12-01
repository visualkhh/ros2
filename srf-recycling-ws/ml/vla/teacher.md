# VLA teacher (조교) — `ml/vla/teacher.json`

VLA는 **RL이 아니라 모방학습(behavior cloning)** 이다. 학습에 쓰는 정답 행동은
`simulator/tools/vla_demos.cpp`의 **스크립트 조교(teacher)** 가 시뮬레이터 안에서 만든다.
이 파일은 그 조교의 파라미터를 `ml/vla`에서 직접 고칠 수 있게 밖으로 꺼낸 것이다.

## 티쳐가 하는 일

```text
시뮬레이터 진실값 (물체 위치, 바구니 위치, 관절 상태)
        │
        ▼
  phase 상태 머신 + IK + 바퀴 비례제어
        │
        ▼
  매 0.25초 (4 Hz) 행동 9개
  v, w, j1..j4, gripper, buzzer, arm_speed
        │
        ▼
  episodes/*/steps.jsonl   ← VLA의 정답(label)
```

- `pick`: `reach`(팔을 앞으로 뻗기) → `approach`(뻗은 채 다가가기) → `pregrasp` → `descend` → `close` → `lift` → `shake`(흔들어 확인) → `carry`(뻗은 자세로 끝)
  - 팔 어깨가 카메라보다 뒤에 있어 접은 자세로는 화면 속 물체에 손이 닿지 않는다 → 먼저 joint2·joint3 를 앞으로.
  - 들어 올린 뒤 joint1 을 좌우로 흔들어 보고, 그래도 쥐고 있어야 성공 (놓치면 `lost_on_shake`).
    엔진 vla 노드도 pick 끝에 같은 흔들기 후 `held` 를 확인한다 (시뮬레이터 진실값 / 실기 그리퍼 열림).
  - 끝 자세는 앞으로 뻗은 자세다. 이동 전에 접는 것은 coordinator 가 MoveIt(충돌 회피)으로 한다.
    (예전처럼 ready 로 접으면 팔이 카메라에 걸려 멈추는 회차가 있었다.)
- `place`: (MoveIt 으로 접은 stow 자세, 쥔 채로 시작) `approach` → `over_bin` → `open` → `retreat`
- `press`: `above_press` → `press` → `release` → `retreat`

`approach`는 바퀴로 대상 앞 `standoff_pick` m까지 가는 단계다. 실제 런타임에서는
Nav2가 대략 접근한 뒤 VLA가 마지막 바퀴 정렬을 한다.

## 파라미터

| 키 | 단위 | 의미 |
|---|---|---|
| `ready_pose` | rad ×4 | 들고 다니는 팔 자세 |
| `grip_open` / `grip_close` | m | 그리퍼 열림/닫힘 |
| `standoff_pick` | m | 집기 전 대상 앞 정지 거리 |
| `standoff_press` | m | 버튼 패널 앞 정지 거리 |
| `standoff_place` | m | 바구니 앞 정지 거리 |
| `base_max_v` / `base_min_v` | m/s | 접근 속도 상·하한 |
| `base_max_w` | rad/s | 회전 속도 상한 |
| `base_v_gain` / `base_w_gain` | - | 거리/각도 → v,w 비례 이득 |
| `base_align_angle` | rad | 이 각도보다 작을 때만 전진 |
| `shoulder_offset` | m | 어깨 기준으로 쓸 x 오프셋 |
| `approach_tol_*` | m | 접근 완료 판정 |
| `ready_tol` | rad | ready 자세 도달 판정 |
| `joint_step_min/max` | rad | 한 스텝 관절 변화량 (arm_speed 다양화) |
| `pregrasp_dz` / `descend_dz` / `lift_dz` | m | 집기 높이 |
| `pregrasp_pitch` / `descend_pitch` / `lift_pitch` | deg | 손목 하향각 |
| `place_drop_dx` | m | 바구니 안쪽으로 놓는 오프셋 |
| `place_over_dz` | m | 바구니 위 높이 |
| `place_over_pitch` | deg | 놓을 때 손목 각도 |
| `press_above_dz` / `press_dz` / `press_release_dz` | m | 버튼 위/누름/뗌 높이 |
| `press_pitch` | deg | 버튼 누를 때 손목 각도 |
| `reach_x` / `reach_z` / `reach_pitch` | m, m, deg | pick 처음에 뻗는 손끝 위치(base_link)·손목 각도 |
| `shake_amp` / `shake_count` | rad, 회 | 들어 올린 뒤 joint1 을 좌우로 흔드는 폭·횟수 |

측정 (2026-12-01, seed 3, 40회): 바꾸기 전 pick 16/22 성공(막힘 6) → 뒤 17/18 (IK 범위 밖 1).
place 는 전후 모두 약 절반이 `over_bin` 에서 막힌다 (`stuck`) — 따로 고칠 것.

## 티쳐를 눈으로 보기

헤드리스 생성기는 창이 없다. `--view`를 주면 D435 카메라 화면과 현재 phase/step/action을
실시간 창으로 보여준다 (데스크톱 `DISPLAY` 필요).

```bash
./build/srf_recycling_ws_vla_demos \
  --out /tmp/vla-view \
  --episodes 5 \
  --seed 7 \
  --teacher ml/vla/teacher.json \
  --view
```

- `--episodes 5`: 5회 반복 (Ctrl+C로 중지)
- `--press 0`: 버튼 누르기 회차 제외
- `--dart 0`: 잡음 없는 깨끗한 데모
- `--seed N`: 장면/배치 변경

`--view`는 **로봇 카메라(D435) 시점**이다. 월드 전체를 3D로 보려면 별도 GUI
시뮬레이터(`./run-simulator.sh`)를 쓰되, 그쪽에는 이 조교가 붙어 있지 않다.

## 고친 뒤 데이터 다시 만들기

`teacher.json`을 고치면 기존 데모는 그대로이므로 **새로 생성**해야 한다.

```bash
FORCE=1 VLA_EPISODES=200 ./ml/make-vla-data.sh
```

일부만 확인하려면:

```bash
VLA_TEACHER=ml/vla/teacher.json VLA_EPISODES=5 FORCE=1 ./ml/make-vla-data.sh
```

그다음:

```bash
./ml/train-vla.sh
```

## VLM의 “teacher”는 따로 있다

VLM은 행동을 배우는 게 아니라 **이미지+질문 → 정답 JSON**을 배운다.

- 정답 라벨 생성: `simulator/tools/dataset.cpp` + `ml/vlm/vqa.py`
- 정답 종류: **다음 step** (`ai::rule_steps`, 엔진과 같은 함수), detect(보이는 물체), where(마커 위치) — 자세한 것은 [../vlm/VLM.md](../vlm/VLM.md)
- 손실: 답 토큰 cross-entropy
- 보상/환경 루프 없음

즉 VLM의 teacher는 **자동 라벨러(labeler)** 이고, VLA의 teacher는 **행동 조교**다.
둘 다 시뮬레이터의 진실값을 사용해 데이터를 만든다.

## v5 학습 (2026-12-01) — 새 조교(뻗기·흔들기) + 전류 입력

- 데이터: `VERSION=v5 VLA_EPISODES=200` → 성공 회차 144 (pick 87 · place 50 · press 7), 실패 56 (place `stuck` 35 · press `stuck` 12 · pick `ik` 6 · pick `stuck` 3). 학습에는 성공 회차만 쓴다 → **press 7회는 적다**.
- 입력: 상태 29차원의 `cur0~4`(관절·그리퍼 전류)는 원래 들어 있었다. 전류 스케일을 1.0 → 0.5 로 바꿨다 (시뮬레이터에서 그리퍼가 쥐면 0.05 → 0.45, `ml/vla/data.py`).
- 특징 추출 VLM: v4 merged (이때는 step 과제를 학습한 VLM 이 아직 없었다. 아래 v5-vlm5 에서 VLM v5 특징으로 바꿨다).
- test (회차 단위 분리, 1110 스텝): 관절 오차 0.076 rad · 그리퍼 열림/닫힘 일치 96.1 % · 부저 98.6 %. phase 별로는 reach 0.078 · pregrasp 0.087 · lift 0.093 · shake 0.106 · close 0.108 · descend 0.114.
- 이것은 한 스텝 행동의 오차이지 **닫힌 루프 성공률이 아니다** (시뮬레이터에서 head 로 pick 을 시켜 본 적 없다).

### v5 VLA head + VLM v5 특징 (`runs/v5-vlm5`)

특징 추출기를 step 과제로 학습한 VLM v5 merged 로 바꿔 같은 데모(144 성공 회차)로 head 를 다시 학습했다.
test 관절 오차 0.073 rad · 그리퍼 열림/닫힘 96.4 % · 부저 98.8 % (VLM v4 특징일 때 0.076 / 96.1 / 98.6 과 거의 같다 —
head 는 VLM 의 가중치를 고치지 않고 얼린 VLM 이 낸 벡터만 쓰기 때문에 VLM 이 바뀌어도 크게 달라지지 않았다).
VLA 는 VLM 의 "weight 를 이어받아 추가 학습" 하는 구조가 아니라 **얼린 VLM 의 마지막 hidden 벡터(576) + 깊이 격자(768) + 상태 29**
를 입력으로 받는 작은 head 만 학습한다. 그래서 VLM 을 다시 학습하면 VLA 특징을 다시 뽑아 head 를 다시 학습해야 한다 (`features.npz` 가 VLM 경로로 구분됨).
