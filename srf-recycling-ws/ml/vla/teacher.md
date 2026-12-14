# VLA 조교 (teacher) — `ml/vla/teacher.json`

**목표**: VLA 가 따라 배울 "잘 집는 시범"을 사람 손 없이 수천 번 만든다.
시뮬레이터 안에서는 물체의 진짜 위치를 알 수 있으므로, 그 진실값을 보고 집는 **스크립트 조교**를 두고 그 행동을 정답으로 기록한다.
학습한 VLA 는 진실값을 못 보고 영상·팔 상태만 본다 — 조교는 "답안지를 보고 푸는 선생", VLA 는 "선생이 푸는 모습만 보고 배우는 학생" 이다.

조교 코드: `simulator/tools/vla_demos.cpp` (`srf_recycling_ws_vla_demos`). 파라미터만 `ml/vla/teacher.json` 으로 꺼내 두어, 다시 빌드하지 않고 고친다.

## 1. 한 회차 (`--pick-only`, 지금 쓰는 시범)

```text
장면 무작위 (normal 60 % / multi, 대상 종류 can·pet·paper, 물품 2~5, 상자 seed 로 1~3 — 코드가 넣는 방해물·사람·지게차 값은 효과 없음)
   │  대상은 팔이 닿는 자리에: 어깨에서 0.10~0.50 m · 좌우 ±90° · 누운 것은 긴 축 각도 고르게 · 30 % 는 벽·상자·수거함 옆 0~5 cm
   │  대상이 그 종류 중 가장 가까운 것이 되게 둔다 (지시문이 종류만 말하므로 화면만 보고 고를 수 있게)
   ▼
pregrasp (위) → descend (내리기) → close (닫기) → lift (들기, 든 자리에서 끝) — 실기 미션 MoveIt 집기와 같은 방법 · 같은 값
   │  10 Hz 마다 관측(손목 color · 정렬된 depth · 관절 위치/속도/전류 · odom · 라이다)과 조교 행동을 기록
   ▼
episodes.jsonl 한 줄 (success · reason · fail_phase · pick 분포) + episodes/<번호>/{rgb, depth_aligned, steps.jsonl}
```

- 대상 자리는 미션 집기로 위 · 쥘 자리 둘 다 계획이 나오는 곳만 쓴다.
- **몸은 서 있다** (바퀴 행동 늘 0). 다가가기는 미션 코드 몫이라 시범에 넣지 않는다.
- **집기 = 미션 MoveIt 집기** (`engine/nodes/mission/skills/pick.cpp` skill_pick_depth 의 스크립트 집기, 2026-12-14): 값은 미션 정책 파일
  (`artifacts/configs/policy/mission/<SRF_MISSION_POLICY, 기본 default>.yaml` 의 `pick`) 을 그대로 읽는다 — teacher.json 에 다시 적지 않는다.
  - 쥘 자리: 물체 가운데 위, 높이는 `grip_height` (`engine/nodes/mission/grasp.hpp`, 미션과 같은 함수) — 선 것은 윗면 `standing_grip_below_m` 아래, 누운 것은 높이의 30 % (`lie_z_*`).
  - 손목: 선 것 `wrist_standing_deg` · 누운 것 `wrist_lying_deg` 에 가까운 차례로 닿는 각 4 개까지 (`wrist_order`, 미션 arm_to 와 같다) → IK · 충돌 (손가락 ↔ 바닥은 뺀다) → 엔진 MoveIt 궤적 (`plan_trajectory`, 관절 공간 — 미션 arm_to 는 cartesian=false).
  - 위 (`pre_grasp_m`) 로 `grip_open` · `arm_fast` → 내리기 `arm_sweep` → 관절 그대로 `grip_closed` · 0.5 s → 위로 `arm_sweep` × 0.5. 한 동작은 궤적 시간 + 0.5 s 로 끝난다 (엔진 joint_trajectory_controller 처럼 닿았는지는 안 본다).
  - 끝에 쥐고 있으면 성공 — 못 쥐었으면 `missed`, 쥐었다가 들다 놓치면 `lost_on_lift`.
- **흔들기 시험** (기록 안 함): 성공한 회차는 든 자리에서 joint1 을 ±`shake_amp` 로 흔들어 보고, 놓치면 `lost_on_shake` 로 실패.
- 4 초 동안 진행이 없으면 `stuck`, IK (또는 충돌 없는 해) 가 안 나오면 그 phase 이름으로 `ik`. **성공한 회차만** 학습에 쓴다 (`to_lerobot.py`).
- **DART** (`--dart`, 기본 0.5 = 회차의 절반): 실행 행동에 가끔 잡음을 넣고 라벨은 깨끗한 행동으로 둔다 → "틀어졌을 때 되돌아오는 법" 을 배운다.
- 손목 카메라 장착 자세를 회차마다 조금 흩뜨린다 (`cam_jitter_*`, 그림에만) → 실기 장착 오차에 덜 민감하게.

`--pick-only` 없이 돌리면 옛 회차(0.45~0.85 m 떨어져 바퀴로 다가가 집기: reach → approach → …)를 만든다. 이때만 `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` · `joint_step_*` · `pregrasp_*` · `descend_*` · `lift_*` · `grasp_*` · `pet_lying_shift` · `reach_*` 가 쓰인다 (pick-only 집기 값은 미션 정책 파일).

## 2. 파라미터

`teacher.json` 에 없는 키는 `vla_demos.cpp` 의 `TeacherConfig` 기본값을 쓴다.

| 키 | 지금 값 | 단위 | 뜻 |
|---|---|---|---|
| `ready_pose` | [0, −1, 0.3, 0.7] | rad ×4 | 접은 (주행) 자세 — 회차 시작 |
| `shoulder_offset` | 0.08 | m | base_link → 팔 어깨(joint1) x 거리 |
| `joint_step_min` / `_max` | 0.05 / 0.25 | rad / 0.25 s | 한 칸 관절 변화 상한 — 회차마다 이 사이에서 뽑는다 (빠르고 느린 팔 둘 다 배우게) |
| `ready_tol` | 0.05 | rad | 자세 도달 판정 |
| `pregrasp_dz` / `pregrasp_pitch` | 0.07 / 35 | m / deg | 쥐는 점 위 높이 · 손목 하향각 (누운 것) |
| `descend_dz` / `descend_dz_lying` / `descend_pitch` | 0 / 0 / 45 | m / m / deg | 내려가는 높이 (선 것 / 누운 것) · 손목각 |
| `lift_dz` / `lift_pitch` | 0.12 / 20 | m / deg | 들어 올리는 높이 · 손목각 |
| `grasp_below_top` | 0.045 | m | 선 물품: 윗면에서 이만큼 아래를 쥔다 |
| `grasp_min_z` / `grasp_min_z_lying` | 0.03 / 0 | m | 쥐는 높이 하한 (선 것 / 누운 것) |
| `pet_lying_shift` | (기본 0.023) | m | 누운 PET: 병 가운데에서 바닥 쪽으로 옮겨 쥔다 |
| `reach_x` / `reach_z` / `reach_pitch` | 0.22 / 0.16 / 30 | m / m / deg | 옛 회차: 처음 뻗는 손끝 자리 |
| `shake_amp` / `shake_count` | 0.15 / 1 | rad / 회 | 흔들기 폭 · 횟수 |
| `pick_r_min` / `pick_r_max` | (기본 0.10 / 0.50) | m | 대상 자리: 어깨 → 물체 가운데 거리 |
| `pick_bearing_max` · `pick_lying_axis_max` | (기본 90) · 30 | deg | 대상 좌우 각 · 누운 것 긴 축 각 범위 — 실기 미션은 20° (realign_off_rad 0.35) 넘게 어긋나면 몸을 옮겨 맞춘 뒤 VLA 에 넘긴다. 60° 넘는 것은 손목을 못 돌려 조교도 1~2 % 였다 |
| `pick_wall_ratio` | (기본 0.3) | - | 대상을 벽·상자·수거함 옆에 두는 회차 비율 |
| `cam_jitter_m` / `cam_jitter_deg` | (기본 0.003 / 1.5) | m / deg | 손목 카메라 장착 흩뜨림 |
| `standoff_pick` · `base_*` · `approach_tol_*` · `align_tol_*` | 0.24 · … | | 옛 회차(바퀴로 다가가기)에서만 |

## 3. 고치고 확인하기

```bash
./ml/vla/teacher-eval.sh                               # 영상 없이 2400 회 (N · JOBS · OUT · VLA_TEACHER 로 바꾼다)
# → artifacts/datasets/vla/teacher-eval/report.md : 전체 성공률 · 실패 까닭(reason@phase) · 거리 · 좌우 각 · 누움 · 벽 거리 · 종류 · 물품별 성공률
#   90 % 아래는 '!', 30 회 아래는 '?' — 이 구간은 시범이 적거나 나쁘다
```

조교를 눈으로 보기 (창이 필요하다):

```bash
$SRF_RECYCLING_WS_BUILD_DIR/srf_recycling_ws_vla_demos --out /tmp/vla-view --episodes 5 --seed 7 --pick-only --dart 0 --view
```

`--view` 는 손목 카메라 화면과 지금 phase · step · 행동을 보여 준다.
`teacher.json` 을 고치면 이미 만든 시범은 그대로다 → 다시 만든다: `FORCE=1 VERSION=<새 이름> ./ml/vla/make-data.sh`, 그다음 `./ml/vla/train-smolvla.sh`.
