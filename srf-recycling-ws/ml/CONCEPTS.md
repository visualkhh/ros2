# VLM · VLA · Teacher 개념 정리

이 문서는 “VLA는 어떻게 학습하는가”, “teacher는 어디에 있고 무엇을 아는가”,
“긴 자연어는 어디서 처리되는가”를 코드 기준으로 정리한다.

> 코드: `simulator/tools/vla_demos.cpp`, `simulator/tools/dataset.cpp`,
> `ml/vlm/vqa.py`, `ml/vla/{data,features,train}.py`,
> `engine/nodes/coordinator/coordinator.cpp`, `engine/nodes/vla/vla.cpp`

---

## 0. 한눈에

| 구성 | 역할 | 입력 | 출력 |
|---|---|---|---|
| LLM (`ml/llm`) | 긴 자연어 → intent/slot | 사용자 문장 | `pick`, `place`, `press`, `status` ... |
| Coordinator (`engine/nodes/coordinator`) | intent → 작업 순서 | LLM 결과, VLM 결과 | `kind`, `target_xyz`, `bin` ... |
| VLM (`ml/vlm`) | 이미지 + task·상태·이력 → 다음 step 목록 | RGB, step 질문 (`ai::step_prompt`) | `{"steps":[{"step":"pick","category","bbox"}, …]}` (예전 select/hold 는 step 으로 합쳐졌다) |
| VLA (`ml/vla`) | 짧은 지시 + 관측 → 행동 | RGB, depth, state 29, instruction | action chunk 8×9 |
| Teacher (시뮬레이터 조교) | 진실값 + kind → 정답 행동 | 시뮬레이터 truth, kind | `action` 라벨 |
| Simulator | 데이터 공장 · 평가 환경 | - | RGB, depth, state, truth |

### 런타임 흐름

```text
사용자 자연어
   │
   ▼
LLM  ── intent/slot ──▶  Coordinator
                              │
              ┌───────────────┼────────────────┐
              ▼               ▼                ▼
          VLM 선택        Nav2 이동         VLA 동작
       (무엇을 집을까)   (매트/바구니 앞)   (바퀴·팔·그리퍼)
```

### 데이터 생성 흐름

```text
시뮬레이터 truth (물체/바구니/버튼/관절/holding)
   │
   ▼
Teacher (phase 상태머신 + IK + P제어)
   │
   ▼
(관측, 정답 action) 을 steps.jsonl 에 기록
   │
   ▼
VLA head 가 action 을 모방 (behavior cloning)
```

---

## 1. VLA는 RL이 아니다

현재 VLA는 **모방학습(behavior cloning)** 이다.

```text
VLA 입력:  VLM feature(RGB + instruction) + state 29 + depth
VLA 출력:  action chunk 8 × 9
           v, w, j1..j4, gripper, buzzer, arm_speed
손실:      smooth L1 + BCE
정답:      teacher 가 기록한 action
```

| | RL (Isaac Sim 스타일) | 현재 VLA (BC) |
|---|---|---|
| 학습 루프 | `env.step(action)` → obs, reward, done | 데이터셋 `(obs, action)` |
| 정답 | 보상으로 간접 학습 | teacher action 이 직접 정답 |
| 탐험 | 있음 | 없음 |
| 보상함수 | 필수 | 없음 |
| 환경함수 | 학습 중 계속 호출 | 데이터 생성/평가할 때만 |
| 목적함수 | return 최대화 | action loss 최소화 |

즉 학습 중에는 시뮬레이터를 돌리지 않는다. 시뮬레이터는 **데모를 만들 때**와
**학습된 정책을 평가할 때**만 쓰인다.

### RL로 바꾸려면

별도로 필요한 것:

```text
env.reset() / env.step()
reward = grasp 성공 + lift 높이 + bin 착지 - 충돌 - 시간
termination / truncation
병렬 env
PPO / SAC
```

가능하지만 pick/place는 **스크립트 조교 + 모방학습이 훨씬 효율적**이다.
원하면 “BC로 초기화 → RL fine-tuning” 형태로 later 붙일 수 있다.

---

## 2. Teacher는 어디에 있고 무엇을 아는가

### 위치

| 무엇 | 파일 |
|---|---|
| Teacher phase/IK/제어 로직 | `simulator/tools/vla_demos.cpp` |
| Teacher 물리 파라미터 | `ml/vla/teacher.json` |
| Teacher 설명 | `ml/vla/teacher.md` |

`teacher.json`은 **자연어를 이해하는 파일이 아니다.**
`standoff`, `pitch`, `grip_open` 같은 물리 파라미터만 담는다.

### Teacher가 아는 것 (privileged state)

데모를 만들 때 teacher는 시뮬레이터 내부 진실값을 본다.

- 대상 물체의 실제 위치·크기·카테고리
- 바구니 위치·높이
- 버튼 위치
- 로봇 위치·관절 상태
- `robot->holding()` (쥐었는지)
- `world.button_presses()` (버튼 눌렸는지)
- `world.bin_containing()` (바구니에 들어갔는지)

VLA는 런타임에 이 진실값을 보지 못한다. 데이터를 만들 때만 teacher가 본다.

### 정답 행동을 계산하는 방식

```text
pick:
  approach   → 바퀴로 대상 앞 standoff_pick m까지
  pregrasp   → IK로 물체 위 자세
  descend    → IK로 아래
  close      → 그리퍼 닫기
  lift       → 들어올리기
  carry      → ready 자세

place:
  over_bin   → IK로 바구니 위
  open       → 그리퍼 열기
  retreat    → 팔 빼기

press:
  above_press → 버튼 위
  press       → 누르기
  release     → 떼기
  retreat     → 팔 빼기
```

바퀴는 대상 방향/거리로 비례 제어한다.

```cpp
bearing = atan2(ty, tx + shoulder_offset);
a.w = clamp(base_w_gain * bearing, -base_max_w, base_max_w);
a.v = clamp(base_v_gain * (tx - standoff), base_min_v, base_max_v);
```

팔은 목표 위치를 IK로 관절각으로 바꾼다.

```cpp
auto q = expert.ik(target_x, target_y, target_z, pitch, current_q);
step_toward(a.joints, *q, joint_step);
```

이렇게 계산된 `v, w, joints, gripper, buzzer, arm_speed`를
매 0.25초마다 `steps.jsonl`의 `action`에 저장한다.

### “정답”의 의미

> Teacher가 하는 행동이 곧 정답이다.

사람이 라벨링하는 게 아니라 **규칙 기반 조교의 판단이 정답의 정의**다.

- teacher가 서툴면 VLA도 서툰 행동을 배운다.
- `teacher.json`을 바꾸면 정답 자체가 바뀐다.
- 바꾼 뒤에는 데모를 다시 만들어야 한다.

### 성공/실패 판정

- `close` 후 `robot->holding()` → 집기 성공
- `open` 후 `world.bin_containing(item)` → 놓기 성공
- `world.button_presses()` 증가 → 버튼 성공
- 실패 시 `reason = missed / wrong_bin / stuck ...`
- 성공한 회차만 VLA 학습에 쓴다.

### 티쳐를 눈으로 보기

```bash
./build/srf_recycling_ws_vla_demos \
  --out /tmp/vla-view \
  --episodes 5 \
  --seed 7 \
  --teacher ml/vla/teacher.json \
  --view
```

D435 카메라 화면 + `phase / step / action`이 실시간으로 보인다.
`--view`는 로봇 카메라 시점이며, 월드 전체 3D 뷰는 별도 GUI 시뮬레이터의 영역이다.

---

## 3. VLM은 무엇을 학습하는가

VLM은 행동을 배우지 않는다. **이미지 + 질문 → 정답 JSON**을 배운다.

```text
입력:  이미지 + 질문
출력:  {"decision":"select", "reason":"normal",
        "target":{"category":"can", "bbox":[...]}}
       또는
       {"decision":"hold", "reason":"ambiguous"}
```

- 손실: 답 토큰 cross-entropy
- 보상/환경 루프 없음
- 정답 라벨러:
  - `simulator/tools/dataset.cpp` — 장면 truth로 category/bbox/정상·모호·부재 생성
  - `ml/vlm/vqa.py` — Q&A JSONL로 변환

즉 VLM의 teacher는 **행동 조교가 아니라 라벨러(labeler)** 다.

VLM이 배우는 것:

- 물체 인식(category, bbox)
- `select` vs `hold`
- `normal` / `ambiguous` / `absent` 판단

VLM이 배우지 않는 것:

- “집고 → 이동하고 → 놓아라” 같은 다단계 계획
- 바퀴/팔의 low-level action

계획은 coordinator/LLM이 만든다.

---

## 4. 긴 자연어는 어디로 가는가

**VLA와 teacher에는 긴 자연어가 직접 들어가지 않는다.**

```text
사용자: "저기 있는 캔 좀 집어서 캔통에 넣어줘"
   │
   ▼
LLM: intent = pick, category = can
   │
   ▼
Coordinator: kind = "pick", target_xyz = ..., bin = "bin_can"
   │
   ▼
VLA: instruction = "pick up the can"   ← 짧은 문장
     RGB + depth + state
     → action 8×9
```

데이터 생성 때도 마찬가지다. 생성기가 `kind`와 `instruction`을 정해 준다.

```cpp
run_episode("pick", item, "pick up the " + word, ...);
run_episode("place", item, "put the " + word + " in the " + category + " bin", ...);
run_episode("press", item, "press the empty bins button", ...);
```

Teacher는 `instruction` 내용을 파싱하지 않는다. `kind`와 진실값으로 행동을 계산한다.
`instruction`은 VLA가 “pick인지 place인지”를 구분하는 언어 조건으로만 쓰인다.

### 왜 이렇게 나누나

- LLM이 긴 자연어·모호성을 정규화
- VLA는 짧고 일관된 지시만 배우면 됨
- Teacher는 `kind`만 알면 정확한 라벨 생성 가능
- 디버깅·교체가 쉽다 (LLM만 바꾸기, VLA만 바꾸기)

End-to-end VLA(OpenVLA/π0 계열)는 긴 자연어를 직접 먹지만,
그만큼 훨씬 많은 언어-행동 데이터와 GPU가 필요하다.

---

## 5. VLA가 하지 않는 것

| 일 | 담당 |
|---|---|
| 긴 자연어 이해 | LLM |
| 작업 순서 결정 (pick→nav→place) | Coordinator |
| 지도 기반 주행 | Nav2 |
| 물체 선택/보류 | VLM |
| 바퀴·팔 low-level action | VLA |
| 정답 action 생성 | Teacher (데이터 생성) |

VLA는 “무엇을 할지”를 스스로 계획하지 않는다.
Coordinator가 준 `kind`/`instruction`/`target_xyz` 안에서 동작을 모방한다.

---

## 6. 데이터 형식

`artifacts/datasets/vla/<VERSION>/episodes/*/steps.jsonl`:

```json
{
  "step": 0,
  "phase": "approach",
  "state": {
    "odom": {"v": 0, "w": 0},
    "arm": {"position": [0, -1.75, 1.344, 0.9023, 0]},
    "ee": [0.0145, 0, 0.1573, 0.4963, 0],
    "target_xyz": [0.6772, 0.4146, 0.0044],
    "bin_xyz": [-2.9601, 1.5602, 0.09]
  },
  "action": {
    "v": 0,
    "w": 0.5,
    "joints": [0, -1.515, 1.109, 0.7],
    "gripper": 0.019,
    "buzzer": 1,
    "arm_speed": 0.94
  },
  "truth": { "...": "분석용" }
}
```

| 필드 | 학습에 쓰나? |
|---|---|
| `rgb`, `depth` | ✅ 입력 |
| `state` | ✅ 입력 |
| `action` | ✅ 정답 |
| `truth` | ❌ 분석용 |
| `phase` | ❌ 분석/평가용 |

런타임에는 `truth`가 없다. `target_xyz`는 VLM bbox + depth + TF,
`bin_xyz`는 map marker + TF로 만든다.

---

## 7. Pick / Place / Press 순서

### Pick

```text
approach → pregrasp → descend → close → lift → carry
```

pick 데모는 “들고 ready 자세”에서 끝난다.

### 이동

```text
Nav2: work_mat_approach → bin_<category>_approach
```

이 이동은 VLA가 아니라 Nav2가 한다.

### Place

```text
over_bin → open → retreat
```

place 데모는 바구니 앞에서 시작한다 (데모에서는 Nav 대신 순간이동).

### Press

```text
above_press → press → release → retreat
```

호출 버튼(리필/비우기)을 누르는 회차.

---

## 8. Teacher 파라미터 바꾸기

`ml/vla/teacher.json`:

- `standoff_pick/press/place`
- `base_max_v`, `base_max_w`, `base_v_gain`, `base_w_gain`
- `joint_step_min/max`
- `pregrasp_dz`, `descend_dz`, `lift_dz`
- `pregrasp_pitch`, `descend_pitch`, `lift_pitch`
- `place_drop_dx`, `place_over_dz`, `place_over_pitch`
- `press_above_dz`, `press_dz`, `press_release_dz`, `press_pitch`
- `grip_open`, `grip_close`, `ready_pose`

바꾼 뒤:

```bash
FORCE=1 VLA_EPISODES=200 ./ml/make-vla-data.sh
./ml/train-vla.sh
```

일부만 확인:

```bash
VLA_EPISODES=5 FORCE=1 ./ml/make-vla-data.sh
```

---

## 9. 파일 지도

| 역할 | 파일 |
|---|---|
| VLM 데이터 라벨러 | `simulator/tools/dataset.cpp`, `ml/vlm/vqa.py` |
| VLA teacher | `simulator/tools/vla_demos.cpp` |
| VLA teacher 파라미터 | `ml/vla/teacher.json` |
| VLA 데이터 읽기 | `ml/vla/data.py` |
| VLA feature 추출 | `ml/vla/features.py` |
| VLA head 학습 | `ml/vla/train.py` |
| VLA 평가 | `ml/vla/evaluate.py` |
| VLA ONNX | `ml/vla/export_onnx.py` |
| 런타임 VLA 서버 | `tools/vla_server.py` |
| 런타임 VLA 노드 | `engine/nodes/vla/vla.cpp` |
| 전체 미션 순서 | `engine/nodes/coordinator/coordinator.cpp` |

---

## 10. 한 줄 요약

```text
VLM  = 이미지+질문 → 선택/보류 (지도학습, 라벨러가 정답 생성)
VLA  = 짧은 지시+관측 → action (모방학습, teacher가 정답 생성)
Teacher = 시뮬레이터 진실값 + kind → 정답 action
LLM/Coordinator = 긴 자연어 → 짧은 구조화 명령
Nav2 = 바구니/매트까지 주행
```
