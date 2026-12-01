# AI 재설계 — LLM · VLM · VLA 3층 구조

상태: **설계안 (합의 전)**. 합의되면 이 문서가 `documents/software-architecture/`의 AI 부분을 대신한다.

## 1. 한 줄

```
사람 말 ─▶ prompt_input ─▶ coordinator ─┬─▶ llm/plan    : 말     → task 목록
                                        ├─▶ vlm/step    : task   → step 목록 (앞 것만 실행, 매번 다시)
                                        ├─▶ vla/execute : step   → 행동 벡터 청크 (4 Hz)
                                        └─▶ Nav2 · MoveIt · 부저 · scheduler … (모델 없이 되는 step·task)
```

- 노드 사이는 **action**이다. goal = 요청, feedback = 주기 상태, result = 끝, cancel = 취소.
- 모든 payload는 `srf::msgs::String` JSON.
- 모델 서버(`tools/{llm,vlm,vla}_server.py`)는 **도메인 로직 없는 프록시**다. 모델을 돌리고 모델을 바꾸는 일만 한다.
  프롬프트 조립, 검증, 재시도는 전부 엔진 노드가 한다.
- **coordinator**는 모델이 아니다. 출력을 검증하고, 이력을 들고, 층 사이를 잇고, 재시도·취소·정지를 맡는다.
  "분리수거는 이 순서로" 같은 순서는 더 이상 코드에 없다 (규칙 폴백만, §6).

## 2. 용어

| 말 | 뜻 | 누가 만든다 |
|---|---|---|
| job | 사람 문장 한 건 = `coordinator/task` goal 하나 | prompt_input |
| task | 큰 일 하나. `{"task": 이름, ...인자}` | LLM |
| step | task를 이루는 짧은 동작 하나. `{"step": 이름, ...인자}` | VLM (또는 direct task면 coordinator) |
| action | VLA가 내는 행동 벡터 (v, w, j1~j4, gripper, buzzer, arm_speed) | VLA |
| history | 지금 job에서 끝난 task·step과 결과 | coordinator |

## 3. 어휘 (모델이 고를 수 있는 것)

어휘는 **coordinator가 소유**하고 `coordinator/vocabulary`(래치)로 낸다. llm·vlm 노드가 이걸 읽어 프롬프트에 넣는다.
모델이 어휘 밖의 이름이나 잘못된 인자를 내면 coordinator가 거부한다 (재요청 1회 → 실패).

### 3.1 task (LLM 출력)

| task | 인자 | 종류 |
|---|---|---|
| `sort` | `target`: can·pet·paper·all, `where`?: here, `when_bin_full`?: request_empty·stop | **vision** |
| `press` | `button`: supply·empty_can·empty_pet·empty_paper | **vision** |
| `describe` | `question` | vision (vlm/query 한 번) |
| `explore` | | direct (탐사 + vlm/detect) |
| `go_to` | `place` (지도 마커 이름) | direct |
| `remember_place` | `name`, `role`?: place·start | direct |
| `save_map` | `name`? | direct |
| `drive` | `direction`: forward·backward·left·right, `meters`? `degrees`? | direct |
| `arm_preset` | `preset`: home·stow | direct |
| `buzzer` | `melody` | direct |
| `dance` | `style` | direct |
| `hide` · `approach` | | direct |
| `schedule_add`·`_update`·`_remove`·`_list`·`_history`·`_run`·`_cancel` | (지금과 같음) | direct |
| `reply` | `text` | direct (말로 답만. 할 수 없는 요청도 이것) |

- **vision** task만 VLM이 step을 만든다. **direct** task는 coordinator가 step 하나로 바로 실행한다 (모델이 틀릴 여지를 줄인다).
- `sequence`는 없어진다. task 목록 자체가 순서다.
- `stop`(비상 정지)은 task가 아니다. 규칙으로 바로 처리한다 (§7).

### 3.2 step (VLM 출력)

| step | 인자 | 실행 |
|---|---|---|
| `navigate` | `marker` (지도 마커: work_mat_approach, bin_can_approach …) | Nav2 |
| `pick` | `category`, `bbox` [x0,y0,x1,y1] 0~1000 | vlm 노드가 bbox→3D, vla/execute kind=pick |
| `place` | `bin`: bin_can·bin_pet·bin_paper | vla/execute kind=place |
| `press` | `button` (마커 이름) | vla/execute kind=press |
| `turn` | `degrees` | 바퀴 (찾기·시야 바꾸기) |
| `wait` | `seconds`, `reason` | 기다림 (사람이 지나간다 등) |
| `done` | `reason` | task 성공 끝 |
| `fail` | `reason`: absent·ambiguous·unreachable·bin_full … | task 실패 끝 |

검증(`verify_pick`·`verify_place`)은 따로 없다. step이 끝나면 **새 영상 + 그 step 결과**로 vlm/step을 다시 부르고,
VLM이 "쥐었다 → place" 또는 "놓쳤다 → 다시 pick"을 고른다. 시뮬레이터 truth는 학습 라벨과 시험에만 쓴다.

### 3.3 action (VLA 출력)

출력 차원은 **모델 구조로 고정**이다 (입력으로 주는 목록이 아니다). 지금과 같은 9차원:
`v, w, j1, j2, j3, j4, gripper, buzzer, arm_speed`. 8스텝 청크, 4 Hz, 앞 4스텝 실행 후 다시 묻는다.
vla 노드가 한계로 자르고 명령(cmd_vel, 팔 목표, 그리퍼, 부저)으로 바꾼다. 서버 `/health`가 action 이름을 알려 주고,
노드는 시작 때 자기 것과 맞는지 검사한다 (안 맞으면 vla/execute 거부).

## 4. 노드와 action

모든 action은 goal·feedback·result가 String JSON이다.

### prompt_input (거의 그대로)
- service `prompt/submit`·`prompt/cancel`·`prompt/stop` → action `coordinator/task`
- topic `prompt/status`

### coordinator
- action `coordinator/task`
  - goal `{"text"}`
  - feedback (0.3 s 솎음)
    `{"stage": "planning|task|step|done|failed|cancelled", "tasks": [...상태], "task_index", "steps": [...상태], "step_index", "detail"}`
  - result `{"ok", "tasks", "history", "error"?}`
- service `coordinator/stop` (비상 정지)
- topic `coordinator/vocabulary` (래치), `coordinator/job` (래치, 지금 job 전체 — 지금의 coordinator/plan)

job 실행:
```
tasks = llm/plan(text, history)                        # 검증 실패면 1회 재요청
for task in tasks:
  if direct(task): run_direct(task); continue
  loop (최대 N step, 최대 T 초):
    steps = vlm/step(task, history)                    # 검증; 실패면 규칙 폴백(§6)
    s = steps[0]                                       # 나머지는 화면 표시용
    if s.step in (done, fail): break
    result = run_step(s)                               # Nav2 / vla/execute / turn / wait
    history.append(s, result)
  if task failed and 남은 task가 그 결과에 기대면: job 실패
```

### llm — action `llm/plan` (지금 `llm/parse` 대신)
- goal: `{"text", "history": [...]}`
- 노드가 붙이는 것
  - `coordinator/vocabulary`의 task 목록
  - `robot_context` 요약: 위치, 아는 장소, **VLM이 본 물체 글 요약**, 지금 job, 스케줄
- 영상은 넣지 않는다. LLM은 글만 본다. 장면은 VLM이 글로 바꿔 준다.
- 출력: Ollama `format`에 JSON 스키마를 줘서 강제한다. `{"tasks":[{"task":..., ...}], "reply": "사람에게 할 말"}`
- result `{"ok", "model", "tasks", "reply"}`
- action `llm/ask`(자유 질문)는 유지한다. `reply`·`describe`로 흡수할 수 있으면 나중에 지운다.

### vlm — action `vlm/step` (새로), `vlm/query`·`vlm/detect` 유지, `vlm/select` 삭제
- goal: `{"task": {...}, "history": [마지막 K=4 step과 결과]}`
- 노드가 붙이는 것
  - 최신 컬러 영상
  - 화면 안 지도 마커 상자 (지금 marker_context)
  - step 어휘
  - **상태 요약 한 줄**: 위치·가까운 마커, 그리퍼 열림·쥠, 앞 장애물 거리, 바구니 채움
- 센서 원본(라이다 배열·깊이 영상)은 넣지 않는다.
- 출력: `{"steps":[{"step":..., ...}], "seen":[{"category","bbox"}]}`
- `pick`이면 노드가 bbox → 깊이 + TF → `target_xyz`(base_link)를 붙여 돌려준다. 3D를 못 구하면 그 step은 `fail unreachable`로 바꾼다.
- result `{"ok", "steps", "seen", "answer"(원출력)}`

### vla — action `vla/execute` (거의 그대로)
- goal: `{"step": {...}, "target_xyz"?, "instruction"}`
  - instruction은 step에서 **한 함수로** 만든다 (학습과 같은 글자): `"pick the can"`, `"place into bin_can"`, `"press button_supply"`
- 4 Hz 루프는 그대로: 관측(29 상태 + RGB + 깊이) → 청크 → 4스텝 실행
- feedback (4 Hz) `{"t", "action", "clipped", "phase"?}`
- result `{"ok", "reason": "settled|timeout|cancelled|blocked", "steps"}`

### ai_context (그대로)
`robot_context` 5 Hz. 각 노드가 여기서 자기에게 필요한 요약만 꺼낸다 (`ai_prompt.cpp`에 층별 요약 함수 추가).

## 5. 모델 서버 (`tools/*_server.py`) — 프록시만

| 서버 | 지금 | 바꿀 것 |
|---|---|---|
| llm | Ollama `/api/chat` 프록시, 모델 고정 (`--model`) | `GET /models` (Ollama `/api/tags` 전부), `POST /model {"name"}`, `GET /` 선택 페이지 — vlm·vla와 같은 모양 |
| vlm | `/query`, `/models`, `/model` | 그대로 (프롬프트는 노드가 만든다) |
| vla | `/act`, `/models`, `/model` | `/health`에 action 이름 추가 |

엔진 쪽 `llm/models`·`llm/model`은 vlm·vla 노드와 같은 방식으로 추가한다 (viz AI 패널에서 고른다).

## 6. 규칙 폴백 (학습 전에도 돌게)

`vlm/step`을 새로 학습하기 전에는 VLM이 step을 못 만든다. coordinator에 **StepPolicy** 둘을 둔다:
- `model`: vlm/step 호출
- `rule`: 지금 `sort`·`press_button` 순서를 "다음 step 고르기" 함수로 옮긴 것.
  입력은 vlm/step과 같은 (task, history, 상태)다. 물체 선택만 `vlm/detect`로 한다.

파라미터 `step_policy: rule|model`. 학습 데이터의 정답 라벨도 이 규칙과 시뮬레이터 truth로 만든다 → 같은 함수 하나.

## 7. 안전

- "멈춰·정지·stop"은 prompt_input에서 규칙으로 바로 `coordinator/stop` (지금과 같음). 모델을 거치지 않는다.
- 모든 action에 시간 제한. 응답 없음 → goal 취소 → step 실패 (지금과 같음).
- task 하나의 step 수 상한 (기본 40)과 시간 상한. VLM이 같은 step을 3번 연속 실패하면 task 실패.
- keepout 구역, 속도 구역은 Nav2·vla 노드 한계가 그대로 지킨다. 모델 출력은 언제나 잘린다.

## 8. 학습 (`ml/`)

학습 입력과 추론 입력의 글자가 같아야 한다. 프롬프트 조립은 **한 곳**에서 한다.
- C++ 노드: `ai_prompt.cpp`
- Python 학습: `ml/common/prompts.py`
- 시험: 같은 입력에 같은 글자가 나오는지 고정 예제로 검사한다 (`tests/test_prompts.cpp` + `ml/common/test_prompts.py`가 같은 fixture JSON을 읽는다).

| 모델 | 샘플 | 데이터 | 비고 |
|---|---|---|---|
| LLM | (문장 + task 어휘 + 상황 요약) → `{"tasks","reply"}` | `ml/llm/cases.jsonl` (손으로 + 생성) | 처음엔 학습 없이 few-shot + 스키마. 이 파일은 회귀 시험용 |
| VLM step | (영상 + 마커 맥락 + task + history + 상태 요약) → `{"steps","seen"}` | 시뮬레이터 데이터 공장. 정답 = §6 규칙 + truth. 실패 상황(놓침·가림·꽉 참)도 일부러 만든다 | 새 과제. select는 이것으로 대체, detect는 유지 |
| VLA | (영상 + 깊이 + 29 상태 + step instruction) → 8×9 청크 | 지금 데이터 (`vla_demos`). instruction만 step에서 만드는 함수로 | 거의 그대로 |

## 9. 지우는 것

- coordinator: `sort()` 순서, `verify_pick/place`, `sequence`, `steps_for()`, `rule_plan` → task/step 루프 + StepPolicy(rule)로
- llm: `llm/parse`, intent 단일 plan → `llm/plan`
- vlm: `vlm/select` → `vlm/step`
- 토픽: `coordinator/skills` → `coordinator/vocabulary`, `coordinator/plan` → `coordinator/job`
- viz `plugins/ai.js`: job·task·step 2단 표시로

## 10. 순서

1. 이 문서 합의
2. coordinator 재작성 (task/step 루프, 어휘, StepPolicy=rule) + llm/plan
   → 학습 없이 시뮬레이터에서 지금과 같은 분리수거가 돌아야 한다
3. llm 서버 모델 선택 + 엔진 llm/models·llm/model
4. vlm/step 노드 + 프롬프트 공용화 + 데이터 공장 + 학습 → `step_policy=model`
5. vla instruction 정리 + 재학습
6. viz 갱신, 문서 정리 (`software-architecture/` 갱신)
