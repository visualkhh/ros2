# AI 구조 — LLM · VLM · VLA 3층

상태: **구현됨 (2026-12-01)**. 단, VLM 은 아직 step 과제를 학습하지 않았다 → `vlm` 노드 `step_policy=rule` (§6).
`documents/software-architecture/` 의 AI 부분(llm/parse · vlm/select · coordinator/plan)은 이 문서 이전 구조다.

## 1. 한 줄

```
사람 말 ─▶ prompt_input ─▶ coordinator ─┬─▶ llm/plan    : 말 + 영상 + 상황 + 지난 job  → task 목록
                                        ├─▶ vlm/step    : task + 영상 + 로봇 상태 + 이력 → step 목록 (첫 것만 실행, 매번 다시)
                                        ├─▶ vla/execute : step + 영상 + 깊이 + 관절·바퀴  → 행동 벡터 청크 (4 Hz)
                                        └─▶ Nav2 · MoveIt · 부저 · scheduler · explore …  (모델이 필요 없는 것)
```

- 노드 사이는 **action** — goal = 요청, feedback = 주기 상태, result = 끝, cancel = 취소. payload 는 `srf::msgs::String` JSON.
- 모델 서버 `tools/{llm,vlm,vla}_server.py` 는 **도메인 로직 없는 프록시**: 모델을 돌리고, 모델 목록·교체만 한다.
  프롬프트 조립 · 검증 · 재시도는 전부 엔진 노드.
- **coordinator 는 모델이 아니다**: 출력 검증 · 이력 · 층 사이 전달 · 재시도 상한 · 취소 · 정지. "분리수거는 이 순서" 같은 순서는 없다.

## 2. 용어

| 말 | 뜻 | 만드는 곳 |
|---|---|---|
| job | 사람 문장 한 건 = `coordinator/task` goal 하나 | prompt_input (또는 scheduler) |
| task | 큰 일 하나 `{"task": 이름, ...인자}` | LLM |
| step | task 를 이루는 짧은 동작 `{"step": 이름, ...인자}` | VLM (vision task) |
| action | VLA 행동 벡터 `v, w, j1~j4, gripper, buzzer, arm_speed` | VLA |
| history | 지금 task 에서 끝난 step 과 결과 / 지난 job 5개 | coordinator |

## 3. 어휘 — `engine/nodes/ai/vocabulary.cpp` 표 하나

LLM 프롬프트(설명·예시) · LLM 출력 스키마 · coordinator 검사가 모두 이 표에서 나온다. 화면은 `coordinator/vocabulary` 로 본다.

### task (LLM)

| task | 인자 | 종류 |
|---|---|---|
| sort | target: can·pet·paper·all, where?: work_mat·here, when_bin_full?: stop·request_empty | **vision** |
| press | button: supply·empty | **vision** |
| reply | text — 질문·인사·할 수 없는 일에 말로만 답 (LLM 이 영상을 보고 답한다) | direct |
| go_to | place (아는 지도 마커만) | direct |
| remember_place · save_map · explore | name, role | direct |
| drive · arm_preset · buzzer · dance · hide · approach | | direct |
| schedule_add · _update · _remove · _list · _history · _run · _cancel | name, when, command, enabled | direct |

vision task 만 VLM 이 step 을 만든다. direct task 는 coordinator 가 바로 실행한다 (모델이 틀릴 곳을 줄인다).
여러 일은 task 목록 자체가 순서다 (예전 sequence 없음). 비상 정지는 task 가 아니다 (§7).

### step (VLM)

| step | 인자 | 실행 |
|---|---|---|
| navigate | marker | Nav2 (`_approach` 마커가 있으면 그리로) |
| pick | category, bbox [0~1000] (+ vlm 노드가 붙이는 target_xyz) | vla/execute, 끝나면 팔 접기 |
| place | bin: bin_can·bin_pet·bin_paper | vla/execute |
| press | button: supply·empty | vla/execute |
| turn | degrees | 바퀴 |
| wait | seconds, reason | 기다림 |
| done | reason | task 성공 끝 |
| fail | reason: absent·ambiguous·bin_full·unreachable·pick_failed·place_failed·press_failed·navigate_failed·no_depth | task 실패 끝 + 알람 |

검증 step 은 따로 없다. step 이 끝나면 **새 영상 + 그 결과(이력)** 로 vlm/step 을 다시 부르고, VLM 이 "쥐었다 → place" /
"놓쳤다 → 다시 pick" 을 고른다.

### action (VLA)

출력 차원은 모델 구조로 고정 (입력 목록이 아니다). vla 노드가 한계로 자르고 명령으로 바꾼다. 지시문은 step 에서
`ai::vla_instruction` 이 만든다 — VLA 학습 데이터(`simulator/tools/vla_demos.cpp`)와 글자까지 같다.

## 4. 노드와 action

| 노드 | action / service | goal → result |
|---|---|---|
| prompt_input | service prompt/submit · preview · cancel · stop, topic prompt/status | 문장 → coordinator/task |
| coordinator | action coordinator/task | 문장 → feedback {"stage": planning·planned·task·step·progress·notice} → {"ok","answer","job","error"?} (끝 stage: done·failed·cancelled) |
| | action coordinator/preview | 문장 → {"ok","tasks"} (실행 안 함) |
| | service coordinator/stop · topic coordinator/job (래치) · coordinator/status · coordinator/vocabulary | |
| llm | action llm/plan · service llm/models · llm/model | {"text","history","rejected"?} → {"ok","model","tasks"} |
| vlm | action vlm/step · vlm/detect · service vlm/models · vlm/model · param step_policy | {"task","history"} → {"ok","source","steps","observation"} |
| vla | action vla/execute · service vla/stop · vla/models · vla/model | {"step","instruction"?} → {"ok",...} (feedback 4 Hz) |

job 실행 (`coordinator.cpp`):
```
tasks = llm/plan(문장, 지난 job)            # 어휘 검사 실패 → 이유를 붙여 한 번 다시 → 또 틀리면 job 실패
for task in tasks:                          # 하나가 실패하면 나머지는 skipped
  direct → run_direct(task)
  vision → 반복 (최대 max_steps=60) { steps = vlm/step(task, 이력); s = steps[0]; 검사;
                                     done/fail 이면 끝; 결과 = run_step(s); 이력에 추가 }
```

## 5. 각 층의 입력 (사용자 설계 → 구현)

| 층 | 입력 | 구현에서 |
|---|---|---|
| LLM | 문장 · task 어휘 · 영상 · 상황 · 작업 내역 | 영상은 최신 프레임 그대로 · 상황 = robot_context 글(장소·VLM 이 본 물체·지금 job·스케줄·센서 요약) · 작업 내역 = 지난 job 5개 |
| VLM | task · step 어휘 · 영상 · 상황 · 이력 · 센서 | 센서 **원본은 넣지 않고 요약**: 가까운 마커, 쥔 것, 바구니 채움, 화면 안 마커 상자. 이력은 마지막 4개 (`ai::step_prompt`) |
| VLA | step · 영상 · 상황 · 센서 | step → 지시문, RGB + 깊이 + 29 상태(관절·속도·전류·odom·라이다 앞·손끝·목표) — 지금과 같다 |

## 6. VLM step 정책 — 규칙 대체와 학습

`vlm` 노드 param `step_policy`:
- `rule` (기본): `ai::rule_steps` — 물체 고르기만 vlm/detect. 학습 전에도 분리수거가 돈다.
- `model`: SmolVLM2 sidecar 에 영상 + `ai::step_prompt` 글. 답이 어휘에 안 맞으면 규칙으로 대신한다 (source=rule_fallback).

같은 규칙이 **학습 라벨**이 된다: 시뮬레이터 데이터 공장이 (영상, step_prompt, rule_steps 답) 을 만든다 — **아직 안 함** (§9).

## 7. 안전

- "멈춰·정지·그만·stop" 은 prompt_input 이 규칙으로 바로 coordinator/stop. 모델을 거치지 않는다.
- 모든 하위 action 에 시간 제한 → 응답 없으면 goal 취소 → 실패.
- vision task 하나의 step 상한(60), 같은 step 연속 실패 상한(규칙: pick·place·press 3, navigate 2).
- 주행·회전은 odom 으로 재고 2 s 정체 = 막힘, 배터리·팔 온도·앞 장애물 안전 정지. VLA 출력은 언제나 한계로 잘린다.

## 8. 시험

- `tests/test_ai.cpp` — 어휘 검사, VLA 지시문, step 답 읽기, step 프롬프트 글자 고정, 규칙 정책 (분리수거 순환·없음·꽉 참·재시도·버튼)
- `tests/test_coordinator.cpp` — vlm 대역이 진짜 규칙 정책으로 작은 세계를 흉내: 분리수거 순환, task 순서, 꽉 차면 비우기,
  실패 알람·뒤 task 건너뜀, pick 재시도, 어휘 밖 step 거부, LLM 재질문, 지난 job 전달·reply, 미리 보기, 탐사, 장소, 선점, 취소, 정지, 숨기, 스케줄
- `tests/test_llm.cpp` — 스키마·프롬프트, 그리고 `SRF_RECYCLING_WS_LLM_LIVE=<게이트웨이>` 면 실제 모델로 8 문장

## 9. 남은 것

1. **VLM step 학습 데이터**: 시뮬레이터 데이터 공장(`simulator/tools/dataset.cpp`)이 `ai::step_prompt` + `ai::rule_steps` 로
   step 샘플을 내고, `ml/vlm` 이 그것으로 미세조정 → `step_policy=model`. 실패 상황(놓침·가림·꽉 참)을 일부러 넣는다.
2. 실기에서 "쥐었나"는 지금 이력으로만 추정한다 (시뮬레이터는 진실값). 그리퍼 위치·전류로 재는 것은 실기 시험 때.
3. LLM 회귀 문장을 예시 밖 말투로 늘리기 (ml/llm/README.md).
4. `documents/software-architecture/` 를 이 구조로 다시 쓰기.
