# AI 구조 — LLM · VLM · VLA 3층

상태: **구현됨 (2026-12-01)**. VLM v6 · VLA v5-vlm5 를 학습했다 (점수는 [ml/README.md](../ml/README.md)). `vlm` 노드 기본은 `step_policy=rule` — 규칙과 모델의 실제 비교는 아직 없다 (§6).
`documents/software-architecture/` 의 AI 부분(llm/parse · vlm/select · coordinator/plan)은 이 문서 이전 구조다.

## 1. 한 줄

```
사람 말 ─▶ prompt_input ─▶ coordinator ─┬─▶ llm/plan    : 말 + 영상 + 상황 + 지난 job  → task 목록
                                        ├─▶ vlm/step    : task + 영상 + 로봇 상태 + 이력 → step 목록 (첫 것만 실행, 매번 다시)
                                        ├─▶ vla/execute : step + 영상 + 깊이 + 관절·바퀴  → 행동 벡터 청크 (4 Hz)
                                        └─▶ Nav2 · MoveIt · 부저 · scheduler · explore …  (모델이 필요 없는 것)
```

- 노드 사이는 **action** — goal = 요청, feedback = 주기 상태, result = 끝, cancel = 취소. payload 는 `srf::msgs::String` JSON.
- **단어 매칭 지름길은 없다.** "멈춰" 도 LLM 이 `stop` task 로 만든다 (`stop` 은 모든 자원을 쥔다).
- **job 은 동시에 여럿 돈다** (최대 4). 새 문장이 와도 하던 job 은 계속하고, LLM 계획이 나온 뒤 쓸 자원이 하던 job 과 안 겹치면
  같이 한다. 겹치면 그 job 을 취소하고(선점) 새것을 한다. 그러므로 계획이 나오기 전에는 로봇이 서지 않는다 — 즉시 정지는
  화면의 "비상 정지" 버튼(prompt/stop)이다. 자원(바퀴·팔·부저·지도)은 `ai/vocabulary.cpp resources()` 표 하나가 정한다.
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
| stop | — 바퀴·팔·VLA·Nav 정지 | direct |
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

## 4-1. 동적 제어 — 재시도 · 대체 · 중단 · 재계획 (coordinator)

| 상황 | 처리 | job.events |
|---|---|---|
| llm/plan · vlm/step 응답 없음·오류 | 0.5 s·1 s 쉬고 다시 (최대 3번) | retry |
| LLM 답이 어휘 밖·필수 인자 빠짐·모르는 장소 | 이유를 붙여 다시 묻기 (1번) | retry |
| VLM 모델 답이 어휘 밖 | vlm 노드가 규칙 정책으로 대신 (source=rule_fallback) | fallback |
| step 실패 (이동·집기·넣기) | 이력에 넣고 새 영상으로 vlm/step 다시 → VLM(규칙)이 다시 고른다 | retry |
| 같은 step 3번 연달아 실패 | VLM 이 또 골라도 그 task 중단 | guard |
| task 실패 (취소 아님) | **재계획**: 끝낸 task · 실패 이유·시도한 step · 남은 task 를 붙여 llm/plan 에 다시 → 남은 계획을 바꾼다 (max_replans=2). 재계획에서는 스케줄·지도·장소 기억·탐사·춤 금지 (스키마에서 빼고 coordinator 도 거부) | replan |
| 재계획이 말로만 답 (reply) | job 은 실패, 답은 사람에게 보인다 | |
| 재계획한 task 가 다 됨 | job 성공 (recovered=true), 실패한 task 는 failed, 밀려난 task 는 replaced 로 남는다 | |

실모델(gemma3:4b) 재계획: 실패 이유별 안내문(bin_full → 먼저 비우기 버튼)이 있어야 `[press empty, sort can]` 을 낸다.
안내문 없이는 `schedule_remove` 같은 엉뚱한 답이 나왔다 → 재계획 스키마 제한 + 안내문.

## 4-2. 화면에 보이는 것

| 어디 | 무엇 |
|---|---|
| prompt_input → `prompt/jobs` (래치 토픽) | 작업 요약 목록 30개 (새 것부터): 대기·계획 중·실행 중·완료·실패·취소, 문장, 출처(prompt/스케줄), task 요약(n/m), 재계획 수, 답·오류, 시각 |
| coordinator → `coordinator/job` (래치) | **[job, …]** (실행 중 + 최근 끝난 것). job 마다: task(출처 plan/replan#n, 상태, 시각, 오류, 결과) → step(실행 노드 nav2·vla·base·moveit·…, 상태, n번째 시도, 출처 model/rule/rule_fallback, 시각, 노드의 마지막 진행, 결과) · 지금 일하는 노드(active) · events |
| viz AI 패널 | 작업 목록 · 지금 작업 상태/진행/일하는 노드 · task·step 트리 · 재시도·대체·재계획·오류 기록 |

## 4-3. 실행 기록 — Work 사슬 (coordinator/job 의 각 job.work)

실행 기록은 **Work** 하나가 자기 타입을 가진 재귀 구조다. 순차는 `work` 안에 다음 Work 가 이어지는 계층이고, `work` 가 **배열**이면 병렬이다 (병렬은 아직 만들지 않는다).

```ts
type Work = {
  id: string, type: 'job' | 'plan' | 'task' | 'step', name: string, state: string,
  input?: any,                         // job=사람 문장 · task/step=그 JSON
  node?: string, source?: string,      // step: 실행 노드 · model|rule|rule_fallback
  attempt?: number,                    // step: 같은 step 을 연달아 몇 번째 하는가 (시도마다 step 하나)
  started?: number, finished?: number, progress?: any, detail?: any,
  events: { t: number, kind: string, message: string }[],   // 일어난 Work 의 기록 (retry · guard · error …)
  work?: Work | Work[],                // 순차: 다음 Work · 배열: 병렬(아직 없음)
}
```

```
job "캔 분리수거해"
 └ work: plan  계획 (LLM gemma3:4b)
    └ work: task  sort target=can
       └ work: step  navigate work_mat_approach   ✓
          └ work: step  pick category=can         ✗  (attempt 1)
             └ work: step  pick category=can      ✓  (attempt 2)
                └ work: plan  재계획 1 (이유: bin_full) …
```

viz AI 패널은 이 사슬을 타입 깊이(job > plan > task > step)로 묶어 그린다 — step 이 수십 개여도 계단처럼 들여쓰지 않는다 (`ai.js workTree`).
이전 평평한 `tasks`·`events` 도 그대로 있다 (prompt_input 목록·시험이 쓴다).

**지난 job 의 기록 — `prompt/history` 서비스**: 요청한 순서(오래된 것 → 최신)의 **Work 배열** `[Work, Work, …]` 을 돌려준다 (최근 30개, 진행 중인 것·대기 중인 것 포함).
각 원소는 job 하나의 Work 사슬 전체다 (`id` = goal_id). 이 배열은 "요청 목록"이지 병렬이 아니다 — 병렬은 `work` 가 배열일 때만.
Work 사슬은 크기 때문에 `prompt/jobs` 토픽에는 싣지 않고 이 호출로만 가져간다. 진행 중인 job 은 `coordinator/job` 토픽으로 실시간을 따로 볼 수 있다.

## 4-4. 위치 찾기 · 접근 · 이동 복구 (2026-12-01 실제 시뮬레이터 시험으로 고친 것)

- **물체 3D = 깊이 덩어리** (`vlm.cpp find_object`): VLM bbox 는 중심 오차가 중앙값 ~12 % 라 믿지 못한다 (한 번 16 cm 빗나가 집기가 헛손질).
  bbox 는 "어느 덩어리인지" 고르는 데만 쓰고, 바닥 위 1.5~25 cm 로 솟은 깊이 덩어리의 중심을 쓴다 (bbox 와 안 겹치면 가장 가까운 큰 덩어리).
  못 찾으면 예전 방식(bbox 안 깊이). 한계: 덩어리가 VLM 이 말한 물체와 다른 물체일 수 있다 (카테고리 불일치).
- **접근은 충돌 감시를 끈다**: VLA 의 마지막 접근(집기·놓기·버튼)은 일부러 목표 가까이 간다 (≤0.06 m/s). 충돌 감시(라이다 앞 폴리곤)가 목표 자체를 장애물로 보고
  세웠다 → `CollisionMonitor ignore_topics=[cmd_vel_vla]` (srf 에 추가한 옵션). 대신 vla 노드가 앞 라이다 0.10 m 안이면 전진을 멈춘다.
  Nav2 costmap 은 Nav2 가 경로를 만들 때만 쓰므로 cmd_vel_vla 에는 원래 영향이 없다 — 바구니 앞 접근 지점이 바구니에서 ~0.43 m 인 것은 costmap 부풀림 때문이고,
  팔 닿는 거리(~0.36 m)보다 멀어서 VLA 가 마지막 ~0.1 m 를 다가가야 한다 (standoff: pick 0.24 · place 0.30 · press 0.24).
- **이동이 막히면** (`coordinator_steps.cpp navigate`): 25 s 동안 남은 거리가 0.15 m 도 안 줄면 정체 → 취소 → 뒤로 0.35 m → ±70° 돌아 경로를 다시 찾는다 (최대 3번, 이벤트로 남는다).
- **들고 갈 때 팔은 위로** (`vla.cpp`): pick 끝에 팔을 위로(0,-1,0.3,0.7, 손끝 z≈0.34 m) 올린다. 뻗은 채·접은 채는 물체가 라이다 높이에 걸리거나 몸통에 닿는다.
- 규칙: 도착은 "마커 0.35 m 안 **또는** 방금 그리로 이동 성공" (Nav2 허용 오차가 더 커서 계속 다시 이동하던 문제), 매트 앞에서 안 보이면 접근 자세로 한 번 다시 간다.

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

같은 규칙이 **학습 라벨**이 된다: 시뮬레이터 데이터 공장이 (영상, step_prompt, rule_steps 답) 을 만든다 (§8-1). v6 의 첫 step 일치율은 88.9 % 이고, 이것은 규칙을 흉내 낸 정도이지 일을 해내는 비율이 아니다.

## 7. 안전

- 비상 정지는 화면의 버튼(`prompt/stop` → coordinator/stop)이다. 말로 하는 "멈춰" 는 단어 매칭 없이 LLM 이 `stop` task 로 만들고, 새 문장이 오면 하던 job 을 먼저 취소해 로봇은 바로 선다 (§1).
- 모든 하위 action 에 시간 제한 → 응답 없으면 goal 취소 → 실패.
- vision task 하나의 step 상한(60), 같은 step 연속 실패 상한(규칙: pick·place·press 3, navigate 2).
- 주행·회전은 odom 으로 재고 2 s 정체 = 막힘, 배터리·팔 온도·앞 장애물 안전 정지. VLA 출력은 언제나 한계로 잘린다.

## 8. 시험

- `tests/test_ai.cpp` — 어휘 검사, VLA 지시문, step 답 읽기, step 프롬프트 글자 고정, 규칙 정책 (분리수거 순환·없음·꽉 참·재시도·버튼)
- `tests/test_coordinator.cpp` — vlm 대역이 진짜 규칙 정책으로 작은 세계를 흉내: 분리수거 순환, task 순서, 꽉 차면 비우기,
  실패 알람·뒤 task 건너뜀, pick 재시도, 어휘 밖 step 거부, LLM 재질문, 지난 job 전달·reply, 미리 보기, 탐사, 장소, 선점, 취소, 정지, 숨기, 스케줄
- `tests/test_llm.cpp` — 스키마·프롬프트, 그리고 `SRF_RECYCLING_WS_LLM_LIVE=<게이트웨이>` 면 실제 모델로 8 문장

## 8-1. 학습

- **VLM**: 데이터 공장(`simulator/tools/dataset.cpp`)이 이미지마다 step 샘플을 `labels.jsonl` 의 `steps` 에 넣는다 —
  엔진 vlm 노드와 같은 관측 규칙(0.35 m 안 마커 = near, 보이는 물품, 바구니 채움, 쥔 것) + `ai::step_prompt` / `ai::rule_steps`.
  로봇 자세의 30 % 는 매트 접근 자세, 10 % 는 바구니 접근 자세 (Nav 가 데려다 놓은 자리 ± 오차). 이력은 처음·집기 실패·다시 보기·
  한 개 넣고 돌아옴 등. `vqa.py` 는 맥락 한 줄만 붙이고, select 과제는 없어졌다 (step · detect · where).
  `evaluate.py` 는 첫 step 이 맞았나(이름 + 대상)와 pick bbox IoU, `train.py` 검증도 step.
- **VLA**: 모방학습(행동 복제) 그대로. 조교(`vla_demos.cpp`) pick = 팔 앞으로 뻗기 → 다가가기 → 집기 → 들기 → **흔들기** →
  뻗은 자세로 끝, place 는 MoveIt 으로 접은 자세에서 시작 ([ml/vla/teacher.md](../ml/vla/teacher.md)). 엔진 vla 노드도 pick 끝에
  흔든 뒤 held 확인 (시뮬레이터 진실값 / 실기 그리퍼 열림) → 놓쳤으면 실패 → VLM 이 다시 고른다.

## 8-2. 물체 마커 — ObjectMarkers (`engine/nodes/object_marker`)

탐사(SLAM)든 지도 위 위치 추정이든 항상 돈다. vlm 노드가 5 초마다(`observe_period`) `vlm/detect` 를 스스로 불러 래치 토픽 `vlm/objects` 를 내고 (탐사는 3 초), ObjectMarkers 가 받는다.

- 마커 `seen_<종류>_<번호>`: `kind=dynamic`, `owner=object_marker`, `persistent=true`. 자기 owner 의 dynamic 마커만 검증하고 지도를 불러오면 이어받는다.
- 같은 자리(0.15 m, 종류 무관)는 한 마커: 위치 이동 평균, 종류는 득표.
- 깊이 검증(2 Hz): 마커가 화면 안(0.3~1.6 m)이면 그 자리 깊이를 본다 → 솟은 덩어리가 12 cm 안에 있으면 위치를 덩어리 쪽으로 옮기고, 4번 연속 없으면 `map_marker/remove`. 깊이가 절반 이상 비면 보류. 깊이가 안 들어오면 VLM 이 3번 못 잡을 때 지운다.
- `markers.yaml` 을 쓰는 것은 `map_marker` 노드 하나 (`.tmp` 에 쓰고 rename, 저장 직렬화). 다른 노드는 `map_marker/upsert`·`remove` 서비스만 부른다.
- 한계: 종류·label 은 검증하지 않는다 (있나 없나만 본다). 시뮬레이터 시험에서 마커 위치가 `recycling/truth` 와 크게 달랐던 것은 원인을 아직 모른다.

## 9. 남은 것

1. `step_policy=model` 과 `rule` 을 같은 장면·여러 시드로 돌려 비교하기 (VLM v6 은 학습·ONNX·시험을 마쳤다).
2. 실기 "쥐었나" 판정은 그리퍼 위치 문턱 하나 (shortcut) — 실기 시험에서 전류도 같이 보게.
3. VLA 조교 place 의 약 절반이 `over_bin` 에서 막힌다 (전부터 있던 문제).
3. LLM 회귀 문장을 예시 밖 말투로 늘리기 (ml/llm/README.md).
4. `documents/software-architecture/` 를 이 구조로 다시 쓰기.


## 4-5. 병렬 처리

| 층 | 무엇이 동시에 도나 | 어떻게 정하나 |
|---|---|---|
| **job 끼리** (항상) | 서로 무관한 사람 요청 (`[work, work]`) | 계획이 나온 뒤 쓸 자원이 안 겹치면 같이, 겹치면 하던 것을 취소하고 새것 |
| **job 안** (기본 꺼짐) | 한 문장 안의 자원이 안 겹치는 마지막 task 들 (`work: Work[]`) | 파라미터 `parallel_tasks=true`. 자원이 안 겹쳐도 "하고 나서" 같은 순차를 뜻할 수 있어 켜지 않았다 |

- 폐루프(LLM → VLM → step → 결과 → 다시 VLM)는 그대로 순차다. 병렬은 서로 무관한 일만.
- 자원: `base`(바퀴) · `arm`(팔) · `speaker`(부저) · `map`(지도 파일). 이동·VLA 는 팔 자세도 쥔다 (이동 중 팔을 움직이면 라이다를 가린다). `reply`·`schedule_*` 는 자원이 없다. `stop`·모르는 이름은 전부.
- 병렬인 것들은 각자 따로 끝나고 실패한다. 하나가 실패해도 다른 것은 계속한다 (취소·정지만 해당 job/전부에게).
- 취소: `prompt/cancel_goal`(goal_id 하나) · `prompt/cancel`(하던 것 전부) · `prompt/stop`(비상 정지).
- Work 스키마의 한계: `work` 한 칸이 "다음" 과 "병렬 가지" 를 같이 못 담아서, 병렬 묶음 뒤에 이어지는 일(실패해서 다시 계획한 것)은 실패한 가지의 끝에 붙인다.
