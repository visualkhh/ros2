# 개념 정리 — LLM · VLM · VLA · 조교 · ObjectMarkers

## 0. 한눈에

| | 입력 | 출력 | 단위 | 언제 |
|---|---|---|---|---|
| LLM | 사람 문장 + 영상 + 상황 + 지난 job | task 목록 `{"task":…}` | 큰 일 | 사람이 말할 때, 실패해서 재계획할 때 |
| VLM | task + 영상 + 로봇 상태 요약 + 이력 | step 목록 `{"step":…}` (첫 것만 실행) | 짧은 동작 | step 이 끝날 때마다 |
| VLA | step 의 지시문 + 영상 + 깊이 + 관절·바퀴 상태 | 행동 8 스텝 (v, w, j1-4, gripper, buzzer, arm_speed) | 0.25 s | 4 Hz (pick·place·press 동안) |

```
사람 말 ─ prompt_input ─ coordinator ┬─ llm/plan ──▶ [sort can]
                                     │   vision task 마다 반복 (최대 60 step)
                                     ├─ vlm/step ──▶ [navigate work_mat_approach, pick can bbox, …]  → 첫 step 만
                                     │   step 마다 실행
                                     ├─ Nav2 (navigate) · vla/execute (pick·place·press) · base (turn) · MoveIt (팔 접기)
                                     └─ 끝나면 새 영상 + 결과 이력으로 vlm/step 을 다시 → done / fail 이 나오면 task 끝
```

- **coordinator 는 모델이 아니다.** 검증·이력·층 사이 전달·재시도 상한·취소·정지·재계획만 한다. "분리수거는 이 순서" 같은 순서는 코드에 없다 — LLM 이 task 를, VLM 이 step 을 정한다.
- **단어 매칭 지름길이 없다.** "멈춰" 도 LLM 이 `stop` task 로 만든다 (`stop` 은 모든 자원을 쥐므로 하던 job 이 전부 취소된다).
- **job 은 동시에 여럿 돈다.** 새 문장이 와도 하던 job 은 계속한다. LLM 계획이 나온 뒤 쓸 자원(바퀴·팔·부저·지도)이 하던 job 과 안 겹치면 같이 하고(분리수거 중에 "비프음으로 노래해"), 겹치면 하던 job 을 취소하고 새것을 한다. 그래서 **계획이 나오기 전(LLM 이 생각하는 동안)에는 로봇이 서지 않는다** — 즉시 정지는 화면의 비상 정지 버튼(`prompt/stop`). 자원 표는 `ai/vocabulary.cpp resources()`. 하나만 취소는 `prompt/cancel_goal`(goal_id), 전부는 `prompt/cancel`.
- **어휘 하나**: `engine/nodes/ai/vocabulary.cpp` 표 하나에서 LLM 프롬프트·스키마, coordinator 검사, VLA 지시문이 나온다. 학습 데이터도 같은 C++ 함수로 만들어서 학습과 실행의 글이 어긋나지 않는다.
- **실패하면 다시**: 응답 없음 → 재시도 3번 · 어휘 밖 → 이유를 붙여 다시 묻기 · VLM 이 어휘 밖 → 규칙으로 대신 · 같은 step 3번 실패 → task 중단 · task 실패 → LLM 에 재계획(최대 2번). 모두 job 에 기록되고 viz 의 실행 트리에 보인다.

## 1. 용어

| 말 | 뜻 |
|---|---|
| job | 사람 문장 한 건 = `coordinator/task` goal 하나 |
| task | LLM 이 만든 큰 일. **vision**(sort, press — VLM 이 step 을 만든다) · **direct**(go_to, stop, explore … — coordinator 가 바로 실행) |
| step | VLM 이 만든 짧은 동작: navigate · pick · place · press · turn · wait · done · fail |
| action | VLA 의 행동 벡터 (4 Hz) |
| history | 지금 task 에서 끝난 step 과 결과 / 지난 job 5개 |
| 조교(teacher) | VLA 정답 행동을 만드는 시뮬레이터 안의 스크립트 |
| 데이터 공장 | VLM 학습 데이터를 만드는 시뮬레이터 도구 (`dataset.cpp`) |

## 1-1. 어떻게 학습하나 (라이브러리와 방식)

| | 방식 | 라이브러리 | 학습하는 것 |
|---|---|---|---|
| LLM | 학습 안 함 (어휘 + 예시 + JSON 스키마 강제) | Ollama | — |
| VLM | 사전학습된 SmolVLM2-500M 을 **LoRA 미세조정** | Hugging Face `transformers` + `peft` + `torch` (`ml/vlm/train.py`) | 전체 2.6억 중 약 490만(1.9 %) — 언어 모델 attention(q/k/v/o)의 LoRA 어댑터. 비전 인코더는 얼림. 손실은 답 글자(토큰)에만 |
| VLA | **모방학습** — VLM 은 얼리고 그 위의 작은 헤드만 새로 학습 | 순수 `torch` (`ml/vla/train.py`), 강화학습 라이브러리 없음 | 헤드 (입력: VLM 벡터 576 + 깊이 격자 + 상태 29 → 행동 8×9) |

**Isaac Sim 을 쓰나 안 쓰나 학습 방법은 같다.** 시뮬레이터는 학습 방법이 아니라 **데이터 공장**(이미지 + 정답을 만든다)이고, 학습 코드는 데이터가 어디서 왔든 같다. 우리는 자체 시뮬레이터(`dataset.cpp`, `vla_demos.cpp`)로 만든다.
성능을 좌우하는 것은 ① 영상이 실제 카메라와 닮은 정도 ② 정답 라벨의 품질 ③ 물리(집기·충돌)가 현실과 맞는 정도다. Isaac 은 렌더링·물리가 더 사실적이라 실물 전이(sim2real)에 유리할 수 있고, 우리 것은 가볍고 빨라 데이터를 많이 만들기 좋다.
어느 쪽이든 시뮬 데이터만으로 학습하면 실물에서 떨어진다 — 도메인 무작위화 + **실물 사진 소량**을 섞고, 평가는 실물 데이터로 따로 해야 한다 (아직 없다).

## 2. VLA 는 RL 이 아니다

학습은 **모방학습(행동 복제)** 이다. 보상·환경 루프가 없고, 조교가 낸 (관측, 행동) 쌍을 그대로 회귀한다 (연속값 smooth L1, 부저 BCE).
RL 로 바꾸려면 시뮬레이터에서 정책을 닫힌 루프로 돌려 보상(집기 성공·바구니 안)을 주는 학습 환경이 따로 필요하다. 지금은 그것이 없다.
대신 DART(실행 행동에 잡음, 라벨은 깨끗한 행동)로 "틀어졌을 때 돌아오는 법"을 데이터에 넣는다.

## 3. 조교는 무엇을 아는가

`simulator/tools/vla_demos.cpp` 의 조교는 **특권 정보**를 쓴다: 물체·바구니의 진실 위치, 관절 상태, 충돌.
단계 상태 머신 + IK + 바퀴 비례제어로 정답 행동을 만든다.

- pick: reach(팔 앞으로) → approach → pregrasp → descend → close → lift → shake(흔들어 확인) → carry
- place: approach → over_bin → open → retreat · press: above_press → press → release → retreat
- 성공 = 시뮬레이터가 알려 준다 (쥐었나 · 바구니 안인가). 실패(`stuck`·`ik`·`lost_on_shake`)한 회차는 학습에서 뺀다.
- 파라미터는 `ml/vla/teacher.json` 으로 밖에 꺼내 두었다 → [vla/teacher.md](vla/teacher.md). `--view` 로 조교의 카메라 화면을 눈으로 볼 수 있다.

**학습된 VLA 는 특권 정보를 못 본다.** 같은 시점의 영상·깊이·관절·바퀴 상태와 (VLM 이 구한) 대상 위치·(지도 마커로 아는) 바구니 위치만 입력으로 받는다.

## 4. VLM 은 무엇을 배우는가

이미지 + 질문 글 → 답 글(JSON). 정답은 데이터 공장이 **그 이미지에서 실제로 보이는 것**과 규칙 정책(`ai::rule_steps`)으로 만든다.
step(다음 동작) · detect(보이는 물체) · where(마커 위치) 세 과제, 손실은 답 토큰 cross-entropy 하나. 자세한 것은 [vlm/VLM.md](vlm/VLM.md).

**긴 자연어는 어디로 가나**: 사람의 한국어는 LLM 이 task 로 바꾼다. VLM 은 영어 고정 템플릿(task · 로봇 상태 · 이력)만 읽고, VLA 는 step 에서 만든 짧은 지시문 하나만 읽는다.
한 모델이 긴 말·계획·동작을 다 하면 작은 모델은 못 배운다 — 층마다 말의 길이와 어휘를 좁혀서 층을 나눴다.

## 5. step 정책: 규칙 vs 모델

`vlm` 노드 `step_policy` (`SRF_RECYCLING_WS_STEP_POLICY`):

| | 누가 step 을 고르나 | 물체 검출 |
|---|---|---|
| `rule` (기본) | `ai::rule_steps` — 학습 라벨을 만든 바로 그 함수 | VLM detect |
| `model` | SmolVLM2 (영상 + `ai::step_prompt`). 어휘 밖이면 규칙으로 대신 | VLM detect |

모델은 규칙을 흉내 내도록 학습했다 (v6 일치율 88.9 %). 그래서 모델이 규칙보다 나을 수는 없고, 장점은 규칙으로 못 쓰는 입력(영상 속 상황)을 볼 수 있다는 가능성뿐이다.
비교 (2026-12-01, 헤드리스 30배속, 장면 normal · 캔 4개 · "캔 분리수거해", 시드 1·2, 전부 VLM v6 + VLA v5-vlm5):

| 정책 | 시드 | 결과 |
|---|---|---|
| rule | 1 | 90 s 만에 job 끝(done absent), 캔 0개 성공 — 집은 것이 종이였고 바구니로 갔다가 떨어짐(dropped 1) |
| rule | 2 | job 끝(done absent), 0개 성공, dropped 1 |
| model | 1 | 300 s 안에 못 끝냄, 0개 성공, step 23개 중 pick 실패 5 · wait 다수 |
| model | 2 | 300 s 안에 못 끝냄, 0개 성공, step 30개 중 pick 실패 5 · wait 다수 |

표본이 4번뿐이라 통계는 아니다. 읽을 수 있는 것: **둘 다 한 개도 못 넣었다** — 병목은 step 정책이 아니라 pick(`vla: 목표에 접근하지 못함`)과 검출·위치(캔을 골랐는데 종이를 집음)다.
모델은 거기에 더해 wait 와 같은 step 반복이 많아 느리다. 지금은 규칙이 더 낫다.

## 6. 위치 찾기와 접근

- VLM bbox 는 부정확하다 (IoU 2~6 %). 물체의 3D 위치는 **깊이 덩어리**(바닥 위 1.5~25 cm 로 솟은 것)의 중심이다. bbox 는 후보 고르기용.
- Nav2 는 대상 근처(5~10 cm)까지만 데려간다. 마지막 접근은 VLA 가 바퀴로 한다 (≤0.06 m/s, 충돌 감시를 끄고 앞 라이다 0.10 m 에서 스스로 멈춘다).
- 이동이 막히면 coordinator 가 25 s 정체를 보고 취소 → 뒤로 0.35 m → ±70° 돌아 다시 간다 (최대 3번).

## 7. ObjectMarkers — 본 것을 지도에 (그리고 틀리면 지운다)

- VLM 이 5 초마다 보이는 물체를 낸다 (`vlm/objects`). `ObjectMarkers` 가 그것을 `kind=dynamic`, `owner=object_marker` 마커로 만들어 `map_marker` 서비스로 넣는다.
- 구분값: **dynamic** 은 움직이거나 치워질 수 있는 것, 그리고 **owner** 가 그 마커를 책임지는 노드다. 노드는 자기 것만 검증하고, 사람이나 다른 노드가 만든 마커는 건드리지 않는다.
- 검증 = 마커 자리를 깊이 카메라로 직접 본다. 솟은 덩어리가 있으면 위치를 갱신하고, 없는 것을 4번 연속 확인하면 지운다. 무엇인지(종류·label)는 속성일 뿐 검증하지 않는다.
- `markers.yaml` 을 쓰는 노드는 `map_marker` 하나다. 다른 노드는 서비스(`map_marker/upsert` · `remove`)만 부른다. 저장은 `.tmp` 에 쓰고 rename 하며, 동시에 저장하지 않게 뮤텍스가 직렬화한다.
- 탐사(SLAM)든 지도 위 위치 추정이든 항상 돈다. 지도를 불러오면 자기 dynamic 마커를 이어받고, 그 자리를 다시 봤을 때 없으면 지운다.

## 8. 기록과 안전

- 모든 모델 호출은 서버 로그에 요청·응답 전부(이미지는 크기만)가 남는다: `artifacts/logs/{llm,vlm,vla}_server.log`. coordinator 는 `coordinator/job` 에 task·step·시도·출처(model/rule/rule_fallback)·재시도·재계획을 래치로 낸다.
- **안전은 모델 밖에서**: 정지·관절 한계·속도·작업 영역·충돌·시간 제한은 엔진 노드가 소유한다. 모델 출력은 언제나 후보다. 모든 하위 action 에 시간 제한이 있고, 응답이 없으면 goal 을 취소한다.
- 비상 정지는 화면의 버튼(`prompt/stop`)이다. 말로 하는 "멈춰" 는 LLM 을 거친다.

## 9. 파일 지도

| 무엇 | 어디 |
|---|---|
| 어휘 · 프롬프트 · 규칙 정책 | `engine/nodes/ai/vocabulary.cpp`, `ai/step_policy.cpp` |
| 지휘 | `engine/nodes/coordinator/` (`coordinator.cpp` job 실행, `coordinator_steps.cpp` step, `coordinator_tasks.cpp` direct task) |
| llm · vlm · vla 노드 | `engine/nodes/{llm,vlm,vla}/` |
| 물체 마커 | `engine/nodes/object_marker/` |
| 모델 서버 | `tools/{llm,vlm,vla}_server.py`, `tools/server_log.py` |
| 데이터 공장 · 조교 | `simulator/tools/dataset.cpp`, `simulator/tools/vla_demos.cpp` |
| 학습 | `ml/vlm/`, `ml/vla/`, `ml/*.sh` |
| 설계 문서 | `documents/ai-redesign.md` |
