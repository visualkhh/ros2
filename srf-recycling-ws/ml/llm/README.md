# ml/llm — 사람 말 → task 목록

학습하지 않는다. Ollama 모델(기본 `gemma3:4b`) + 어휘 설명·예시(few-shot) + **JSON 스키마 강제**.
모델을 돌리는 곳은 PC 의 `tools/llm_server.py`(:8767), 프롬프트 조립·검증·재시도는 엔진 `engine/nodes/llm` 과 coordinator 다. 로봇(Pi)은 모델을 돌리지 않는다.

## 입력 · 출력 (action `llm/plan`)

| 입력 | 어디서 |
|---|---|
| 사람 문장 | goal.text |
| 할 수 있는 task (이름·종류·설명·인자·예시) | `engine/nodes/ai/vocabulary.cpp` 표 하나 — 프롬프트·스키마·검사가 모두 이 표에서 나온다 |
| 카메라 최신 영상 | 노드가 붙인다 (gemma3 는 영상을 본다) |
| 로봇이 아는 것: 장소(지도 마커), VLM 이 본 물체, 지금 job, 스케줄, 센서 요약 | `robot_context` → `context_prompt()` |
| 지난 job 5개 (문장 · task · 결과) | goal.history (coordinator) |
| 지난 답이 거부된 이유 | goal.rejected (검사에서 떨어지면 한 번 다시 묻는다) |
| 재계획이면: 끝낸 task · 실패 이유 · 시도한 step · 남은 task | coordinator |

출력: `{"tasks":[{"task": 이름, ...인자}, ...]}`. 여러 일은 task 목록 순서가 곧 순서다.
질문·인사·할 수 없는 일은 `reply` task 로 말로만 답한다. "멈춰" 도 단어 매칭이 아니라 LLM 이 `stop` task 로 만든다.

## task 어휘

| task | 종류 |
|---|---|
| sort (target: can·pet·paper·all …), press (supply·empty) | **vision** — VLM 이 step 을 만든다 |
| reply · stop · go_to · remember_place · save_map · explore · drive · arm_preset · buzzer · dance · hide · approach · schedule_* | direct — coordinator 가 바로 실행한다 |

인자·예시 전체는 `vocabulary.cpp` 가 정본이고 화면(`coordinator/vocabulary`)에서도 본다. 어휘를 고치면 프롬프트·스키마·검사가 같이 바뀐다.

## 모델 바꾸기

- 게이트웨이 페이지 http://PC:8767/ (Ollama 에 받아 둔 모델 목록)
- 엔진 서비스 `llm/models` · `llm/model {"name"}` — viz AI 패널의 "LLM model"
- 시작 때: `tools/llm_server.py --model qwen2.5:7b`
- 로그: `artifacts/logs/llm_server.log` (요청·응답 전부)

## 회귀 시험 (실제 모델)

```bash
./run-llm-server.sh &&
SRF_RECYCLING_WS_LLM_LIVE=http://127.0.0.1:8767 ./build/srf_recycling_ws_tests
```

gemma3:4b, 8 문장 모두 통과 (캔 분리수거 · 분리수거 후 리필 = task 2개 · 통이 차면 비우기 요청 · 비우기 요청 · 50센티 전진 · 날씨 = reply · 매일 9시 = schedule_add · 춤).
문장 대부분이 어휘 예시와 같거나 가까워서 외운 몫이 크다 — 예시에 없는 말투로 시험을 늘려야 한다. 재계획은 실패 이유별 안내문이 있어야 `[press empty, sort can]` 같은 답이 나온다.
