# ml/llm — 사람 말 → task 목록

> 상태: **동작**. 학습 없이 Ollama 모델(기본 `gemma3:4b`) + few-shot 예시 + JSON 스키마 강제.
> 로봇(Pi)은 모델을 돌리지 않고 PC 의 `tools/llm_server.py` 게이트웨이에 HTTP 로 붙는다. 전체 구조는 [documents/ai-redesign.md](../../documents/ai-redesign.md).

## 입력 · 출력 (action `llm/plan`, `engine/nodes/llm`)

| 입력 | 어디서 |
|---|---|
| 사람 문장 | goal.text |
| 할 수 있는 task (이름·종류·설명·인자·예시) | `engine/nodes/ai/vocabulary.cpp` 표 하나 (프롬프트·스키마·검사가 모두 이 표에서) |
| 카메라 영상 | 노드가 최신 프레임을 붙인다 (gemma3 는 영상을 본다) |
| 로봇이 아는 것 — 장소(지도 마커), VLM 이 본 물체, 지금 job, 스케줄, 센서 | `robot_context` → `context_prompt()` |
| 지난 job 5개 (문장 · task · 결과) | goal.history (coordinator 가 들고 있다) |
| 지난번 답이 거부된 이유 | goal.rejected (coordinator 가 검사에서 떨어뜨리면 한 번 다시 묻는다) |

출력: `{"tasks":[{"task": 이름, ...인자}]}` — Ollama `format` 스키마로 강제 (task 마다 객체 하나, 이름이 첫 키).
질문·인사·할 수 없는 일은 `reply` task 로 말로만 답한다.

## 모델 바꾸기

- 게이트웨이 페이지: http://PC:8767/ (Ollama 에 받아 둔 모델 목록에서 고른다)
- 엔진 서비스 `llm/models` · `llm/model {"name"}` — viz AI 패널의 "LLM model" 이 이것을 쓴다
- 시작 때: `tools/llm_server.py --model qwen2.5:7b`

## 회귀 시험 (실제 모델)

```bash
python3 tools/llm_server.py --port 8767 &
SRF_RECYCLING_WS_LLM_LIVE=http://127.0.0.1:8767 ./build/srf_recycling_ws_tests
```

2026-12-01, gemma3:4b: 8 문장 모두 맞음 (캔 분리수거 · 분리수거 후 리필 = task 2개 · 통이 차면 비우기 요청 · 비우기 요청 ·
50센티 전진 · 날씨 = reply · 매일 9시 = schedule_add · 춤). 문장 대부분이 어휘 예시와 같거나 가까워서 외운 몫이 크다 —
예시에 없는 말투로 시험을 늘려야 한다.
