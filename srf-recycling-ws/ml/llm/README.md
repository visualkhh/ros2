# ml/llm — 지시 해석 (말 → 스킬 하나 + 인자)

> 상태: **동작**. 규칙 없이 LLM 만 (Ollama `gemma3:4b`). 로봇(Pi)은 모델을 돌리지 않고 PC 의 `tools/llm_server.py` 에 HTTP 로 붙는다.

## 흐름

```
사람 (viz AI 패널 · srf service call prompt/submit)
  → prompt_input   prompt/submit|preview|cancel|stop        진행은 prompt/status 로 다시 화면에
  → coordinator    coordinator/task (action: feedback = 진행, result = 끝)
       1) llm/parse 로 해석            ← engine/nodes/llm (해석만)
       2) checked: 필수 인자가 빠졌거나 없는 장소(go_to)면 실행하지 않음 (기본값·지어낸 값으로 움직이지 않게)
       3) 계획 단계 → coordinator/plan (래치)  →  스킬 실행 (Nav·VLM·VLA·탐사 …) 단계마다 상태 갱신
       새 명령이 오면 하던 작업을 취소(선점)하고 새로 계획. 취소로 끝난 건 error 가 아니라 cancelled.
```

"멈춰/정지" 만 prompt_input 이 LLM 을 거치지 않고 바로 `coordinator/stop` 을 부른다 (안전: LLM 이 느리거나 죽어도 멈춘다).
그 밖의 해석은 전부 LLM — 문장 규칙(command_rules)은 없다.

## 시스템 프롬프트 (`Llm::system_prompt`, 요청마다 새로 만든다)

| 부분 | 어디서 |
|---|---|
| 역할·규칙 (스킬 하나만, 없으면 unsupported, 장소 이름 규칙) | `llm.cpp` kRole |
| 스킬 목록 + 인자 + **예시 (사람 말 → 출력 JSON)** | `coordinator/skills` (래치) — coordinator 의 `skills()` 표 하나가 원본 |
| 로봇이 지금 아는 것 — 치수·자세, 지도(이름·크기·SLAM), 아는 장소(지도 마커 전부+속성), 구역, **카메라로 본 물체**(VLM: 종류·bbox·base/map 좌표·몇 초 전), **지금 작업**(계획 단계), TF, 센서·팔·바퀴·배터리, AI 서버 | `robot_context` (ai_context 노드가 모음) → `context_prompt()` (ai_context/ai_prompt.cpp, VLM·VLA 와 공통) |
| 지금 쓸 수 있는 노드·액션·서비스·토픽 | srf 그래프 |

## 출력 스키마 (Ollama `format`, 문법으로 강제)

스킬마다 객체 하나를 `anyOf` 로: `{"intent": "<스킬>", <그 스킬 인자>}`. 고른 스킬의 인자만 쓸 수 있다.

- **키 순서 = 생성 순서.** Ollama 문법은 required 키를 properties 순서대로 먼저 쓰게 한다 → `intent` 를 첫 키로 두어
  무엇을 할지 먼저 고르고, 그다음 그 스킬의 필수 인자(예: drive 의 `direction`).
  (srf::Json 이 키를 정렬하던 때는 drive 의 `direction` 이 `intent` 앞에 와서, 모델이 `"intent"` 부터 쓰는 순간 drive 를
  고를 수 없었다 → "앞으로 50센티" 가 go_to 로 바뀌었다. 지금 srf::Json 은 넣은 순서를 지킨다.)
- 필수 인자 = 안전한 기본값이 없는 것만 (`direction`, `preset`, `target`, go_to 의 `name` …). role 처럼 기본값이 있으면 선택.
- 온도 0.

## 스킬

| 스킬 | 인자 | 예 |
|---|---|---|
| drive | direction(필수) meters degrees | "앞으로 50센티 가", "오른쪽으로 45도 돌아" |
| stop · arm_preset · buzzer · dance | | "멈춰", "팔 접어", "노래 불러줘", "춤춰" |
| vlm_query | question | "앞에 뭐가 보여?" |
| sort | target | "캔 치워", "전부 분리수거해" |
| explore | | "주변을 둘러보며 환경을 조사해" — SLAM 지도 + 프론티어 주행 + VLM 관찰 마커, 닫힌 공간이면 자동 저장 + 알림 |
| save_map | name | "지금까지 한 거 저장해" (탐사 중이면 선점해서 멈추고 저장) |
| remember_place | name role(place\|start) | "여기를 충전소로 기억해", "지금 위치를 초기 위치로 기억해" |
| go_to | name(필수) | "충전소로 이동해", "처음 위치로 돌아가" (role=start 마커) |
| hide · approach | | "숨어", "앞에 붙어" |
| unsupported | reason | "날씨 어때" |

## 측정 (2026-11-29, 시뮬레이터 + 실제 gemma3:4b, 미리 보기로)

18문장 중 17개 정확. 틀린 것: "지금 위치를 휴게실**이라고** 기억해" → 이름이 빠져 자동 이름(`place_N`)으로 저장.
실행까지 확인: 50센티 → 0.51 m, 뒤로 20센티 → 0.21 m, 왼쪽 → 89°, 장소 기억 → 이동 0.12 m 안, 탐사 → 저장 선점, 작업 취소, 비상 정지.
한 번 해석에 3~4 초 (M 시리즈 CPU/GPU, Ollama).

## 다음

1. 평가 세트 파일로 (문장 → 기대 계획) + 자동 채점 — 지금은 손으로 돌린 18문장
2. 여러 단계 지시 ("캔 다 넣고 충전소로 가") — 지금은 스킬 하나만
3. 다른 모델 비교 (정확도·지연)
