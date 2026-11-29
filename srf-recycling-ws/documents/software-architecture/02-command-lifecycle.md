# 02. 명령 한 건의 생애주기

[아키텍처 목차](README.md)

예시 명령: **“캔 분리수거해”**. 여기서는 짧은 요청을 Service로 접수하고, 시간이 걸리는 임무를 Action으로 실행합니다.

## 시퀀스

```mermaid
sequenceDiagram
  actor U as 사용자
  participant UI as 웹 UI/CLI
  participant P as prompt_input
  participant C as coordinator
  participant L as llm
  participant V as vlm
  participant A as vla
  participant N as Nav2

  U->>UI: "캔 분리수거해"
  UI->>P: prompt/submit (Service)
  P->>C: coordinator/task goal (Action)
  C->>C: rule_plan 확인
  alt 규칙에 맞는 문장
    C->>C: 규칙 plan 생성
  else 규칙에서 처리하지 못함
    C->>L: llm/parse goal
    L-->>C: intent + arguments JSON
  end
  C->>C: checked(plan), 단계 생성
  C-->>P: thinking / plan feedback
  C->>V: vlm/select(target=can)
  V-->>C: 선택 결과 + bbox + target_xyz
  C->>A: vla/execute(kind=pick)
  A-->>C: 행동 feedback / result
  C->>V: vlm/query (집기 검증)
  V-->>C: yes/no 답
  C->>N: NavigateToPose goal (바구니 접근점)
  N-->>C: navigation feedback / result
  C->>A: vla/execute(kind=place)
  A-->>C: 행동 feedback / result
  C->>V: vlm/query (배치 검증)
  V-->>C: yes/no 답
  C-->>P: 단계/최종 feedback
  P-->>UI: prompt/status topic
```

## 단계별 의미

1. **접수** — `prompt/submit`은 trim 후 빈 명령을 거부합니다. stop 단어는 일반 계획보다 우선해 바로 정지 service로 보냅니다.
2. **goal 생성** — 일반 문장은 `coordinator/task` action goal입니다. `goal_id`로 작업을 추적·취소할 수 있습니다.
3. **해석** — Coordinator의 `rule_plan()`이 처리하면 규칙 plan을 사용하고, 아니면 `llm/parse`를 호출합니다.
4. **검증** — `checked()`가 sequence, 필수 인자, 장소 마커, 스케줄 형식 등을 확인합니다.
5. **표시** — `steps_for()`로 실행 전 단계 목록을 만들고 `coordinator/plan`에 게시합니다.
6. **실행** — `run()`에서 intent에 맞게 직접 움직이거나 Nav2, VLM, VLA, MoveIt, scheduler 등을 호출합니다.
7. **종료** — `report()`로 최종 상태를 feedback과 `coordinator/status`로 내보냅니다. prompt_input은 goal ID와 원문을 붙여 `prompt/status`로 전달합니다.

## 미리 보기

`prompt/preview` → `coordinator/preview`는 해석과 검증, 단계 계산을 하되 임무 실행은 하지 않습니다. UI에서 계획을 보여주는 용도입니다.

## 관련 코드

- [PromptInput submit/status](../../engine/nodes/prompt_input/prompt_input.cpp)
- [Coordinator execute/report](../../engine/nodes/coordinator/coordinator.cpp)
- [Coordinator 인터페이스와 통신 이름](../../engine/nodes/coordinator/coordinator.hpp)

[이전: 시스템 구성](01-system-overview.md) · [다음: AI 역할](03-ai-responsibilities.md)
