> **주의 (2026-12-01)**: AI 부분(llm/parse · vlm/select · coordinator/plan · skills)은 이전 구조다. 지금 구조는 [../ai-redesign.md](../ai-redesign.md).

# 재활용 워크스페이스 소프트웨어 아키텍처

> 범위: `srf-recycling-ws` 프로젝트의 실행 구조와 노드 간 협력. SRF 프레임워크 자체를 설명하기보다, 이 프로젝트에서 입력이 어떻게 계획·실행되고 결과가 사용자에게 돌아오는지 설명합니다.

## 먼저 보는 그림

```mermaid
flowchart LR
  User[사용자 / 웹 AI 패널 / CLI] -->|prompt/submit service| PI[prompt_input]
  PI -->|coordinator/task action goal| C[coordinator]
  C -->|규칙 매칭 또는 parse 요청| LLM[llm]
  C -->|현재 상태·마커 조회| State[robot_context / odom / map_markers]
  C -->|장소 이동| Nav[Nav2]
  C -->|물체 선택·관측·검증| VLM[vlm]
  C -->|집기·놓기·버튼| VLA[vla]
  C -->|팔 프리셋| MoveIt[MoveIt]
  C -->|feedback + result| PI
  PI -->|prompt/status topic| UI[웹 UI]
  C -->|coordinator/plan, coordinator/status topics| UI
```

### 한 문장 예시: “앞에 있는 캔을 주워 분리수거해”

1. `prompt_input`이 문장을 받아 공백과 긴급 정지 여부만 확인합니다.
2. 문장을 `coordinator/task` action goal로 전달합니다.
3. `coordinator`가 규칙으로 `sort(target=can, where=here)` 계획을 만들거나 필요하면 `llm/parse`를 요청합니다.
4. 계획의 인자와 장소 등을 검사하고, 실행 단계 목록을 `coordinator/plan`으로 알립니다.
5. VLM이 카메라에서 캔을 선택하고 깊이·TF를 이용해 위치를 계산합니다.
6. VLA가 캔을 집고, VLM이 실제로 집혔는지 확인합니다.
7. Nav2가 해당 캔 바구니의 접근점으로 이동합니다.
8. VLA가 캔을 놓고, VLM이 바구니 안에 놓였는지 확인합니다.
9. 단계별 feedback과 최종 결과가 UI에 전달됩니다. 불확실하거나 실패하면 다음 물체로 무리하게 진행하지 않습니다.

## 문서 목차

- [01. 시스템 구성과 역할](01-system-overview.md) — 노드 지도, 경계, PC·로봇 배치
- [02. 명령 한 건의 생애주기](02-command-lifecycle.md) — submit부터 plan, 실행, result까지
- [03. LLM·VLM·VLA 협력](03-ai-responsibilities.md) — 각 모델이 받는 입력과 내는 출력
- [04. 분리수거 미션 상세](04-sorting-mission.md) — 선택, 집기, 확인, 이동, 배치, 반복과 보류
- [05. Service·Action·Topic과 취소](05-communication-and-cancel.md) — 통신 선택, goal ID, 상태 전달, 정지
- [06. 안전·실패·테스트](06-safety-and-testing.md) — 검증 경계, 취소·시간 초과, 시뮬레이터 테스트

## 설계 원칙

- `prompt_input`은 입구와 UI 중계기이며, 임무 계획은 `coordinator`가 소유합니다.
- LLM은 계획 후보를 생성합니다. 실행할 스킬과 실행 순서는 Coordinator가 결정합니다.
- VLM의 물체 선택 결과만으로 성공을 선언하지 않습니다. 집기와 배치 후 다시 확인합니다.
- 오래 걸리는 작업은 Action, 짧은 요청/응답은 Service, 관찰 가능한 상태는 Topic으로 공유합니다.
- 모델은 안전 제어기가 아닙니다. 취소, 제한값, 하위 노드 정지 처리는 엔진 코드가 담당합니다.

## 코드에서 따라가기

- [Coordinator 인터페이스](../../engine/nodes/coordinator/coordinator.hpp)
- [Coordinator 실행·미션 로직](../../engine/nodes/coordinator/coordinator.cpp)
- [PromptInput](../../engine/nodes/prompt_input/prompt_input.cpp)
- [LLM 노드](../../engine/nodes/llm/llm.cpp)
- [VLM 인터페이스](../../engine/nodes/vlm/vlm.hpp)
- [VLA 인터페이스](../../engine/nodes/vla/vla.hpp)
- [Coordinator 통합 테스트](../../tests/test_coordinator.cpp)

[워크스페이스 README로 돌아가기](../../README.md)
