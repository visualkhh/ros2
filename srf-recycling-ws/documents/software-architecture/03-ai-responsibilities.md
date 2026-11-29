# 03. LLM·VLM·VLA의 역할

[아키텍처 목차](README.md)

세 모델은 같은 일을 중복하는 것이 아니라, 임무의 서로 다른 단계에 사용됩니다.

| 모델 | 이 프로젝트에서 답하는 질문 | 대표 인터페이스 | 전형적인 결과 |
|---|---|---|---|
| LLM | “사용자가 무슨 일을 요청했나?” | `llm/parse`, `llm/ask` | `intent`, 인자, 답변 |
| VLM | “영상에 무엇이 있고 결과가 맞나?” | `vlm/query`, `vlm/select`, `vlm/detect` | 설명, 선택/hold, bbox, 3D 위치, 검증 답 |
| VLA | “목표를 향해 다음에 어떤 물리 행동을 할까?” | `vla/execute` | 바퀴·관절·그리퍼 등의 action chunk |

## LLM: 문장 → 계획 후보

“페트병을 분리수거해” 같은 문장을 받아 Coordinator가 제공하는 스킬 목록과 인자 규약에 맞춘 plan JSON을 돌려줍니다. LLM은 행동 명령을 직접 발행하지 않습니다. Coordinator가 plan을 검증하고 실행합니다.

```json
{"intent":"sort", "target":"pet"}
```

명령이 지원되지 않거나 필수 인자가 부족하면 계획을 거부하는 경로가 있습니다. `coordinator/skills`는 LLM에게 허용된 스킬과 예시를 제공하는 공통 계약입니다.

## VLM: 영상 → 선택·관측

- `vlm/select`: 대상 종류를 요청해 select/hold, 라벨, bbox, 가능한 3D 좌표를 얻습니다.
- `vlm/query`: 장면에 대한 자연어 질문이나 집기·놓기 검증에 씁니다.
- `vlm/detect`: 탐사 중 관찰한 물체를 구조화해 지도 마커 후보로 씁니다.

깊이 영상과 TF가 없으면 신뢰할 수 있는 위치를 만들지 못할 수 있습니다. Coordinator는 물체가 없거나 애매한 결과를 성공으로 바꾸지 않고 종료·보류할 수 있습니다.

## VLA: 목표 + 상태 → 행동 chunk

`vla/execute`에 `kind`(pick/place/press), 자연어 instruction, 필요하면 목표 위치와 바구니/버튼 마커를 전달합니다. VLA 노드는 카메라 RGB/depth, 관절, odom, 전방 scan, map markers 등에서 상태를 구성해 sidecar에 요청합니다. 모델 행동은 실행 가능한 단위로 제한되고 일정 스텝 후 새 관측으로 다시 계획됩니다.

VLA는 한 행동 단위의 수행을 맡습니다. “분리수거를 끝냈다”는 전체 판단은 Coordinator가 VLM 확인 및 단계 결과를 바탕으로 내립니다.

## 다른 경로: 사용자가 카메라 질문을 하는 경우

“앞에 뭐가 보여?”는 LLM이 `vlm_query` 의도로 바꾸고 Coordinator가 `llm/ask`에 질문합니다. 이 자유 질문 경로는 물체를 고르고 좌표를 내는 `vlm/select`와 목적이 다릅니다.

## 통신과 응답 패턴

LLM/VLM 서버 호출은 노드 사이 Action 또는 Service로 이뤄집니다. 모델 서버(sidecar)와 엔진 노드 사이 HTTP 요청은 노드 내부 구현입니다. 바깥쪽 임무 흐름에서는 Coordinator가 결과를 기다리고 상태를 보고합니다.

- LLM 해석: plan 후보 생성
- VLM 선택: 구조화된 시각 판단
- VLA 실행: 짧은 행동 청크 수행
- Coordinator: 검증·순서·재시도·최종 판정

[상세: LLM 노드](../../engine/nodes/llm/llm.hpp) · [VLM 노드](../../engine/nodes/vlm/vlm.hpp) · [VLA 노드](../../engine/nodes/vla/vla.hpp)

[이전: 명령 생애주기](02-command-lifecycle.md) · [다음: 분리수거 미션](04-sorting-mission.md)
