# 01. 시스템 구성과 역할

[아키텍처 목차](README.md)

## 런타임 구성

` srf-recycling-ws `는 시뮬레이터와 실물에서 같은 임무 계층을 사용할 수 있도록, 임무 오케스트레이션과 장치·AI 어댑터를 노드로 나눕니다.

```text
사용자/UI
  └─ prompt_input             문장 접수, task action 전달, 상태 중계
      └─ coordinator          규칙/LLM 결과 검증, 임무 단계화, 실행·취소 조정
          ├─ llm               자연어를 스킬 계획 JSON으로 변환
          ├─ vlm               카메라 질문, 물체 선택/검출, 결과 확인
          ├─ vla               영상·상태·지시로 팔/그리퍼/바퀴 행동 생성
          ├─ Nav2              지도 좌표 이동
          ├─ MoveIt            팔 프리셋/궤적 실행
          ├─ scheduler         예약 작업 등록·조회
          └─ map services      지도와 장소 마커 저장·갱신
```

로봇 센서·제어·지도 데이터는 별도 토픽 및 서비스로 노드에 연결됩니다. 예를 들어 Coordinator는 `robot_context`, `odom`, `map_markers`를 구독하고, VLM/VLA는 카메라와 깊이 영상을 사용합니다.

## 각 노드의 책임 경계

| 구성요소 | 이 프로젝트에서 맡는 일 | 맡지 않는 일 |
|---|---|---|
| `prompt_input` | 입력 문장 전달, 빠른 stop 처리, 진행 상태 UI 중계 | 자연어 해석, 분리수거 순서 결정 |
| `coordinator` | 규칙/LLM 사용, 계획 검증, 임무 순서와 재시도/보류, 하위 goal 취소 | 모델 추론 자체, 하드웨어 드라이버 구현 |
| `llm` | 사람 문장 → 허용 스킬과 인자를 가진 계획 JSON | 로봇 직접 구동 |
| `vlm` | 카메라 기반 질문·선택·검출, bbox와 3D 위치 추정 | 미션 전체 순서 지휘 |
| `vla` | pick/place/press 동작의 짧은 재계획 행동 청크 생성 및 적용 | 미션 전체의 성공 여부 결정 |
| Nav2 / MoveIt | 각자 맡은 navigation / motion planning과 실행 | 사용자 문장 이해 |

## 어디서 돌아가는가

저장소 설명 기준으로 Pi/로봇 엔진은 모델 서버에 HTTP로 연결하고, PC에서 LLM/VLM/VLA sidecar를 띄울 수 있습니다. 시뮬레이터와 실물은 실행 스크립트와 하드웨어 구성은 다를 수 있지만 `prompt_input → coordinator → skill nodes`의 프로젝트 임무 흐름은 공통입니다. 배포 옵션과 서버 URL은 [워크스페이스 README](../../README.md)의 실행 스크립트 및 AI 서버 절을 참고하세요.

## 코드 위치

- [Coordinator 헤더](../../engine/nodes/coordinator/coordinator.hpp)
- [PromptInput 구현](../../engine/nodes/prompt_input/prompt_input.cpp)
- [AI·시뮬레이터 통합 테스트](../../tests/test_coordinator.cpp)

[다음: 명령 한 건의 생애주기 →](02-command-lifecycle.md)
