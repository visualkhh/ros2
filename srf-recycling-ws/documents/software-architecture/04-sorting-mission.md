# 04. 분리수거 미션: 선택에서 검증까지

[아키텍처 목차](README.md)

예시: **“앞에 있는 캔을 주워 분리수거해”**. 이는 `where=here`이므로 현재 앞에 있는 대상 하나를 처리하는 요청입니다. 기본 작업 매트 방식이면 작업 매트와 대상이 없어질 때까지 반복합니다.

## 대표 흐름

```mermaid
flowchart TD
  Start[sort plan] --> At{where=here?}
  At -->|아니오| WorkMat[Nav2: work_mat_approach]
  At -->|예| Select[VLM select(target)]
  WorkMat --> Select
  Select --> Decision{select?}
  Decision -->|absent| Done[대상이 없어 완료]
  Decision -->|ambiguous / hold| Hold[보류 + 알림, 안전하게 멈춤]
  Decision -->|select| Depth{유효한 3D 좌표?}
  Depth -->|아니오| HoldDepth[no_depth 보류]
  Depth -->|예| Capacity{바구니 용량 확인}
  Capacity -->|가득 참, stop 정책| HoldBin[알림 + hold]
  Capacity -->|가득 참, request_empty| Empty[호출 패널 이동 + VLA 버튼]
  Empty --> WorkMat
  Capacity -->|여유 있음| Pick[VLA pick]
  Pick --> VerifyPick[VLM: 손에 들었나?]
  VerifyPick -->|실패| RetryPick[새 관측 후 제한 재시도]
  RetryPick --> Pick
  VerifyPick -->|확인| NavigateBin[Nav2: bin 접근점]
  NavigateBin --> Place[VLA place]
  Place --> VerifyPlace[VLM: 바구니 안인가?]
  VerifyPlace -->|실패| RetryPlace[제한 재시도 또는 실패]
  RetryPlace --> Place
  VerifyPlace -->|확인| Count[placed 개수 갱신]
  Count --> At
```

## 제어 권한과 데이터

1. **대상 선택**: Coordinator가 `vlm/select`에 `target`을 전달합니다.
2. **위치 준비**: VLM이 bbox를 찾고 깊이·TF로 `base_link` 기준 3D 위치를 만듭니다. 좌표가 없으면 집기를 시도하지 않습니다.
3. **집기**: Coordinator는 VLA에 `kind=pick`, instruction, target_xyz, 대상 바구니를 포함한 JSON goal을 전달합니다.
4. **집기 확인**: 새 카메라 관측을 질문해 그리퍼가 물체를 잡았는지 확인합니다. “VLA가 멈춤/성공을 보고했다”만으로 물체를 확보했다고 단정하지 않습니다.
5. **이동**: 지도 마커의 `_approach` 위치로 Nav2 goal을 보냅니다. 바구니 중심이 아니라 접근점을 사용합니다.
6. **놓기와 확인**: VLA place 후 VLM으로 바구니 안에 들어갔는지 확인합니다. 검증 전에 누계에 더하지 않습니다.
7. **반복**: 새 관측으로 다음 물체를 고릅니다. `where=here`는 한 개만, 작업 매트 모드는 제한된 회차 동안 반복합니다.

## 멈추거나 보류하는 조건

- VLM이 `absent` 판단: 더 처리할 대상이 없으므로 정상 완료
- VLM이 `hold` 또는 모호함: 사람에게 이유를 알리고 뒤 단계 차단
- 3D 깊이 좌표 없음: 집기하지 않음
- 바구니 full: 정책에 따라 알림/보류 또는 호출 패널에서 비우기 요청
- 집기·놓기 재시도 소진, 하위 노드 오류, 취소: 미션 실패/취소로 종료
- 놓기 검증 실패: 성공으로 세지 않고 `unverified` 보고

## 재시도와 한계

현재 Coordinator 코드는 선택 및 집기에서 제한 재시도 로직을 갖고, 배치 동작도 제한적으로 재시도합니다. 숫자와 각 분기 조건은 바뀔 수 있으므로 정확한 현재 구현은 [sort()](../../engine/nodes/coordinator/coordinator.cpp#L541-L763)를 기준으로 확인하세요. 바구니 채움 수는 Coordinator가 넣은 개수와 marker capacity를 비교하는 로직이므로, 사람이나 외부 시스템이 바구니를 바꿨다면 실제 물리적 채움량과 차이가 날 수 있습니다.

[이전: AI 역할](03-ai-responsibilities.md) · [다음: 통신·취소](05-communication-and-cancel.md)
