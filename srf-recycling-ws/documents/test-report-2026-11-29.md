> **지난 기록.** 이 시험 때의 구조(coordinator · LLM · VLM · 작업 매트 선별장)는 지금 코드에 없다. 지금 구조는 [README.md](README.md).

# 재활용 미션 통합 시험 기록 — 2026-11-29

발제 문서: [brief.md](brief.md) · 미션 명세 초안: [mission.md](mission.md)

## 환경

- 시뮬레이터: `run-simulator-vizweb-ai.sh --camera 640x480`
- AI: LLM :8767 (gemma3:4b), VLM :8766 (`runs/v1/merged`), VLA :8765 (`runs/v3/head.pt`)
- 지도: `recycling_facility`, 시작 (2.2, 3.9)
- 커밋: srf `24c7682`, parent `dd8adae` (+ 이 문서 커밋)

## 통과

| 시험 | 입력/조작 | 결과 |
|---|---|---|
| MoveIt Plan/Execute | `0.1851,0.0594,0.325,-78.18` | Plan 238 pts / Execute 완료, TCP 0.1859,0.0596,0.3239 (1.4 mm, 0.42° 스냅) |
| MoveIt 속도 | `Speed × 1` → `2` | 3.80 s / 78 pts → 2.06 s / 43 pts |
| MoveIt planner 선택 | `JointSpacePlanner` | status `[srf_moveit/JointSpacePlanner]`, 1.40 s / 30 pts |
| MoveIt controller 선택 | `SimpleControllerManager` | goal별 controller 필드 전달, 실행 완료 |
| TCP 마커 첫 진입 | 새로고침 | 실제 TCP에 원반 표시, edge-on이어도 화면 원형 표시 |
| TCP 드래그 | 노란 원반 드래그 | X 0.194 → 0.1624, Y 0 → 0.0587 |
| Joint Axes | URDF 실제 회전축 | 관절 위치에 마젠타 축 표시 |
| 자연어 규칙 | "바구니 비워 달라고 해" | `request_empty` (LLM 오라우팅 차단) |
| | "지금까지 한 거 저장해" | `save_map`, `map_20261129_231544` 저장 |
| | "작업 매트로 이동해" | `go_to work_mat` → `work_mat_approach` (3.3, 3.9) |
| | "종이 수거함으로 가" | `go_to bin_paper` → `bin_paper_approach` |
| | "춤춰" | `dance` |
| | "앞에 뭐가 보여?" | `vlm_query` 응답 생성 |
| Nav | `캔 수거함 앞으로 가` | `bin_can_approach` 도착 (6.99,2.95, tolerance) |
| Nav (사람 4·지게차 1) | 같은 goal | 장애물 앞 정지 후 도착, `goal_status=reached` |
| 팔 preset | "팔 접어" | STOW 자세 `[0,-1.75,1.344,0.902]`, MoveIt `Execute 완료` |
| 스케줄 | "매일 아침 9시에 분리수거해" | `daily_sort` 등록, `scheduler/status`에 다음 09:00 |
| bag | `srf bag record -a --duration 15s` | 52 topics, 9,508 msgs, 87.5 MB, dropped 0 |
| 단위 테스트 | `run-tests.sh` | srf 99, sim 5, bag 5, ws 56 통과 |

## 실패/보류 — 미션 차단 요인

### 1. VLM 정상 선택 실패 (최우선)

- v1 test 400장: select 40.5%, ambiguous 3.2%, absent 100%, detect precision 0%, recall 0%.
- live: 작업 매트 앞(카메라 424x240, 640x480 모두)에서 초록 캔이 분명히 보이는데
  `{"decision":"hold","reason":"absent"}`.
- 640x480에서 한 번 `{"category":"pet","label":"small_juice",...}`로 **없는 페트병**을 선택, target_xyz 1.43 m(바구니/배경) → VLA가 엉뚱한 곳으로 주행.
- v3 partial adapter(2 epoch) merge 후 test: select 40.9%, ambiguous 0%, detect 1.1% — 개선 없음.
- **원인**: v1/v3 partial 모두 absent로 붕괴. CUDA에서 v3 4 epoch 완료가 필요.
- **영향**: 정상 회차가 VLM에서 멈춰 pick/place까지 못 감. 모호/부재는 hold로 막히지만 reason이 `absent`로 나와 ambiguous 지표는 틀림.

### 2. VLA closed-loop 실패

- press: v1/v3 모두 250+ steps 동안 `v≈0.05`로 전진, gripper만 닫고 버튼을 누르지 못함 → 120 s timeout.
- pick: VLM이 준 target으로 주행/그리퍼 동작은 하지만 `recycling/truth`의 item이 `held`로 바뀌지 않음.
- **원인**: 헤드 정책(30회차, 1,473스텝)이 closed-loop에서 수렴하지 못함. 데모는 조교의 규칙 기반 이동이라 분포도 좁다.
- **영향**: 발제 필수 “접근·집기·놓기 중 하나 이상 VLA”를 현재 모델로는 입증 불가.

### 3. 결과 확인·재시도 미구현

- `Coordinator::sort`는 VLA place 성공 응답 후 `placed[category]++`만 한다. 새 관측으로 바구니 내부/그리퍼 분리를 확인하지 않는다.
- VLM/VLA 실패 시 최대 2회 재관측·재시도 루프가 없다 (absent면 즉시 종료, VLA 실패면 error).
- 발제 ⑤(새 관측 확인)·재시도/개입 기준과 불일치.

### 4. 기타 관찰

- VLM `vlm/objects`(detect)는 정상 장면에서도 빈 배열. `vlm/query`는 자연어 답을 내지만 일반적 묘사 수준.
- 424x240 카메라에서는 VLM이 더 자주 absent. 640x480이 약간 낫지만 결정적이지 않다.
- `prompt/cancel` CLI 호출은 서비스 응답 타입 불일치로 실패 (`service response encoding failed`). 웹/액션 취소는 동작.
- `prompt/preview`는 규칙 적용 후 LLM을 타지 않아 빠르고 안정적이다. 단, 규칙에 없는 표현은 여전히 LLM 품질에 의존.

## 이번에 고친 것

- VLA 9번째 출력 `arm_speed`(rad/s): 데이터 라벨, 학습/평가/ONNX/server, C++ 50 ms 보간, 8출력 v1 하위호환.
- 규칙 기반 명령 고정: 비우기/리필/저장/분리수거/춤/앞에 뭐/작업 매트/바구니/호출 패널/기억/멈춰.
- 바구니·매트·패널 `go_to`는 자동으로 `_approach` 마커로 이동 (물체 중심으로 주행해 막히던 문제).
- MoveIt planner/controller 런타임 선택, Speed ×, TCP 마커/드래그, Joint Axes, ROS2 control joint 한계 오염 수정.
- bag 녹화 확인.

## 다음 (차단 해제 순서)

1. RTX 5060에서 `ml/vlm/train-cuda.sh`로 v3 4 epoch 완료 → `runs/v3/merged` 교체 → VLM 단위 시험(정상/모호/부재) 재측정.
2. VLA 데모를 더 다양하게(속도·접근 방향·실패 복구) 생성하고 v4 학습. closed-loop press/pick부터 성공률 측정.
3. `sort`에 결과 확인(새 카메라 관측 + `recycling/truth` 대조)과 2회 재시도 루프 추가.
4. VLM 정상 선택이 안정되면 `캔 1개 → 캔 바구니` 전체 공정을 같은 회차 ID로 녹화·재생.

## 2026-11-29 23:20 추가 시험 (규칙·재시도·approach 배포 후)

| 시험 | 결과 |
|---|---|
| "지금까지 한 거 저장해" (submit) | `save_map` done, `artifacts/maps/map_20261129_231544` 생성 |
| "캔 수거함 앞으로 가" | `bin_can_approach`로 리다이렉트, (6.99,2.95) 도착 |
| "작업 매트로 이동해" | `work_mat_approach` (3.3,3.9) |
| "종이 수거함으로 가" | `bin_paper` 계획, approach 마커 사용 |
| VLM 재시도 (can, 640x480) | 3회 모두 `hold/absent` → pick 단계 skipped |
| VLM 재시도 (all, 640x480) | 한 번 `pet/small_juice` 오선택(target 1.43 m), 다른 회차 absent |
| "앞으로 1미터 가" → "멈춰" | 즉시 정지, vel 0, 이전 task cancelled |
| bag 15 s | 52 topics, 9,508 msgs, 87.5 MB, dropped 0 |

### 확인된 미션 차단
- VLM은 640x480에서도 정상 캔을 3회 연속 absent로 보류했다. v1 test select 40.5%와 일치하는 붕괴.
- VLA press/pick은 120 s 안에 완료되지 않는다. v1/v3 모두 전진만 하거나 그리퍼만 닫는다.
- 따라서 "캔 1개 → 캔 바구니" 전체 공정은 VLM 선택 단계에서 멈춘다. VLA까지 도달한 회차도 pick이 held를 만들지 못했다.

## VLA arm_speed 실측

- v3 head(9출력)로 press goal 실행 중 `arm_joint_command`가 **17~19 Hz**(50 ms 간격)로 publish됨.
  기존 4 Hz 위치 명령을 `arm_speed` 한계로 50 ms 보간하는 경로가 실제로 동작한다.
- feedback 원출력: `v=0.0526, w=-0.0025, gripper=-0.0034, speed=0.3079`.
- v1 head(8출력)도 C++ 노드가 받아 speed 기본 0.8로 실행한다(하위호환).
- 단, press 동작 자체는 120 s 안에 버튼을 누르지 못했다(모델 정책 문제, 위 2절).
