# 개념 정리 — 로봇은 AI 를 어디에 쓰나

## 0. 한 문장

**미션 코드(규칙)가 일을 차례로 하고, AI 는 "눈"(검출기)과 고를 수 있는 "손"(VLA · AI API 집기)만 맡는다.**
경기장은 2.4×2.0 m 닫힌 미로, 수거함은 3개(캔 · 페트 · 종이). 로봇은 물품을 찾아 집어 맞는 수거함에 넣는다.

```
손목 RealSense 영상 ──▶ object_detector ──POST /detect/<모델>──▶ detect_server :8768 (YOLO-OBB)
                          │  물체 상자 + AprilTag → depth 로 3D → 트랙 · 지도 마커
                          ▼
                    mission_manager (규칙: 찾기 → lock on → 집기 → 넣기)
                          │ 집기 방법 (정책 artifacts/configs/policy/mission/*.yaml)
                          ├─ script (기본)  : lock on 이 잰 자리로 IK
                          ├─ vla            : vla_pilot ──POST /act/<run>/<step>──▶ vla_server :8766 (SmolVLA, 10 Hz)
                          └─ claude         : ──POST /<provider>/vla──▶ cloude_ai_server :8769 (Claude · OpenCode, 한 번)
                          (vla · claude 가 못 쥐면 script 로 돌아간다)
```

## 1. 왜 이렇게 나눴나

- **위치는 숫자로 정확해야 한다.** 큰 언어·시각 모델이 글자로 내는 상자는 몇 cm~수십 cm 틀린다. 그래서 "어디 있나" 는 작고 빠른 **전용 검출기**가 상자를 내고, 3D 위치는 그 상자 안의 **depth** 로 잰다.
- **순서는 규칙이 더 믿을 만하다.** 찾기 → 집기 → 넣기 순서와 안전(속도 · 관절 한계 · 시간 제한)은 엔진 미션 코드가 쥔다. 모델 출력은 늘 "후보" 이고, 검사를 통과해야 움직인다.
- **집기는 바꿔 끼울 수 있게.** 같은 자리에서 script · VLA · AI API 중 하나를 정책으로 고르고, 실패하면 script 로 돌아온다 → 새 방법을 시험해도 미션이 멈추지 않는다.
- **무거운 모델은 PC 에.** 로봇(Pi)은 영상만 보내고, GPU 가 있는 PC 서버가 답한다. 모델 파일은 로봇에 없다.

## 2. 모델별 한 줄

| | 입력 | 출력 | 학습 | 문서 |
|---|---|---|---|---|
| 검출기 (YOLO-OBB 기본) | 영상 한 장 | `[{category, label, bbox 0~1000, angle, angle_confidence}]` + `tags` | 시뮬 · 실사진 라벨로 이어 학습 | [yolo-obb/README.md](yolo-obb/README.md) |
| VLA (SmolVLA) | 지시문 + 손목 color · depth + state 9 | 50 칸 `[v, w, j1~4, grip, done]` | 시뮬 조교 시범으로 모방학습 | [vla/VLA.md](vla/VLA.md) |
| AI API (Claude · OpenCode) | 손목 영상 + 상태 JSON | 쥘 계획 JSON (bbox · 자세 · 관절 차례) | 없음 (프롬프트) | [tools/cloude/README.md](../tools/cloude/README.md) |
| VLM · LLM | 영상+질문 / 대화 | 글 | VLM 만 LoRA | [vlm/VLM.md](vlm/VLM.md) · [llm/README.md](llm/README.md) — 지금 엔진이 안 부른다 |

## 3. 용어

| 말 | 뜻 |
|---|---|
| 검출 (detect) | 영상 속 물체의 종류와 상자를 찾는 일. 상자 좌표는 영상 크기를 0~1000 으로 본 정수 `[x0, y0, x1, y1]` |
| OBB | 회전 상자. 누운 물품의 긴 축 각도를 알려 준다 |
| AprilTag | 수거함 안쪽 뒷벽의 흑백 표식 (tag36h11, 30 = can · 31 = pet · 32 = paper). 검출 서버가 같이 읽어 수거함 종류를 확인한다 |
| lock on | 미션이 집을 물체 하나를 정해 그 앞에 서는 단계 |
| VLA | Vision-Language-Action. 영상 + 지시문 + 로봇 상태 → 바로 관절 명령 |
| 조교 (teacher) | 시뮬레이터 진실값으로 집는 스크립트. VLA 의 정답 행동을 만든다 → [vla/teacher.md](vla/teacher.md) |
| 시범 (episode) | 조교가 한 번 집은 기록 (10 Hz 관측 + 행동) |
| 체크포인트 `<run>/<step>` | VLA 학습 중 저장한 모델 (예: `smolvla-v11/020000`) |

## 4. VLA 는 강화학습이 아니다

**모방학습(행동 복제)** 이다. 보상도, 정책이 스스로 해 보며 배우는 루프도 없다. 조교가 낸 (관측, 행동) 쌍을 그대로 따라 하도록 회귀한다.
"틀어졌을 때 돌아오는 법" 은 DART 로 넣는다: 시범을 찍을 때 실행 행동에 가끔 잡음을 넣고, 정답은 조교의 깨끗한 행동으로 둔다.
시뮬 데이터만으로 배우므로 실기와의 차이(영상 · 물리 · 팔 영점)가 남는다 — 팔 영점은 `artifacts/configs/offset/real_vla_gripper_offset.json` 으로 다시 학습 없이 메운다.

## 5. 학습 데이터는 시뮬레이터가 만든다

시뮬레이터는 학습 방법이 아니라 **데이터 공장**이다: 그림과 정답(진실값)을 같이 낸다.

| 공장 | 무엇을 | 쓰는 곳 |
|---|---|---|
| `simulator/tools/dataset.cpp` · data-maker | 장면을 무작위로 바꿔 찍은 영상 + 물체 상자 · 윤곽 · 보이는 비율 · 수거함 · 태그 | 검출기 (`ml/detector` · `ml/yolo-*`), VLM |
| `simulator/tools/vla_demos.cpp` | 조교가 집는 시범 (손목 color · depth · 관절 · 전류 · 행동) | VLA |

`ml/` 은 시뮬레이터 코드를 링크하지 않고 결과 파일만 읽는다. 실사진은 data-maker 라벨러로 라벨을 붙여 검출 데이터에 섞는다 (그리퍼 · 찌그러진 종이팩 클래스는 실사진 라벨로만 배운다 — `ml/detector/train.py` `CLASSES` 주석).

## 6. 기록

- 서버마다 요청 · 응답을 `artifacts/logs/<서버>_server.log` 에 남긴다 (영상은 크기만). AI API 는 호출마다 `artifacts/logs/cloude_usage.jsonl` 한 줄.
- 엔진 쪽: `object_detector/status` (검출 왕복 시간 · 마지막 응답), `vla_pilot/status` (요청 수 · 평균 ms · 서버 `/health`) — viz 패널에서 본다.
