# VLA — 손목 영상 + 팔 상태 → 집는 팔 동작

**목표**: 물체 앞에 선 로봇이 "pick up the can" 같은 한 줄 지시와 손목 RealSense 영상만 보고, 팔 관절·그리퍼를 0.1 초마다 어떻게 움직일지 스스로 정한다.
스크립트 집기는 "물체가 여기 있다"는 3D 추정 하나에 기대어 한 번에 움직인다. 추정이 몇 cm 틀리면 빗나간다.
VLA 는 움직이는 동안에도 계속 영상을 다시 보고 고치므로, 위치 추정이 조금 틀려도 따라잡을 수 있다 — 이것이 VLA 를 두는 까닭이다.

비유: 스크립트 집기는 "눈 감고 외운 자리로 손 뻗기", VLA 는 "보면서 손을 맞춰 가기".

## 1. 모델 — SmolVLA (Hugging Face LeRobot)

- 사전학습된 `lerobot/smolvla_base` 를 우리 시범으로 **이어 학습**한다 (`ml/vla/train-smolvla.sh`).
- **모방학습**이다. 보상·강화학습이 없고, 시뮬레이터 안의 조교(teacher)가 한 행동을 그대로 따라 하도록 배운다 → [teacher.md](teacher.md).
- 한 번 물으면 앞으로 **50 칸 (10 Hz 로 5 초치)** 행동 묶음을 낸다 (`engine/nodes/vla/vla_pilot.hpp`).

## 2. 입력과 출력 — 꼴(format) 두 가지

모델이 받는 것의 순서·크기는 `ml/vla/to_lerobot.py` 의 `FORMATS` 한 곳에서 정한다. 서버도 이 표를 import 한다 (학습과 실행이 어긋나지 않게).

| 꼴 | 카메라 | state | action |
|---|---|---|---|
| **pick** (지금, `--pick-only` 시범) | `realsense` 손목 color 640×360 · `depth` color 에 맞춘 깊이 640×360 | **9**: j1~j4 · grip(그리퍼 위치) · cur_grip(그리퍼 전류) · target_x·y·z (대상 가운데, base_link, m) | **6**: j1~j4 · grip · done |
| v10 (옛 꼴, `smolvla-v10`) | realsense 640×360 · pi 400×300 · depth 424×240 | 13: 관절 5 · 전류 5 · odom v·w · 앞 라이다 최소 | 8: v · w · j1~j4 · grip · done |

- **그리퍼 전류**를 넣는 까닭: 쥐었는지는 영상보다 전류가 확실하다 (조교도 전류 0.5 A 이상 + 쥠으로 닫기 끝을 판정한다).
- **대상 xyz** 를 넣는 까닭: 같은 종류가 여럿 보일 때 "어느 것" 인지 알려 준다. 실기에서는 검출·트래킹 값이라 틀리므로, 학습 때 일부러 잡음(회차 치우침 σ 2 cm + 스텝 σ 5 mm)을 섞는다.
- **depth** 는 3채널 그림으로 바꿔 넣는다: 가까울수록 밝게, 2 m 이상·값 없음은 0 (`DEPTH_FAR_MM = 2000`).
- 지시문은 `pick up the <종류 단어>` (can · aluminum can · drink can · PET bottle · plastic bottle · paper · paper box · carton 중 하나, `vla_demos.cpp category_word`).
- **done**: 조교가 끝났다고 한 칸에서 1. 엔진은 0.5 를 넘으면 집기를 끝낸다.

## 3. 서버 — `tools/vla_server.py` (:8766, `ml/vla/.venv`)

| 경로 | 하는 일 |
|---|---|
| `GET /health` | `{"ok", "models": ["<run>/<step>" …], "loaded": [{"name","format","state"}], "name", "loading", "error"}` |
| `POST /load/<run>/<step>` | 뒤에서 불러오기 시작 (바로 답한다) — 엔진이 model.json 의 모델을 미리 올린다 |
| `POST /act/<run>/<step>` | multipart: `info` JSON `{"task", "state": [...], "realsense": {"encoding": jpeg\|rgb8\|bgr8, "width", "height"}, "depth": {"encoding": 16UC1\|jpeg, …}}` + 영상 파트 `realsense` · `depth` (v10 은 `pi` 도) → `{"actions": [[v, w, j1, j2, j3, j4, grip, done] × 50], "ms"}`. 아직 안 올라왔으면 503 |

- 모델 꼴은 체크포인트의 **행동 길이**로 안다 (6 = pick, 8 = v10). state 개수가 꼴과 다르면 400.
- 답은 **늘 8 칸**이다. pick 꼴은 앞에 v, w = 0 을 붙인다 (몸은 서 있다) — 엔진이 한 가지 꼴만 읽으면 되게.
- 체크포인트 목록: `artifacts/ml/vla/runs/<run>/checkpoints/<step>/pretrained_model/model.safetensors` 가 있는 것. GPU 에 최대 2 개까지 올려 두고 오래 안 쓴 것부터 내린다.
- `--dump DIR` 을 주면 요청마다 받은 영상·state·행동을 `.npz` 로 남긴다 (학습 프레임과 비교용).

## 4. 엔진에서 — `vla_pilot` 노드 (action `vla_pick`)

1. `mission_manager` 가 lock on 으로 물체 앞 `pick.vla.start_m` (기본 0.15 m) 에 선 뒤 `vla_pick` 을 부른다 (정책 `pick.vla.enabled`).
2. 노드는 손목 color · depth · joint_states 최신 값으로 state 9 를 만들어 `POST <서버>/act/<model.json 의 vla>` 한다.
3. 받은 50 칸을 10 Hz 로 실행하되, `execute_steps` 칸(기본 2)을 쓰면 다시 묻는다. 묻는 동안 남은 칸을 이어 실행해 멈추지 않는다.
4. 관절은 한계 안으로 자르고, `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json` 의 `vla_joint_offset_rad` 만큼 보낼 때 더하고 state 에서는 뺀다 — 시뮬 팔과 실기 팔의 영점 차이를 다시 학습하지 않고 메운다.
5. done · 시간 초과(40 s) · 서버 오류로 끝나고, `pick.vla.attempts` (3) 번 못 쥐면 스크립트 집기로 돌아간다 (`pick.vla.fallback`).

서버 주소는 정책 `pick.vla.url` (기본 `http://pa200.local:8766/act`, `vla-local.yaml` 은 `127.0.0.1`), 모델은 viz VLA 패널에서 고르면 `artifacts/configs/ml/model.json` 의 `vla.model` 에 적힌다.

## 5. 알고 있는 한계

- 시범은 **시뮬레이터에서만** 나온다. 실기 시연 데이터는 없다 — 영상·물리 차이를 offset 과 잡음으로만 메운다.
- 시범의 대상은 팔이 닿는 자리(어깨에서 0.10~0.50 m, 좌우 ±90°)에서 뽑는다. 이 밖에서 넘기면 배운 적 없는 상황이다.
- 조교가 실패한 회차는 학습에서 빠진다. 조교가 자주 실패하는 구간(`teacher-eval.sh` 표의 `!`)은 시범이 적다.
- 저장소의 `artifacts/configs/ml/model.json` 은 `vla.model = smolvla-v10/020000` (v10 꼴, state 13) 인데, `vla_pilot` 은 pick 꼴 state 9 를 보낸다 → 이대로 VLA 집기를 켜면 서버가 400 을 낸다. pick 꼴 체크포인트를 골라야 한다.
