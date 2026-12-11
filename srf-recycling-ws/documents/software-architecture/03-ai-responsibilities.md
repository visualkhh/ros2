# 03. AI 서버와의 경계

[아키텍처 목차](README.md)

## 목표

신경망은 "영상 → 답" 만 하고, 그 답을 믿을지 · 어떻게 쓸지는 엔진 코드가 정한다. 그래서 모델을 바꿔도 미션 규칙 · 안전 검사는 그대로고, 서버가 죽어도 로봇이 엉뚱하게 움직이지 않는다.

| 서버 | 부르는 노드 | 언제 | 받는 것 | 엔진이 하는 일 |
|---|---|---|---|---|
| 검출 `tools/detect_server.py` (:8768) | `object_detector` | 검출이 켜진 동안 영상마다 | bbox · 종류 · 화면 각도 · 윤곽 · AprilTag | 거르기, 깊이로 3D, 트랙 · 지도 마커 |
| VLA `tools/vla_server.py` (:8766) | `vla_pilot` | 집기에서 `pick.vla.enabled` 일 때 | 행동 50칸 `[v, w, j1~4, grip, done]` | 한계로 자르고 10 Hz 로 실행, 2칸마다 다시 묻기 |
| AI 계획 `tools/cloude/cloude_ai_server.py` (:8769) | `mission_manager` 직접 (HTTP) | 집기에서 `pick.planner.mode = claude` 일 때, 물체마다 첫 시도 한 번 | 물체 상자 · 선/누움 · 몸 미세 조정 · 관절 차례 | 범위 · 바닥 검사 후 실행, 아니면 스크립트 집기 |

## 검출 서버 → 물체 마커

### 보내는 것 · 받는 것

- `object_detector` 는 검출이 켜지면 (`object_detector/set_watch` · `watch`) 손목 RealSense 색 영상을 **최대 12장 겹쳐** 보낸다 — WiFi 왕복이 길어 하나씩이면 초당 3~5장이었다 (`object_detector.hpp:98-100`).
- 요청: `POST <서버>/detect/<모델>` multipart — `info` (encoding · width · height · `meta`: 찍은 시각과 그때의 TF 묶음 `base_link←카메라`, `map←base_link`, `base_link←end_effector_link`) + 원본 이미지 바이트 (`object_detector.cpp:381-407`). 서버에 기본 모델은 없다 — 모델 이름은 `model.json detector.model` (지금 `yolo_obb_sim_v3`) 이나 viz 에서 고른다 (`object_detector/model`).
- 답: `objects: [{category, label, bbox(0~1000), angle?, angle_confidence?, polygon?, score…}]`, `tags`. 종류는 `can | pet | paper | bin | tag | obstacle` (`perception.hpp:15`). YOLO-OBB 모델은 회전 상자의 긴 축을 `angle` 로 준다 (`tools/detector.py:135-159`). 서버가 준 필드는 `seen` 에 다 싣는다.

### 엔진이 거르는 것 (`object_detector.cpp:445-458`, `:679-700`)

1. **그리퍼 마스크** — 손목 카메라에 비친 자기 그리퍼. 지금 그리퍼 벌림에 가장 가까운 측정 다각형 (`artifacts/configs/detector/<real|sim>_realsense_gripper_ignore_mask.json`) 이 상자 (윤곽이 있으면 윤곽) 를 60 % 넘게 덮으면 버린다 (`gripper_mask.hpp`, `detect_ignore.hpp:19`).
2. **클래스별 거르기** — `artifacts/configs/detector/<real|sim>_realsense_ignore.json`: 너무 작은 · 너무 큰 상자, 끈 클래스 (`detect_ignore.hpp`).
3. **자기 팔** — TF 로 팔 링크를 화면에 그려 그 선이 상자 안에 2점 넘게 들면 그 박스 검출은 버린다 (물품은 쥐려는 것이라 남긴다).
4. 마커로 올리기 전: 로봇 몸 위 · 손끝 10 cm 안 물품 · 박스 20 cm 안 물품 (박스 모서리를 물품으로 부른 것) · 지도 벽 속이나 칸 밖 25 cm 넘음 · **회수통 구역 안 물품** (이미 넣은 것) 은 뺀다. 깊이로 잰 크기가 16 cm 넘으면 물품이 아니라 박스로 본다.

`bin` · `tag` 검출은 마커로 만들지 않는다. 회수통은 지도 마커로만 안다.

### 깊이로 자리 재기 (`perception.hpp:55-122`)

`locate_shape(frame, bbox, radius)` — bbox 안 깊이에서 **바닥 위로 솟은 덩어리**를 잡아 그 가운데 (base_link), 바닥 위 긴 축 방향 (`axis_yaw`), 길쭉함 (`elongation`), 발자국 크기를 낸다. 색 · 깊이는 시각이 가장 가까운 쌍을 짝짓고, 깊이 센서 (왼쪽 IR) 자세를 따로 쓴다. 물품은 보이는 면에서 반지름 3.3 cm 를 더해 가운데로 (`object_detector.cpp:29`).

- 서 있나 누웠나: 덩어리 윗면이 8 cm 넘으면 `standing`, 아니면 `lying` (`object_detector.cpp:557-559`).
- 누운 것 긴 축: 덩어리가 길쭉하면 (1.6 이상) 그 축, 아니면 검출 각도 (`angle_confidence ≥ 0.5`) 를 물체 높이 바닥으로 투영 (`:560-570`).

### 트랙 = 지도 마커 (`object_marks.hpp`)

- 같은 물체: 물품 15 cm · 박스 25 cm 안에서 다시 보이면 자리를 평균한다. 물품끼리는 종류가 달라도 같은 물체로 보고 가장 많이 본 종류를 쓴다 (캔 · 페트 헛갈림).
- 상태: `tentative` (후보) → 처음 10장 안에 2번 검출되면 `confirmed` → 이 장에 없으면 `coasting`.
- 지우기: 보여야 할 자리 (화면 안 · 거리 안 · 그리퍼에 안 가림) 에서 깊이가 바닥만 3장 · 0.7 s 넘게 보이면, 깊이를 못 쓰면 1.5 s 동안 한 번도 못 보면. 후보가 10장 안에 확정 안 되면 헛 검출로 지운다.
- 마커 이름 `item_<종류>_<번호>` · `box_<번호>`, 속성 `category` · `seen` · `track` · `state` · `confidence` · `pose` · `length`. 이름 붙인 기억 마커 `memory_<name>` 는 자동으로 지우지 않는다 (`object_detector/remember` · `forget`).

## VLA 서버 ↔ vla_pilot

**언제 쓰나**: `pick.vla.enabled` 가 켜졌을 때, **쥐는 순간만**. 다가가기 · lock on · 누운 것 정렬은 스크립트가 다 하고, 물체 가운데가 몸 앞 `pick.vla.start_m` (기본 0.15 m, `vla.yaml` 은 0.55 m) 에 서면 넘긴다 (`mission_manager.cpp:1655`, `:1784-1806`). 처음부터 VLA 에 맡기면 빈 바닥 · 공중에서 쥐었기 때문이다.

미션 → `vla_pilot` (action `vla_pick`, `mission_manager.cpp:2562-2637`):

```json
{"task": "pick up the can", "url": "<model.json vla.url 또는 pick.vla.url>",
 "target": [x, y, z], "execute_steps": 2, "hz": 10, "timeout_s": 40}
```

- `task` 단어: can → `can`, pet → `plastic bottle`, paper → `paper box`.
- `target` 은 지도 마커가 아니라 **lock on 이 방금 잰 물체 가운데 (base_link)** 다.
- 먼저 팔을 주행 자세 (cruise) · 그리퍼 열림으로 둔다.

`vla_pilot` → VLA 서버 (`vla_pilot.cpp:259-282`, `:339-443`):

- 요청 `POST <서버>/act/<model.json vla.model>` multipart: `info {task, state, realsense{encoding,width,height}, depth{…}}` + RealSense 색 영상 + 깊이 영상.
- `state` 9개: 관절 4 (− 관절 offset) · 그리퍼 위치 · 그리퍼 전류 · 대상 xyz.
- 답 `{"actions": [[v, w, j1, j2, j3, j4, grip, done], …]}` (50칸 = 10 Hz 로 5 s 치).
- 실행: 10 Hz 로 한 칸씩. `v` ≤ 0.15 m/s · `w` ≤ 1.0 rad/s 로 잘라 `cmd_vel_recycle`, 관절은 offset 을 더하고 한계로 잘라, 그리퍼는 −10 ~ 17.5 mm 로 잘라 `arm_joint_command_mission` 으로 (`vla_pilot.cpp:25-26`, `:284-295`).
- **다시 묻는 간격**: 묶음에서 `execute_steps` (지금 2) 칸을 쓰면 그때 관측으로 다시 묻는다. 묻는 동안 남은 칸을 이어 실행하고, 새 묶음이 오면 관측 시각 뒤 지난 칸만큼 건너뛰어 갈아탄다. 5칸은 늦게 다시 봐 내려가서 안 닫고 올라가 허공에서 닫았다 (`mission_policy.hpp:182`).
- 끝: 행동의 `done > 0.5` → ok, 40 s 넘음 → timeout, 서버 실패 3번 잇달아 → server, 영상 없음 3 s → camera, 취소 → cancel.

미션 쪽 판정: VLA 가 도는 동안 0.5 s 마다 그리퍼 쥠을 보고 **2번 잇달아 쥐었으면 VLA 를 끊고** 손을 8 cm 든다. VLA 가 `done` 을 내도 쥠이 확인돼야 성공이다. 3번 (`pick.vla.attempts`) 못 쥐면 `fallback` 이면 스크립트 집기.

관절 offset: `artifacts/configs/offset/<real|sim>_vla_gripper_offset.json` 의 `vla_joint_offset_rad` — 학습 (시뮬) 팔과 실기 팔의 영점 차이. 집기마다 다시 읽는다. 지금 실기 값은 0.

## AI 계획 서버 (Claude · OpenCode)

**언제 쓰나**: `pick.planner.mode = claude` (명령 `planner=claude` 또는 viz VLA 패널) 일 때, 스크립트 집기 바로 전, **물체마다 첫 시도만** (API 호출을 아끼려고) (`mission_manager.cpp:1807-1842`).

1. 선/누움에 맞는 집기 준비 자세 (`pick_standing_ready` · `pick_lying_ready`, joint1 은 물체 쪽, 그리퍼 열림) 로 가서 찍는다.
2. `POST <model.json planner.url 또는 pick.planner.url>` (예 `/opencode-go/vla`), 300 s 까지 기다린다. 본문: JPEG base64, 종류, 크기, 그리고 `state` — 관절, 카메라 이름 · 화각 · 내부값 · `base_link←카메라` TF, 손끝 · 바닥 높이, lock on 이 잰 대상 (base_link · 화면 자리), 관절 한계, 그리퍼 열림/닫힘 값, 이름 붙은 자세 (`mission_manager.cpp:2386-2456`).
3. 답 `plan`: `bbox` · `pose` (standing|lying) · `xyz` · `twist {turn_deg, forward_m}` · `joints [[j1,j2,j3,j4,grip], …]`.
4. 엔진 처리 (`mission_manager.cpp:2463-2560`):
   - `bbox` 를 같은 `locate_shape` 로 깊이 3D 로 바꿔 물체 자리를 고친다. 못 재면 AI 의 `xyz` (손 닿는 범위 안일 때만), 그것도 없으면 lock on 자리.
   - 관절 차례를 쓰기 전에 **다 검사**: 몸 조정이 15° · 6 cm 안, 관절마다 범위 안, 그리퍼 값 범위 안, 기구학으로 손끝이 바닥 아래로 안 가나. 하나라도 걸리면 AI 관절은 안 쓰고 스크립트 집기.
   - 통과하면 몸을 돌고 · 앞으로 간 뒤 관절 차례를 MoveIt 으로 밟고, 쥠을 확인한다.

## LLM · VLM

`run-llm-server.sh` · `run-vlm-server.sh` 와 `tools/llm_server.py` · `tools/vlm_server.py` 는 있지만, **지금 미션 · 검출 · 내비 · VLA 노드 중 LLM · VLM 서버를 부르는 코드는 없다**. 명령 문장은 규칙 (단어 찾기, `parse_command`) 으로 해석하고, 대상 선택 · 보류는 VLM 이 아니라 검출 트랙과 미션 규칙이 한다. (AI 계획 서버에도 `/llm` · `/vlm` 경로가 있지만 엔진은 `/vla` 만 부른다.)

[이전: 명령 생애주기](02-command-lifecycle.md) · [다음: 분리수거 미션](04-sorting-mission.md)
