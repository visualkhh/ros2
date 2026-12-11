# 구조 — srf-recycling-ws

이 문서는 **무엇이 어디 있고, 어떤 프로세스로 돌며, 데이터·모델이 어떻게 흐르나** 를 한 장으로 보여 준다.
노드·토픽 상세는 [engine.md](engine.md), 미션 흐름은 [mission.md](mission.md) 와 [software-architecture/](software-architecture/README.md).

## 1. 저장소

| 폴더 | 내용 |
|---|---|
| `engine/` | 로봇 프로그램. `engine.cpp` 가 노드를 조립하고, `run.cpp` 가 실기 장치를 꽂는다. `nodes/` = mission · detect · nav · vla · status, `hardwares/` · `sensors/` · `controls/` = OpenCR · LDS-03 · RealSense, `description/` = URDF·SRDF·메시 |
| `simulator/` | `main.cpp` 가 같은 `Engine` 에 시뮬레이터 장치를 꽂는다. `world/` 미로·물품·상자, `robot/` 로봇 물리, `render/` · `view/` 그리기, `hardwares/` 가짜 센서, `tools/` 스냅샷·데이터셋·VLA 시범·시험 스크립트 |
| `viz/web/` | 웹 Viz 게이트웨이 (C++) + 브라우저 플러그인 (`www/plugins/`) |
| `tools/` | AI 서버 (`detector.py` 검출, `vla_server.py` VLA, `cloude/` AI API 게이트웨이), 크로스 빌드 (`cross/`) |
| `ml/` | 학습 — `yolo-obb` · `yolo-seg` · `detector` (검출), `vla` (SmolVLA), `vlm` · `llm` (지금 엔진이 쓰지 않음) |
| `data-maker/` | 실기 사진 모으기 앱 (`maker/`), 라벨러 (`labeler/`), 시뮬레이터 데이터 엔진 (`engines/`) |
| `firmware/opencr/` | OpenCR 펌웨어 |
| `artifacts/` | `maps/` 지도 + 마커, `configs/` 정책·자세·모델 선택·검출 거르기, `models/` · `ml/` 모델 (git 밖), `logs/` |
| `tests/` | 단위 시험 (`srf_recycling_ws_tests`) |

## 2. 프로세스

```mermaid
flowchart LR
  subgraph PI["로봇 pak (Raspberry Pi)"]
    REAL["srf_recycling_ws_real<br/>(engine + 실기 장치)"]
    OPENCR["OpenCR 펌웨어<br/>바퀴·팔·그리퍼·IMU"]
    REAL -- "/dev/opencr 115200" --> OPENCR
  end
  subgraph PC["PC (pa200)"]
    SIM["srf_recycling_ws_simulator<br/>(engine + MuJoCo 미로)"]
    VIZ["웹 Viz 게이트웨이 :8080"]
    DET["검출 서버 :8768"]
    VLA["VLA 서버 :8766"]
    CLD["AI API 게이트웨이 :8769"]
  end
  BROWSER["브라우저"] --> VIZ
  VIZ -- "srf peer :9000" --> REAL
  VIZ -. "또는" .-> SIM
  REAL -- "HTTP /detect" --> DET
  REAL -- "HTTP /act (켰을 때)" --> VLA
  REAL -- "HTTP /#lt;provider#gt;/vla (planner=claude)" --> CLD
  SIM -- HTTP --> DET
```

- **실기와 시뮬레이터가 같은 `Engine` 을 쓴다** — 미션·검출·Nav2·MoveIt 코드가 하나라서, 시뮬레이터에서 고친 동작이 그대로 실기로 간다. 다른 것은 장치(진짜 / 가짜)와 시계(실제 / 시뮬레이션)뿐이다.
- 로봇은 모델을 돌리지 않는다 — Pi 로는 느리다. 모델은 PC 서버에 두고 HTTP 로 부른다. 서버가 없거나 늦으면 스크립트 동작으로 돌아간다.

## 3. 엔진 안 (요약)

```mermaid
flowchart TB
  CAM["RealSense color/depth"] --> DETN["object_detector"]
  DETN -- "item_* / box_* 마커 · seen · tracks" --> MM["mission_manager<br/>(판단·순서·재시도)"]
  MM -- "navigate_through_poses" --> NAV["Nav2 (bt_navigator…)"]
  MM -- "plan_route()" --> CELL["nav_cell_planner"]
  MM -- "vla_pick (선택)" --> VP["vla_pilot"]
  MM -- "cmd_vel_recycle (50)" --> TM["twist_mux"]
  NAV -- "cmd_vel_nav (10)" --> TM
  VP --> TM
  TM --> SM["velocity_smoother → collision_monitor → cmd_vel"]
  MM -- "arm_joint_command_mission (50)" --> JM["joint_state_mux"]
  VP --> JM
  JM --> ARM["arm_command_controller → OpenCR"]
```

- 바퀴·팔 명령은 우선순위 mux 로 하나만 나간다 (텔레옵 100 > 미션 50 > 서보 40 / Nav2·MoveIt 10). 이유와 상세: [software-architecture/05](software-architecture/05-communication-and-cancel.md).
- 위치: EKF (odom) + Cartographer (map), 켤 때 `artifacts/maps/map.json` 의 마지막 지도·위치를 이어 받는다.

## 4. 데이터 · 모델 흐름

```mermaid
flowchart LR
  SIMD["simulator/tools/dataset.cpp<br/>(자동 정답)"] --> LJ["labels.jsonl"]
  MAKER["data-maker (실기 사진)"] --> LAB["labeler (초안 + 손질)"] --> LJ
  LJ --> YOLO["ml/yolo-obb convert → train"] --> MDL["artifacts/models/detector/#lt;이름#gt;"] --> DS["검출 서버 :8768"]
  DEMO["simulator/tools/vla_demos.cpp<br/>(진실값 선생, --pick-only)"] --> LR["ml/vla/to_lerobot.py"] --> TR["lerobot-train (smolvla_base)"] --> RUN["artifacts/ml/vla/runs/#lt;run#gt;/checkpoints"] --> VS["VLA 서버 :8766"]
```

- 쓸 모델은 `artifacts/configs/ml/model.json` 이 정한다. 상세: [ml/README.md](../ml/README.md), [data-maker/README.md](../data-maker/README.md).
- VLA 입력: RealSense color + depth, state 9 (관절 4 · 그리퍼 위치 · 그리퍼 전류 · 대상 xyz). 출력: 50칸 행동 묶음 (속도 2 · 관절 4 · 그리퍼 · 끝).
  모델의 state 칸 수가 엔진과 다르면 서버가 거절한다 — `model.json` 의 VLA 런을 바꿀 때 확인한다.
