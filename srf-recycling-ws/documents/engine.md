# 엔진 (engine/) — 노드 구성과 아키텍처

[문서 목차](README.md) · AI 층(LLM·VLM·VLA·coordinator)의 책임과 흐름은 [software-architecture](software-architecture/README.md) 와 [ai-redesign](ai-redesign.md), 모델 학습은 [ml/CONCEPTS.md](../ml/CONCEPTS.md).

엔진은 **로봇 한 대를 움직이는 모든 노드를 한 프로세스에서 조립**하는 라이브러리다.
실기(`srf_recycling_ws_real`)와 시뮬레이터(`srf_recycling_ws_simulator`)가 **같은 `Engine` 클래스**를 쓰고, 다른 것은 주입하는 하드웨어(OpenCR · 라이다 · 카메라)뿐이다.
그래서 시뮬레이터에서 돌아가는 Nav2 · MoveIt · coordinator · LLM/VLM/VLA 연결이 그대로 실기에서 돈다.

---

## 1. 한눈에

```mermaid
flowchart TB
  subgraph UI["사람 · 화면"]
    VIZ["viz web (브라우저)<br/>AI 탭 · 지도 · 카메라"]
    CLI["CLI · 스케줄러"]
  end

  subgraph AI["AI 층 (엔진 노드 · 모델 서버는 별도 프로세스)"]
    PI["prompt_input"]
    CO["coordinator<br/>(job 여럿 동시에)"]
    LLM["llm"]
    VLM["vlm"]
    VLA["vla"]
    CTX["ai_context"]
    OM["object_marker"]
  end

  subgraph SKILL["스킬 노드 (모델이 필요 없는 것)"]
    NAV["Nav2<br/>planner · controller · bt_navigator · costmap"]
    MV["MoveIt<br/>planner · executor · group"]
    EXP["explore (frontier)"]
    SCH["scheduler"]
    NB["nav_behavior<br/>hide · approach"]
    PK["pick_place"]
  end

  subgraph STATE["상태 추정 · 지도"]
    EKF["ekf"]
    CART["cartographer (SLAM)"]
    MAP["map_server · map_saver<br/>map_marker · map_catalog"]
    TF["robot_state_publisher (TF)"]
  end

  subgraph MOTION["제어 · 안전"]
    MUX["twist_mux"] --> SM["velocity_smoother"] --> CM["collision_monitor"]
    CTRL["controller_manager<br/>diff_drive · joint_trajectory · arm_command"]
  end

  subgraph HW["하드웨어 (실기 ↔ 시뮬레이터 교체)"]
    OCR["OpenCR<br/>바퀴 · 팔 · IMU · 부저"]
    LDS["LDS-03 라이다"]
    RS["RealSense D435"]
  end

  SERV["모델 서버 (PC)<br/>llm_server · vlm_server · vla_server"]

  VIZ <--> PI
  CLI --> PI
  SCH --> CO
  PI --> CO
  CO --> LLM & VLM & VLA
  CO --> NAV & MV & EXP & NB
  LLM & VLM & VLA -. HTTP .-> SERV
  CTX --> LLM
  CTX --> VLM
  OM --> MAP
  VLM --> OM
  NAV --> MUX
  VLA --> MUX
  VLA --> CTRL
  MV --> CTRL
  CM --> CTRL
  CTRL --> OCR
  OCR --> EKF
  LDS --> CART
  EKF --> CART
  CART --> NAV
  RS --> VLM
  RS --> VLA
  OCR --> CTRL
```

---

## 2. 실기와 시뮬레이터 — 하드웨어만 바뀐다

```mermaid
flowchart LR
  subgraph REAL["실기 (srf_recycling_ws_real)"]
    R1["OpenCrSerial<br/>/dev/opencr"] 
    R2["LDS-03 (시리얼)"]
    R3["RealSense (librealsense)"]
  end
  subgraph SIM["시뮬레이터 (srf_recycling_ws_simulator)"]
    S0["월드: 24×14 m 선별장<br/>사람 · 지게차 · 컨베이어 · 물품"]
    S1["SimulatorOpenCr"]
    S2["SimulatorLds"]
    S3["SimulatorRealSense<br/>(렌더 RGB-D)"]
    S0 --> S1 & S2 & S3
  end
  I["OpenCrDevice · LdsDevice · RealSenseCamera<br/>공통 인터페이스"]
  E["Engine<br/>(노드 조립 · 같은 코드)"]
  R1 & R2 & R3 --> I
  S1 & S2 & S3 --> I
  I --> E
```

| | 실기 | 시뮬레이터 |
|---|---|---|
| 시간 | `SystemTimeSource` (실제 시계) | `SimulatedTimeSource` (월드 스텝이 민다 · 배속 가능) |
| 하드웨어 | 시리얼 OpenCR · LDS-03 · D435 | `simulator/hardwares/*` 가 월드 상태에서 같은 값을 만든다 |
| 물체 위치 | `grasp_detector` 가 D435 에서 찾는다 | 월드가 직접 낸다 (`sim_graspable`) |
| 연결 | peer 포트 9000 (웹 viz 가 접속) | 같은 포트 + Qt 진실 화면 |
| 시험 | — | 데이터 공장 (`dataset.cpp`) · 조교 (`vla_demos.cpp`) 로 학습 데이터도 만든다 |

---

## 3. 프레임워크 기본기 (srf)

엔진 노드는 모두 `srf::Node` 이고, 같은 `srf::Context` 를 공유한다. ROS 2 와 같은 개념을 ROS 없이 구현한 것이다 (`--ros2` 로 브리지도 가능).

| 개념 | 설명 |
|---|---|
| **Context** | 실행기(스레드 풀) · 토픽/서비스 레지스트리 · 타이머 · 파라미터 · 시간 원천 · peer 네트워크를 한 묶음으로 가진다 |
| **Topic** | 발행/구독. QoS: `DEFAULT` · `SENSOR_DATA`(최신만) · `LATCHED`(마지막 값을 새 구독자에게도) · `KEEP_ALL` |
| **Service** | 요청 → 응답 (짧은 호출). 예 `buzzer/melody`, `map_marker/upsert`, `prompt/cancel_goal` |
| **Action** | goal → feedback → result, cancel 가능한 긴 작업. 예 `llm/plan`, `vlm/step`, `vla/execute`, `coordinator/task`. 서버는 `workers` 수만큼 goal 을 동시에 실행 (기본 1) |
| **Timer** | 주기 콜백. 시뮬레이션 시간에서는 시간이 갱신되는 순간 그 스레드에서 판정한다 |
| **Parameter** | 노드마다 선언 (`max_steps`, `max_replans`, `parallel_tasks` …). 런타임 변경 가능 |
| **TF** | 좌표 변환 버퍼. `map → odom → base_footprint → base_link → …` |

### 시간과 배속

```mermaid
flowchart LR
  W["월드 스텝 (100 Hz)"] -->|"time.set(t)"| T["SimulatedTimeSource"]
  T -->|"리스너로 즉시"| TM["TimerManager<br/>(노드 타이머)"]
  T -->|"리스너로 즉시"| SM["SensorManager<br/>IMU 50 · 라이다 10 · 카메라 5 Hz"]
  T -->|"리스너로 즉시"| CM["ControlManager<br/>읽기/쓰기 50 Hz · 제어 훅 100 Hz"]
  SM --> TP["토픽 발행"]
  CM --> CTRLM["controller_manager.update"]
```

- 시뮬레이션에서는 **시간이 갱신될 때마다** 타이머·센서·제어가 그 시각에 맞춰 같은 스레드에서 돈다 (실제 시간으로 폴링하지 않는다). 그래서 배속과 상관없이 월드와 한 스텝씩 맞물린다.
- 배속의 상한은 계산 속도다. 시뮬레이터의 속도 governor 가 SLAM 스캔이 밀리면(`slam_lag`) 배속을 낮춘다.
- 센서·제어 매니저가 예전에는 1 ms 실제 시간 폴링이라 배속이 높으면(≈10× 이상) 샘플을 건너뛰어 위치 추정이 깨졌다.

---

## 4. 노드 목록

`EngineOptions` 의 `enable_*` 로 켜고 끈다. 괄호는 노드 이름(= 소스 위치).

### 4-1. 하드웨어 · 센서 · 제어

| 노드 | 하는 일 | 주요 입출력 |
|---|---|---|
| `SensorManager` | IMU(50 Hz) · 라이다(10 Hz) · 카메라(color 5 Hz, depth 2 Hz)를 각자 주기로 읽는다 | → `imu`, `scan`, `camera/color/image_raw`, `camera/depth/image_rect_raw` |
| `ControlManager` | 바퀴·팔 장치 읽기/쓰기(50 Hz) + 제어 훅(100 Hz) | → `controller_manager.update` |
| `controller_manager` | `joint_state_broadcaster` · `diff_drive_controller` · `joint_trajectory_controller`(MoveIt 용) · `arm_command_controller`(VLA 용, 평소 꺼짐) | `cmd_vel` → 바퀴 · `odom` · `joint_states` · `arm_joint_command` |
| `robot_status` | 배터리·팔 온도·진단, 팔 토크/정지/리셋, 부저 | 서비스 `arm/set_torque` · `arm/stop` · `arm/reset` · `buzzer/melody` |
| `robot_state_publisher` | URDF → TF (`engine/description`) | → `tf`, `tf_static` |

### 4-2. 상태 추정 · 지도

| 노드 | 하는 일 | 주요 입출력 |
|---|---|---|
| `ekf_filter_node` | 바퀴 속도(직진·회전) + IMU 자이로를 합쳐 `odom → base` (50 Hz) | `odom`, `imu` → `tf` |
| `cartographer_node` | 라이다 스캔 매칭으로 SLAM (`mapping`) 또는 위치 추정(`idle`) | `scan` → `map`, `map → odom` TF, `slam_status` |
| `map_server` · `map_saver` | 지도 파일(`artifacts/maps/`) 읽기·쓰기 | `map` |
| `map_marker` | **`markers.yaml` 을 쓰는 유일한 노드.** 마커·구역의 단일 소유자 | 서비스 `map_marker/upsert` · `remove` → `map_markers`(래치) |
| `map_catalog` | 지도 목록·전환·저장, 시작 위치 복원, 마지막 지도 기억 | `map_name`, 지도 서비스 |
| `object_marker` | VLM 이 본 물체·바구니·매트를 **움직이는 마커**(`kind=dynamic`, `owner=object_marker`)로 유지, 깊이로 확인해 틀리면 지운다 | `vlm/objects` → `map_marker` 서비스 |

### 4-3. 내비게이션 (Nav2 구현)

| 노드 | 하는 일 |
|---|---|
| `global_costmap` · `local_costmap` | 라이다 장애물 + 부풀림 (로봇 반경 0.22 m) |
| `planner_server` | NavFn · ThetaStar · Smac2D · SmacHybrid 플러그인 |
| `controller_server` | 경로 추종. 기본은 `RlNavController`(ONNX 정책, 없으면 MPPI/RPP 로 위임), 꺼지면 RegulatedPurePursuit. 출력 `cmd_vel_nav` |
| `behavior_server` | 후진·회전 등 복구 동작 (`cmd_vel_nav`) |
| `bt_navigator` | `NavigateToPose` action. 1 초마다 재계획, 막히면 복구 3번 |
| `explore` (frontier) | SLAM 지도의 프론티어를 따라 탐사 |
| `nav_behavior` | `nav/hide`(벽 뒤로) · `nav/approach`(앞 0.28 m 까지 접근) |

### 4-4. 팔 · 집기

| 노드 | 하는 일 |
|---|---|
| `move_group` · `moveit_planner` · `moveit_executor` | 팔 프리셋(home/stow)·궤적 계획과 `joint_trajectory_controller` 실행 |
| `pick_place` | 시뮬레이터의 graspable 물체를 MoveIt 으로 집고 내려놓는 보조 (`pick/command`, `pick/status`) |
| `grasp_detector` | **실기 전용.** D435 에서 집을 물체를 찾아 `sim_graspable`(odom 좌표)로 발행 |

### 4-5. AI 층

| 노드 | 하는 일 | 입출력 |
|---|---|---|
| `prompt_input` | 사람 말의 입구. 해석하지 않는다. 작업 목록·**실행 기록 `[Work, …]`** 을 보관 | 서비스 `prompt/submit` · `preview` · `cancel` · `cancel_goal` · `stop` · `history`, 토픽 `prompt/status` · `prompt/jobs` |
| `coordinator` | job 을 끝까지 해내는 지휘자 (모델이 아니다). 검증·이력·재시도·취소·재계획, **job 여러 개를 자원 기준으로 동시에** | action `coordinator/task` · `preview`, 서비스 `coordinator/stop`, 토픽 `coordinator/job` `[job,…]` · `coordinator/status` · `coordinator/vocabulary` |
| `llm` | 문장 → task 목록 | action `llm/plan` → Ollama 게이트웨이 (HTTP) |
| `vlm` | 영상 + 상태 → step / 보이는 물체 | action `vlm/step` · `vlm/detect`, 토픽 `vlm/objects` → SmolVLM2 서버 (HTTP) |
| `vla` | 영상 + 지시 → 바퀴·팔 행동 (4 Hz) | action `vla/execute`, 서비스 `vla/stop` → VLA 서버 (HTTP), `cmd_vel_vla` · `arm_joint_command` |
| `ai_context` | 하드웨어·TF·지도·마커·**하는 중인 job 들**·스케줄을 JSON 한 덩어리로 | → `robot_context` (LLM/VLM 프롬프트) |
| `scheduler` | 정해진 시각에 `coordinator/task` 로 문장을 보낸다 (cron · `@in 10m` 같은 일회성). coordinator 의 `schedule_*` task 가 `scheduler/<method>` 서비스로 등록·수정·삭제·조회한다 | 서비스 `scheduler/*`, 토픽 `scheduler/status`(래치) |

---

## 5. 이동 명령 체인과 안전

바퀴를 움직이려는 출처는 셋이고, **우선순위로 하나만 통과**한 뒤 부드럽게 만들고 충돌을 거른다.

```mermaid
flowchart LR
  N["Nav2 / behavior<br/>cmd_vel_nav<br/>우선순위 10"] --> M
  V["VLA (마지막 접근)<br/>cmd_vel_vla<br/>우선순위 50"] --> M
  T["수동 조종<br/>cmd_vel_teleop<br/>우선순위 100"] --> M
  M["twist_mux<br/>cmd_vel_mux"] --> S["velocity_smoother<br/>가속 0.5 m/s² · 속도 0.26 m/s<br/>cmd_vel_smoothed"]
  S --> C["collision_monitor<br/>라이다 앞 폴리곤 감속·정지"]
  C -->|"cmd_vel"| D["diff_drive_controller"]
  D --> O["OpenCR → 바퀴"]
  V -. "cmd_vel_vla 는 충돌 감시를 끈다<br/>(대신 vla 가 앞 0.10 m 에서 스스로 멈춤)" .-> C
```

- 각 입력은 `timeout`(0.3~0.5 s) 안에 새 명령이 없으면 무시된다 → 노드가 죽으면 바퀴가 선다.
- VLA 의 마지막 접근(집기·놓기·버튼)은 일부러 목표 가까이(≤0.06 m/s) 가므로 충돌 감시가 목표를 장애물로 보고 세우지 않게 `ignore_topics=[cmd_vel_vla]` 로 뺐다. 대신 `vla` 노드가 앞 라이다 0.10 m 안이면 전진을 멈춘다.
- **안전은 모델 밖에서**: 정지·관절 한계·속도·작업 영역·충돌·시간 제한은 엔진 노드가 소유한다. 모델 출력은 언제나 후보다.
- 비상 정지는 화면 버튼 `prompt/stop` → `coordinator/stop` (모든 job 취소 + 바퀴 0 + vla/pick/nav 정지).

### 팔 제어 — 두 경로

```mermaid
flowchart LR
  MV["MoveIt<br/>(프리셋 · 궤적)"] --> JT["joint_trajectory_controller"]
  VLA["VLA<br/>(4 Hz 관절 행동)"] --> AC["arm_command_controller<br/>(forward command)"]
  JT --> OCR["OpenCR → 팔"]
  AC --> OCR
  SW["controller_manager/switch_controller"] -. "둘 중 하나만 활성" .-> JT
  SW -.-> AC
```

coordinator 가 `switch_arm()` 으로 VLA 가 팔을 쥘 때는 `arm_command_controller`, MoveIt 일 때는 `joint_trajectory_controller` 로 바꾼다. **이동 중에는 팔을 움직이지 않는다** (팔이 라이다 앞을 가려 충돌 감시·Nav2 가 막힌다) — 그래서 병렬 판단에서 이동 task 는 팔도 쥔 것으로 본다 (§7).

---

## 6. 한 문장이 실행되는 흐름

```mermaid
sequenceDiagram
  autonumber
  participant U as 사람 / viz
  participant PI as prompt_input
  participant CO as coordinator
  participant L as llm
  participant V as vlm
  participant A as vla
  participant N as Nav2

  U->>PI: prompt/submit "캔 분리수거해"
  PI->>CO: coordinator/task goal
  CO->>L: llm/plan (문장 · 지난 job · robot_context)
  L-->>CO: tasks [sort can]
  Note over CO: 어휘 검사 → 쓸 자원 쥐기 (겹치는 job 은 취소)
  loop vision task 마다 (최대 60 step)
    CO->>V: vlm/step (task · 이력 · 영상)
    V-->>CO: steps → 첫 step 만
    alt navigate
      CO->>N: NavigateToPose
    else pick · place · press
      CO->>A: vla/execute (영상 · 깊이 · 상태 · 지시문)
    end
    CO-->>CO: 결과를 이력에 → 새 영상으로 다시 묻는다
  end
  CO-->>PI: done / failed / cancelled (+ 기록)
  PI-->>U: prompt/status · prompt/jobs
```

- 실패 처리는 모두 coordinator: 응답 없음 → 재시도 3번 · 어휘 밖 → 이유를 붙여 다시 묻기 · VLM 이 어휘 밖 → 규칙으로 대신 · 같은 step 3번 실패 → task 중단 · task 실패 → LLM 재계획(최대 2번). 모두 job 의 events 와 Work 기록에 남는다.
- 물체 3D 위치는 VLM bbox 가 아니라 **깊이 덩어리**의 중심이다. Nav2 는 대상 근처까지만 가고, 마지막 접근은 VLA 가 바퀴로 한다.

---

## 7. job 여럿을 동시에

서로 무관한 요청은 같이 한다 (분리수거 중에 "비프음으로 노래해"). 무관한지는 **쓰는 자원이 안 겹치는가** 로 정한다.

```mermaid
flowchart TB
  NEW["새 문장 → llm/plan 으로 task 목록"] --> RES["task 들이 쓸 자원<br/>base · arm · speaker · map"]
  RES --> Q{"하던 job 이 쥔 자원과 겹치나?"}
  Q -- "안 겹침" --> PAR["바로 쥐고 같이 한다 (병렬)"]
  Q -- "겹침" --> PRE["하던 job 을 취소(선점) → 놓을 때까지 기다림 → 새 job 시작"]
  PAR --> RUN["각자 따로 실행 · 따로 실패 · 따로 취소"]
  PRE --> RUN
```

| task | 쓰는 자원 |
|---|---|
| `sort` · `press` · `go_to` · `drive` · `dance` · `hide` · `approach` | `base` + `arm` (이동·VLA 는 팔 자세도 쥔다) |
| `explore` | `base` + `arm` + `map` |
| `remember_place` | `base` + `map` (지금 자리를 기억하므로 바퀴가 움직이면 안 된다) |
| `arm_preset` | `arm` |
| `buzzer` | `speaker` |
| `save_map` | `map` |
| `reply` · `schedule_*` | 없음 (물리 동작이 아니다) |
| `stop` · 모르는 이름 | 전부 (모두 멈춘다 · 안전한 쪽) |

- 표의 정본은 `engine/nodes/ai/vocabulary.cpp` 의 `resources()` 하나다 (어휘와 같은 파일).
- 한 번에 **최대 4개** job (`coordinator/task` 서버 워커 수). 넘으면 먼저 끝나는 것을 기다린다.
- 계획이 나오기 **전**(LLM 이 생각하는 동안)에는 하던 일이 계속된다. 즉시 정지는 `prompt/stop` 버튼이다.
- 취소: `prompt/cancel_goal`(goal_id 하나) · `prompt/cancel`(하던 것 전부) · `prompt/stop`(비상 정지).
- **job 안의 병렬**(한 문장의 task 여럿을 동시에)은 파라미터 `parallel_tasks` (기본 꺼짐). 자원이 안 겹쳐도 "넣고 나서 노래해" 처럼 순차를 뜻할 수 있어서, 어느 것이 동시인지 모델이 말해 주는 방법이 정해질 때까지 켜지 않았다.

### 실행 기록 — Work 계층

`coordinator/job` 은 `[job, …]` 배열이고 각 job 은 **Work** 의 재귀 구조(`work` 안에 다음 Work)로 기록된다. `work` 가 배열이면 병렬이다.

```text
[ job "캔 분리수거해"  (running)                      ← 요청 순서
    └ plan   계획 (LLM gemma3:4b)
       └ task  sort target=can
          └ step navigate work_mat_approach   ✓
             └ step pick category=can         ✗ (attempt 1)
                └ step pick category=can      ✓ (attempt 2)
  job "비프음으로 노래해" (done)                        ← 동시에 돈 두 번째
    └ plan → task buzzer melody=beep → step …
]
```

`prompt/history` 서비스가 이 배열을 요청 순서(오래된 것 → 최신)로 돌려주고, viz AI 탭은 job 마다 트리와 "이 작업만 취소" 버튼을 그린다. 자세한 스키마는 [ai-redesign §4-3](ai-redesign.md).

---

## 8. 지도와 마커의 소유권

```mermaid
flowchart LR
  subgraph owners["마커를 만드는 쪽"]
    H["사람 · viz"]
    CO["coordinator<br/>remember_place · save_map"]
    OM["object_marker<br/>(owner=object_marker)"]
    EX["explore<br/>(start 마커)"]
  end
  MM["map_marker<br/>markers.yaml 의 유일한 작성자"]
  H & CO & OM & EX -- "서비스 upsert / remove" --> MM
  MM --> PUB["map_markers (래치)"]
  PUB --> CO & VLA["vla"] & VLM["vlm"] & CTX["ai_context"] & NAVN["Nav2 목표"]
  MC["map_catalog<br/>지도 목록 · 전환 · 복원"] --> MM
```

- 마커 구분값: `kind=dynamic` 은 움직이거나 치워질 수 있는 것, `owner` 가 그 마커를 책임지는 노드다. 노드는 **자기 것만** 검증·삭제한다.
- 저장은 `.tmp` 에 쓰고 rename, 동시에 저장하지 않게 뮤텍스가 직렬화한다.
- `*_approach` 마커: 매트·바구니·패널 중심은 로봇이 들어갈 수 없어 앞 접근 자세를 따로 둔다 (`navigate` 는 `_approach` 가 있으면 그리로 간다).

---

## 9. 주기 한눈에

| 무엇 | 주기 |
|---|---|
| 월드 스텝 (시뮬레이터) | 100 Hz |
| 제어 훅 (`controller_manager.update`) | 100 Hz |
| 바퀴·팔 장치 읽기/쓰기 | 50 Hz |
| IMU · EKF | 50 Hz |
| 속도 평활기 | 100 Hz |
| Nav2 controller | 50 Hz |
| 라이다 | 10 Hz |
| 카메라 color / depth | 5 Hz / 2 Hz |
| VLA 행동 | 4 Hz (청크 8 스텝) |
| VLM 주기 관찰 | 5 초 (탐사 중 3 초) |
| 물체 마커 깊이 확인 | 2 Hz |

---

## 10. 폴더 지도

```text
engine/
├── engine.hpp · engine.cpp     Engine: 옵션 → 노드 조립 · start/stop
├── main.cpp                    실기 실행 파일 (장치 연결 · peer 포트 · ROS 2 브리지)
├── hardwares/                  장치 인터페이스 + 실기 구현 (opencr · lds03 · realsense)
├── sensors/  controls/         장치 → 논리 Sensor / Control 어댑터
├── description/                URDF · 메시 (turtlebot3 waffle + OpenMANIPULATOR-X)
├── ml/                         엔진 안의 ONNX 실행 보조
└── nodes/
    ├── ai/                     어휘 · 규칙 정책 · 자원 표 (vocabulary · step_policy)
    ├── ai_context/             robot_context 조립 · 프롬프트 글
    ├── prompt_input/           말의 입구 · 작업 목록 · 실행 기록
    ├── coordinator/            job 지휘 (coordinator · _steps · _tasks)
    ├── llm/ vlm/ vla/          모델 서버를 부르는 층
    ├── object_marker/          본 물체 → 지도 마커
    ├── pick_place/ grasp_detector/   집기 보조 (시뮬레이터 / 실기)
    ├── nav_behavior/           hide · approach
    ├── rl_nav/                 Nav2 controller 플러그인 (ONNX 정책)
    └── robot_status/           배터리·팔 온도·부저 서비스
```

공용 노드(Ekf · Cartographer · Nav2 · MoveIt · map · scheduler · twist_mux · velocity_smoother · collision_monitor)는 `../srf/engine/core/nodes/` 에 있고 이 워크스페이스와 `srf-default-ws` 가 같이 쓴다.
