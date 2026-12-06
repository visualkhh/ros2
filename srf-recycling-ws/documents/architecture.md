# 구조 — srf-recycling-ws

분리수거 로봇 (TurtleBot3 Waffle Pi + OpenMANIPULATOR-X) 의 코드 구조. 다이어그램은 Mermaid (GitHub·IDE 에서 그림으로 보인다).
플랜 (무엇을 왜) 은 [strategy-1v.md](strategy-1v.md), 이 문서는 **어디에 무엇이 있고 어떻게 이어지나**.

## 1. 저장소

| 디렉터리 | 하는 일 |
|---|---|
| `../srf` (별도 git) | 프레임워크: 노드·토픽·서비스·액션·TF·파라미터 (ROS 2 와 같은 모양), Nav2·MoveIt·SLAM·EKF·컨트롤러 관리자, 시뮬레이터 바탕 (World·Physics=MuJoCo) |
| `engine/` | 로봇 엔진 (실기와 시뮬레이터가 **같은 코드**): 하드웨어 드라이버 · 센서 · 제어 · 노드 (recycler 등) · `Engine` 조립 |
| `engine/nodes/recycler/` | 분리수거 미션 노드 — `recycler.*` (플랜) · `perception.*` (영상 → 3D) · `mission.*` (명령·태그·고르기 도움) |
| `simulator/` | 시뮬레이터 앱: 경기장 (`world/`), 로봇 물리 (`robot/`), 가짜 하드웨어 (`hardwares/` — 실기 드라이버와 같은 인터페이스), 창·패널, 시험·데이터 도구 (`tools/`) |
| `viz/web/` | 웹 viz (브라우저 :8080): 카메라·지도·분리수거 탭, RPC (`recycle/start`·`stop`) |
| `tools/detector.py` · `ml/detector/` | 검출기 서버 (HTTP :8768) 와 학습 (CenterNet 식 ONNX) |
| `tools/vla_server.py` · `ml/vla/` | VLA 서버 (HTTP :8765 `/act`) — 집기 직전 그리퍼 자리 제안 (노드가 검증해 쓰거나 버린다) |
| `data-maker/` | 실제 데이터 모으기·라벨링 (SAM, 방향 라벨) |
| `tests/` | 단위 시험 (`srf_recycling_ws_tests`) |
| `documents/` | 플랜 · 구조 |

## 2. 실행 구성 (프로세스)

```mermaid
flowchart LR
  subgraph SIM["시뮬레이터 프로세스 (srf_recycling_ws_simulator)"]
    W["RecyclingWorld<br/>MuJoCo 물리 · 진실값 [truth]"]
    R["WafflePiArm<br/>바퀴·팔·그리퍼 모터"]
    FH["가짜 하드웨어<br/>SimulatorOpenCr · SimulatorLds<br/>SimulatorRealSense · SimulatorPiCamera"]
    E1["Engine<br/>(실기와 같은 코드)"]
    W --- R --- FH --> E1
  end
  subgraph ROBOT["실기 (Raspberry Pi)"]
    RH["실 하드웨어 드라이버<br/>OpenCrSerial · LDS-03 · RealSenseDevice · RpicamCamera"]
    E2["Engine"]
    RH --> E2
  end
  DET["검출기 서버<br/>tools/detector.py :8768<br/>(ONNX · AprilTag)"]
  VLA["VLA 서버<br/>tools/vla_server.py :8765<br/>(집기 자리 제안)"]
  VIZ["viz web 게이트웨이 :8080<br/>(브라우저)"]
  TRIAL["시험 도구<br/>recycle_trial.py · trial_report.py"]
  E1 -- "HTTP POST 영상 → 검출 JSON" --> DET
  E2 -- HTTP --> DET
  E1 -- "HTTP POST 관측 → 행동 8 스텝" --> VLA
  VIZ <-- "srf.net :9000<br/>토픽·RPC" --> E1
  TRIAL -- "srf CLI (service·topic) · viz RPC" --> E1
```

- **같은 Engine**: 시뮬레이터는 실기 드라이버와 같은 인터페이스의 가짜 하드웨어를 꽂아 엔진을 그대로 돌린다 → 시뮬레이터에서 된 것이 실기로 간다.
- 시뮬레이터 배속 (`--speed`) 을 올려도 결과가 같게 recycler 는 **멈춘 뒤 찍힌 영상만** 판단한다 (폐루프). 검출기 응답 기다림은 벽시계.

## 3. 엔진 안: 노드와 토픽

```mermaid
flowchart TB
  subgraph HW["하드웨어 → 센서"]
    OC["OpenCrControl<br/>(바퀴·팔·그리퍼·IMU)"]
    LDS["Lds03Sensor → scan"]
    RS["RealSenseSensor → camera/color · depth"]
    PI["PiCameraSensor → pi_camera/image"]
  end
  CM["ControllerManager<br/>diff_drive · joint_trajectory · arm_command · joint_state_broadcaster"]
  EKF["Ekf → odom"]
  SLAM["Cartographer (위치 맞추기) → map→odom"]
  MS["MapServer → map"]
  subgraph NAV["Nav2 (srf)"]
    GC["global_costmap<br/>(지도 벽 · footprint)"]
    LC["local_costmap<br/>(scan_localcostmap · footprint)"]
    PS["PlannerServer"]
    CS["ControllerServer (RPP)"]
    BS["BehaviorServer (spin·backup)"]
    BT["BtNavigator<br/>navigate_to_pose"]
  end
  MG["MoveGroup (MoveIt)<br/>팔 자세 목표 → 궤적"]
  REC["Recycler<br/>action recycle"]
  MUX["TwistMux<br/>teleop 100 · recycle 50 · navigation 10"]
  SM["VelocitySmoother"]
  COL["CollisionMonitor<br/>(recycle 토픽은 무시)"]
  RSP["RobotStatePublisher → TF"]

  OC -- joint_states --> RSP
  OC --> CM
  OC -- imu · 바퀴 --> EKF
  SOF["ScanObjectFilter<br/>scan → scan_localcostmap<br/>(기억한 박스·물품 둘레를 지움)"]
  LDS --> SLAM & REC & SOF
  SOF --> LC
  REC -- "map_marker/upsert (휘발성 · owner=recycler)" --> MM["MapMarker → map_markers"] --> SOF
  MS --> GC
  RS --> REC
  PI --> REC
  BT --> PS --> GC
  BT --> CS --> LC
  BT --> BS
  CS -- cmd_vel_nav --> MUX
  REC -- "navigate_to_pose (액션)" --> BT
  REC -- "move_group (액션)" --> MG --> CM
  REC -- "arm_joint_command (lock on 고개)" --> CM
  REC -- cmd_vel_recycle --> MUX
  MUX --> SM --> COL -- cmd_vel --> CM --> OC
  REC -- "recycle/status · recycle/seen" --> VIZOUT(["viz"])
```

- recycler 는 **가까운 움직임** (lock on 접근·회수통 다가가기·박스 밀기 자리 잡기) 을 `cmd_vel_recycle` 로 직접 내고 (우선 50), **먼 길**은 Nav2 액션에 맡긴다.
- 팔: 큰 동작 (집기·넣기·밀기) 은 MoveIt (`move_group`), 고개 (lock on 중 joint1·joint4) 는 `arm_command_controller` 에 바로.

## 4. 클래스

### 4.1 Engine 조립과 하드웨어 인터페이스

```mermaid
classDiagram
  direction LR
  class Engine {
    +Engine(context, opencr, lds, options, camera, pi_camera)
    -OpenCrControl control_
    -Lds03Sensor lds_sensor_
    -RealSenseSensor camera_sensor_
    -PiCameraSensor pi_camera_sensor_
    -Recycler recycler_
    -MoveGroup move_group_
    -Costmap2DROS global_costmap_
    -Costmap2DROS local_costmap_
    -PlannerServer planner_
    -ControllerServer controller_
    -BehaviorServer behavior_
    -BtNavigator bt_navigator_
    -TwistMux mux_
    -VelocitySmoother smoother_
    -CollisionMonitor collision_
  }
  class Hardware
  <<srf>> Hardware
  class OpenCrDevice
  <<interface>> OpenCrDevice
  class LdsDevice
  <<interface>> LdsDevice
  class RealSenseCamera
  <<interface>> RealSenseCamera
  class PiCamera
  <<interface>> PiCamera
  Hardware <|-- OpenCrDevice
  Hardware <|-- LdsDevice
  Hardware <|-- RealSenseCamera
  Hardware <|-- PiCamera
  OpenCrDevice <|-- OpenCrSerial : 실기
  OpenCrDevice <|-- SimulatorOpenCr : 시뮬레이터
  LdsDevice <|-- SimulatorLds : 시뮬레이터
  RealSenseCamera <|-- RealSenseDevice : 실기
  RealSenseCamera <|-- SimulatorRealSense : 시뮬레이터
  PiCamera <|-- RpicamCamera : 실기
  PiCamera <|-- SimulatorPiCamera : 시뮬레이터
  Engine o-- OpenCrDevice
  Engine o-- LdsDevice
  Engine o-- RealSenseCamera
  Engine o-- PiCamera
  Engine *-- Recycler
```

### 4.2 Recycler (분리수거 미션)

```mermaid
classDiagram
  direction TB
  class Node
  <<srf>> Node
  class Recycler {
    -category_ : 명령 (can·pet·paper·all)
    -kind_ : 지금 다루는 물체 종류
    -memory_ : vector~Memory~  물체 기억 (odom)
    -known_bins_ : 종류 → 회수통 자리
    -confirmed_bins_ : 앞에서 태그를 읽은 종류
    -boxes_ : 박스 앞면 자리
    -skipped_ : 넘긴 물체
    +run(goal) 미션
    -find() 찾기 (기억 → Pi 한 장 → 손목 둘러보기 → 안 둘러본 자리)
    -choose() 고르기 (넘긴 것·회수통 안·박스 오인·몸 위 빼기)
    -approach() lock on 접근 (safe_twist 몸 예측)
    -approach_item() 막히면 박스 밀기·비켜 가기
    -align_item() 정렬 (nudge_item → reposition_along_axis)
    -pick_item() 집기 (서 있으면 refine_with_pi, vla_suggest 제안 검증)
    -vla_suggest() VLA 서버 → 팔 관절 → 정기구학 손끝
    -pick_from_deck() 상판에 떨어진 것
    -verify_pick() 확인 (그리퍼 폭·전류 → 다시 보기)
    -deliver() 회수통 (staging_pose · find_bin · approach_bin · 넣기)
    -navigate_to() Nav2 + 막히면 박스 밀기·틈 내기
    -look() 손목 영상 → 검출 → 3D → remember
    -look_pi() Pi 영상 → 검출 → 바닥점 → remember
    -remember() recall() forget() visit() 기억
    -blocking_box() 막은 라이다 점 = 박스? (겹쳐 보기·기억)
    -push_box() 팔로 옆으로 밀기
    -still_holding() 쥐고 있나 (폭·전류)
  }
  class Look {
    frame : Frame
    seen : Seen
    pi : bool
  }
  class Frame {
    color · depth : Image
    base_from_camera · base_from_depth : Transform
    gripper_z
  }
  class Seen {
    objects : vector~Detection~
    tags : vector~Tag~
  }
  class Detection {
    category · label
    bbox (0~1000)
    base : base_link 3D
    size · axis_yaw · elongation
    image_angle_deg
  }
  class Memory {
    category · label
    at : odom
    seen · misses
  }
  class perception {
    <<functions>>
    detect_request() parse_detect_reply()
    locate_shape() locate_point() floor_point()
    project() metric_size()
  }
  Node <|-- Recycler
  Recycler ..> Look : 만든다
  Look *-- Frame
  Look *-- Seen
  Seen *-- Detection
  Recycler *-- Memory
  Recycler ..> perception : 쓴다
```

### 4.3 시뮬레이터

```mermaid
classDiagram
  direction LR
  class World {
    <<srf>>
    +step(dt) : tick → physics → sync → after_step
    +enable_physics()
    +ray_distance()
  }
  class WorldObject {
    <<srf>>
    +tick(time, dt)
    +sync(physics)
    body · pose · orientation
  }
  class Physics {
    <<srf MuJoCo>>
    +compile() 몸을 더하고 빼면 다시 (관절 이름으로 상태 옮김)
    +step(dt)
    +place(body, pose)
    +ray(from, dir, groups)
  }
  class SimulatorRobot
  <<srf>> SimulatorRobot
  class RecyclingWorld {
    +randomize(SceneConfig) 물품·박스 놓기 (로봇 둘레 피함)
    +truth_json() 진실값
    +after_step() 감점 (몸 ↔ 박스·벽 접촉)
    layout_ : RecyclingLayout
  }
  class RecyclableItem {
    category · variant · state (floor·held·bin·on_robot)
    +add_body() 부품 convex hull · 실제 질량
  }
  class WafflePiArm {
    +attach_physics() URDF → MuJoCo 몸·모터
    +tick() 모터 명령
    +sync() 관절·전류·쥔 물체 (두 손가락 접촉)
  }
  class RecyclingLayout {
    walls · pillars · bins · tags
    robot_start · work_area
  }
  World <|-- RecyclingWorld
  WorldObject <|-- SimulatorRobot
  SimulatorRobot <|-- WafflePiArm
  WorldObject <|-- RecyclableItem
  World *-- WorldObject
  World *-- Physics
  RecyclingWorld *-- RecyclingLayout
```

## 5. 시퀀스

### 5.1 미션 전체 ("분리수거해")

```mermaid
sequenceDiagram
  autonumber
  actor U as 사용자 (viz)
  participant V as viz web
  participant R as Recycler
  participant D as 검출기 서버
  participant N as Nav2
  participant M as MoveIt
  U->>V: "분리수거해" 버튼
  V->>R: recycle 액션 goal (text)
  R->>R: category_of_command → all, 출발 자리 기억
  loop 남은 물체가 있는 동안
    R->>R: find — 기억한 물체 먼저
    alt 기억 없음
      R->>D: Pi 한 장 · 손목 영상 (멈춘 뒤 찍은 것)
      D-->>R: 물체·회수통·박스·태그 bbox
      R->>R: 3D · remember · choose
    end
    R->>R: approach (lock on, 한 걸음씩, 몸 예측 충돌)
    R->>R: align (nudge / Nav2 축 위)
    R->>M: pick (위 → 내려가 → 쥐기 → 들기)
    R->>R: verify (그리퍼 폭·전류 → 다시 보기)
    R->>N: deliver: 회수통 앞 대기 자리
    R->>D: Pi 로 회수통·태그
    R->>M: 넣기 (높이 들고 → 내밀어 연다)
  end
  R->>N: 출발 자리로 (3번까지)
  R-->>V: recycle/status done · 넣은 수
```

### 5.2 한 장 보기 (`look`, 손목)

```mermaid
sequenceDiagram
  participant R as Recycler
  participant C as 카메라 토픽
  participant T as TF
  participant D as 검출기 서버
  R->>C: 지금 이후 찍힌 color·depth 기다림 (벽시계 3 s)
  C-->>R: 영상 (header.stamp)
  R->>T: 그 영상 시각의 base_link←카메라·depth·그리퍼 끝
  R->>D: POST /detect (JPEG)
  D-->>R: [{category,label,bbox,angle}] · tags
  loop 검출마다
    R->>R: 깊이 덩어리 (locate_shape) + 상자 가운데 시선 ∩ 중심 높이 평면 → base 3D
    R->>R: 화면 긴 축 → 바닥 축 (floor_point 두 점)
  end
  R->>R: 쥐고 있으면 그리퍼 둘레 검출 버림
  R->>R: remember (물체·회수통 태그·박스 기억, 보일 자리인데 없으면 misses)
```

### 5.3 가는 길 막힘 (`navigate_to`, 가고 싶은 곳이 먼저)

```mermaid
sequenceDiagram
  participant R as Recycler
  participant N as Nav2 (BT·Controller)
  participant L as 라이다
  participant P as Pi 카메라 + 검출기
  R->>N: navigate_to_pose (x, y, yaw)
  loop 0.05 s 마다
    R->>L: front_clearance
    alt 앞이 막힌 채 2 s 거의 안 움직임
      R->>N: cancel
      R->>P: look_pi
      R->>R: blocking_box: 막은 점을 영상에 비춰 박스 상자 안? 또는 기억한 박스 25 cm 안?
      alt 박스
        R->>R: push_box (0.19 m 까지 붙고 팔로 옆으로 쓸기, 쥐고 있으면 쥔 채)
        R->>N: 같은 곳으로 다시
      else 박스 아님
        R-->>R: 실패 → 부른 쪽이 되돌아가거나 다른 길
      end
    else 목표 25 cm 앞에서 2 s 서 있음 (마지막 방향 돌기가 막힘)
      R->>N: cancel → 도착으로 본다
    end
  end
  opt Nav2 실패 (구석)
    R->>R: 앞뒤 넓은 쪽으로 15 cm → 한 번 더
  end
```

### 5.4 회수통에 넣기 (`deliver`)

```mermaid
sequenceDiagram
  participant R as Recycler
  participant N as Nav2
  participant P as Pi 카메라 + 검출기
  participant M as MoveIt
  R->>R: still_holding? (걸음마다)
  alt 이 종류 회수통 자리를 안다
    R->>N: staging_pose (앞면 0.45 m, 입구 쪽) 로
  end
  R->>P: find_bin (몸을 Pi 화각씩 돌림: 이름표·태그 맞는 통 먼저)
  R->>P: approach_bin (앞면 아래 끝 → 바닥점, 0.17 m 까지, 막히면 밀기·비켜 가기)
  P-->>R: 태그 (해독 또는 검출기 tag/3x, 못 읽으면 이름표)
  alt 종류가 다르다
    R->>R: 틀린 통 기억 → 물러나 다른 통
  else 맞다
    R->>R: 정면 라이다로 앞면 다시 재고 0.17 m 까지 붙기
    R->>M: 몸 가까이 높이 → 앞면 7 cm 안·높이 28 cm → 연다
    R->>R: 넣은 자리 기억 (그 안 물체는 대상에서 뺀다)
  end
```

## 6. 미션 단계 (viz 분리수거 탭의 '단계')

```mermaid
stateDiagram-v2
  [*] --> search
  search --> found : 고름 (기억·Pi·손목)
  search --> return : 다 둘러봐도 없음
  found --> approach : lock on
  approach --> push_box : 막힘 = 박스
  push_box --> approach
  approach --> align
  align --> approach : 밀어 돌림 · 축 위로 돌아가 섬
  align --> pick
  pick --> verify
  verify --> retry : 빈손 · 아직 바닥에
  retry --> approach : 3번까지
  retry --> search : 넘긴다
  verify --> picked
  picked --> bin_search
  bin_search --> bin_stage : 아는 통 / 멀다
  bin_stage --> bin_approach
  bin_search --> bin_approach
  bin_approach --> wrong_bin : 태그가 다른 종류
  wrong_bin --> bin_search
  bin_approach --> place
  bin_search --> dropped : 그리퍼가 빔
  bin_approach --> dropped
  dropped --> search
  place --> placed
  placed --> search
  return --> [*]
```

## 7. 시험 흐름

```mermaid
flowchart LR
  A["SIM_DEBUG_GRASP=1<br/>run-simulator-vizweb.sh --speed 30"] --> B["recycle_trial.py mission<br/>--seed --items --obstacles --categories all --log-dir"]
  B -->|"recycling/reset<br/>recycle/start"| S["시뮬레이터 + 엔진"]
  S -->|"recycle/status · recycling/truth"| B
  B --> L["로그 (미션마다)<br/>recycler 로그 + [truth]"]
  L --> T["trial_report.py<br/>종류·자세별 실제 집기 성공률 · 자리 오차 · 찾기 효율"]
  B --> RES["넣음 n/3 · 복귀 거리 · 감점"]
```
