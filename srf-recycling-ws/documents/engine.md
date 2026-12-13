# 엔진 (engine/) — 빌드 · 실행 · 노드 구성

[문서 목차](README.md) · 미션 흐름은 [mission.md](mission.md) · 장비 설정은 [setup.md](setup.md) · 주소는 [network.md](network.md).

엔진은 **로봇 한 대를 움직이는 노드 전부를 한 프로세스 안에 조립**하는 C++ 코드다 (`engine/engine.cpp` 의 `Engine` 클래스).
목표는 "시뮬레이터에서 돈 코드가 그대로 실기에서 돈다" 이다. 그래서 실기 실행 파일(`srf_recycling_ws_real`)과 시뮬레이터(`srf_recycling_ws_simulator`)가 **같은 `Engine`** 을 쓰고, 바뀌는 것은 넣어 주는 장치(OpenCR · 라이다 · 카메라) 구현뿐이다.
노드 · 토픽 · 서비스 · 액션은 자체 로봇 프레임워크 SRF(`../srf`, ROS 2 와 같은 개념을 ROS 없이 구현)의 것을 쓴다.

---

## 1. 한눈에

```mermaid
flowchart TB
  subgraph HW["장치 (실기 ↔ 시뮬레이터 교체)"]
    OCR["OpenCR<br/>바퀴 · 팔 · IMU · 부저"]
    LDS["LDS-03 라이다"]
    RS["손목 RealSense D435"]
  end
  subgraph IO["Sensor / Control 층"]
    SM["SensorManager<br/>imu · scan · camera"]
    CM["ControlManager + controller_manager"]
  end
  subgraph EST["위치 · 지도"]
    EKF["ekf_filter_node"]
    CART["cartographer_node"]
    MAP["map_server · map_saver · map_marker · map_catalog"]
  end
  subgraph NAV["주행 (Nav2 구현)"]
    N2["costmap · planner · controller · behavior · bt_navigator · explore"]
    NC["nav_cell_planner"]
  end
  subgraph ARM["팔"]
    MV["moveit_planner · moveit_executor · move_group"]
    SV["arm_servo"]
    JM["joint_state_mux"]
  end
  subgraph APP["분리수거"]
    MM["mission_manager"]
    OD["object_detector"]
    VP["vla_pilot"]
  end
  SAFE["twist_mux → velocity_smoother → collision_monitor"]
  SRV["검출기 서버 · VLA 서버 (HTTP, 별도 프로세스)"]
  VIZ["viz (브라우저) — peer 9000"]

  OCR & LDS & RS --> SM
  CM <--> OCR
  SM --> EKF & CART & OD & VP & MM
  EKF --> CART --> MAP
  MM --> NC --> N2 --> SAFE --> CM
  MM --> MV --> JM --> CM
  MM --> SV --> JM
  MM --> VP
  OD & VP -. HTTP .-> SRV
  VIZ <--> MM
```

---

## 2. 빌드

빌드 입구는 `build.sh` 하나다. 경로는 `paths.sh` 가 정한다 — 맥은 `build-mac/` (`../srf/build-mac`), 리눅스(Pi · PC)는 `build/` (`../srf/build`). 맥 빌드 폴더를 따로 둔 까닭은 저장소의 `build/` 가 리눅스(도커) CMake 캐시일 수 있어서다.

| 명령 | 만드는 것 | 어디서 |
|---|---|---|
| `./build.sh` | Pi: 로봇 + `srf` 명령 · PC/맥: 로봇 + `srf` 명령 + 시뮬레이터 + viz-web | 모두 |
| `./build.sh robot` | `srf_recycling_ws_real` (실기 엔진) | 모두 |
| `./build.sh data-engine` | `robot` 과 같다 — 데이터 수집은 같은 바이너리를 `--profile data-maker` 로 쓴다 | 모두 |
| `./build.sh simulator` | `srf_recycling_ws_simulator` · `_snapshot` · `_dataset` · `_vla_demos` · `_data_maker` | PC · 맥 (Qt6 필요) |
| `./build.sh tests` | `srf_core_tests` · `srf_simulator_tests` · `srf_bag_tests` · `srf_recycling_ws_tests` | 모두 |
| `./build.sh viz-web` | `srf_recycling_ws_viz_web` | PC · 맥 |
| `./build.sh tools` | `srf` 명령 (`srf bag` · `srf topic`) | 모두 |

- 환경 변수: `SRF_RECYCLING_WS_JOBS` (병렬 수, Pi 기본 2), `SRF_RECYCLING_WS_PULL=1` (빌드 전 `git pull --ff-only`), `SRF_RECYCLING_WS_REALSENSE_ROOT` (librealsense2 설치 위치).
- CMake 4.x 면 `build.sh` 가 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` 를 붙인다 (오래된 의존성의 `cmake_minimum_required` 가 막히지 않게).
- `CMakeLists.txt` 는 `../srf/engine` 을 하위 프로젝트로 넣어 `srf::core` 를 만든다. **RealSense** 는 librealsense2 와 libjpeg 를 둘 다 찾았을 때만 들어간다 (`SRF_RECYCLING_WS_HAS_REALSENSE`). 없으면 카메라 없이 빌드되고 실행 때 카메라가 꺼진다 (`engine/run.cpp:364`).
- **ROS 2 브리지**는 선택이다: `-DSRF_RECYCLING_WS_WITH_ROS2=ON` 으로 빌드해야 `--ros2` 가 동작한다.
- 바이너리에는 기본 경로가 박힌다 (`CMakeLists.txt` 의 `target_compile_definitions`): URDF · SRDF · `artifacts/maps` · `artifacts/configs/policy/mission` · `artifacts/configs` · `artifacts/models`.
- 시뮬레이터 · 데이터 도구 타깃은 리눅스 ARM(Pi)에서는 만들지 않는다.

### Pi 로 크로스 빌드 · 배포 (`tools/cross/`)

Pi(`pak`, Ubuntu 26.04 arm64)에서 직접 빌드하면 느려서, PC(x86)에서 도커로 크로스 컴파일해 바이너리만 올린다.

| 스크립트 | 하는 일 |
|---|---|
| `tools/cross/build-pi.sh` | 도커 이미지(`Dockerfile`, Ubuntu 26.04 + aarch64 툴체인 `aarch64.cmake`) 안에서 `./build.sh robot && ./build.sh tools` → `build-aarch64/srf_recycling_ws_real.stripped`. librealsense2 는 Pi 의 `/usr/local`(소스 빌드)에서 처음 한 번 `~/.cache/srf-cross/pi` 로 가져온다 |
| `tools/cross/deploy-pi.sh` | 바이너리 · `srf` · `engine/description` · `artifacts/maps`(이미 있으면 안 덮음) · `artifacts/configs`(Pi 쪽이 더 새 파일이면 안 덮음) 와 `run.sh` 를 `PI_HOST:PI_ROOT/srf-recycling-ws/` 에 놓는다 |
| `tools/cross/ship-pak.sh [ref]` | 커밋된 코드(`origin/main` 기본)를 따로 체크아웃 → 크로스 빌드 → 배포 → Pi 엔진을 다시 켜고 로그에 `ObjectDetector: ready` 가 뜨는지 확인 |

- 기본값: `PI_HOST=pak`, `PI_ROOT=/home/pak/srf-robot`. 소스를 컨테이너 안 `PI_ROOT` 경로에 붙여 빌드하므로, 바이너리에 박힌 기본 경로가 Pi 에서도 맞는다.
- Pi 의 `run.sh` 는 `SRF_RECYCLING_WS_DETECT_URL` (기본 `http://pa200.local:8768/detect`), `SRF_RECYCLING_WS_POLICY_DIR` · `SRF_RECYCLING_WS_CONFIG_DIR` · `SRF_RECYCLING_WS_CALIBRATION_DIR` 를 정하고 `./build/srf_recycling_ws_real "$@"` 를 실행한다.

---

## 3. 실행

### 실기 — `srf_recycling_ws_real`

`engine/main.cpp` → `run_engine(argc, argv, "full")` (`engine/run.cpp`). 순서:

1. 인자 · 환경 변수를 읽는다 (인자 > 환경 변수 > 기본값).
2. `srf::Context` 를 만든다: 실행 스레드 10개, 실제 시계(`SystemTimeSource`), peer 네트워크 `0.0.0.0:9000`.
3. (선택) `--record` 녹화기와 `--ros2` 브리지를 **노드보다 먼저** 켠다 — 생성 중 latched 토픽(`map` · `tf_static`)도 담으려고.
4. 장치를 만든다: `OpenCrSerial` · `Lds03Device` · `RealSenseDevice`.
5. `Engine` 을 만들고 `start()` → Ctrl+C(SIGINT/SIGTERM)까지 10 ms 마다 `log_status()` (5 초마다 SLAM · EKF 상태 출력).

| 인자 | 환경 변수 | 기본 | 뜻 |
|---|---|---|---|
| `--opencr PORT` | `OPENCR_PORT` | `/dev/opencr` | OpenCR 시리얼 |
| `--lidar PORT` | `LIDAR_PORT` | `/dev/tb3_lidar`, 없으면 `/dev/ttyUSB0` | LDS-03 시리얼 |
| `--port N` | `SRF_RECYCLING_WS_SERVER_PORT` | 9000 | viz 가 붙는 peer 포트 (0 = 끔) |
| `--maps DIR` | `SRF_RECYCLING_WS_MAPS_DIR` | `artifacts/maps` | 지도 폴더 |
| `--map NAME` | — | 마지막 지도 (`maps/map.json`) | 켤 때 쓸 지도 |
| `--slam` | — | 끔 (`idle`) | cartographer 를 `mapping` 으로 |
| `--no-lidar` · `--no-camera` | `SRF_RECYCLING_WS_CAMERA=0` | 켬 | 장치 끄기 |
| `--profile full\|data-maker` | `SRF_RECYCLING_WS_PROFILE` | `full` | 노드 조합 (아래) |
| `--disable` · `--enable` 이름,… | `SRF_RECYCLING_WS_DISABLE` · `_ENABLE` | — | `lidar camera slam map nav2 collision moveit arm status resource_monitor robot_state_publisher` 중 끄고 켜기 (enable 이 나중) |
| `--scan-topic` · `--imu-topic` | `SRF_RECYCLING_WS_SCAN_TOPIC` · `_IMU_TOPIC` | `scan` · `imu` | 센서 토픽 이름 |
| `--scan-rate` · `--imu-rate` | — | 10 · 50 Hz | 센서 읽는 주기 |
| `--camera-width/height` | — | 640×360 | D435 depth 스트림 |
| `--camera-color-width/height` | — | 640×360 | D435 color 스트림 (검출기 입력, 16:9) |
| `--camera-fps` | — | 30 | 두 스트림 공통 |
| `--camera-rate` · `--camera-depth-rate` | `SRF_RECYCLING_WS_CAMERA_RATE` · `_DEPTH_RATE` | 60 · 30 Hz | 새 프레임 확인 주기 · depth 발행 상한 |
| `--camera-quality` · `--camera-color-decimation` · `--camera-depth-decimation` | — | 70 · 1 · 1 | JPEG 품질 · 축소 배율 |
| `--camera-serial` | `SRF_RECYCLING_WS_CAMERA_SERIAL` | 첫 장치 | D435 가 여러 대일 때 |
| `--executor-threads N` | `SRF_RECYCLING_WS_EXECUTOR_THREADS` | 10 | 0~64 |
| `--token T` | `SRF_RECYCLING_WS_TOKEN` | 없음 | 같은 토큰의 peer 만 붙는다 |
| `--no-announce` | `SRF_RECYCLING_WS_ANNOUNCE=0` | 알림 | UDP 9099 로 위치를 알리지 않는다 (`srf discover` 에 안 보임) |
| `--record PATH` | — | — | 모든 토픽을 MCAP 으로 녹화 (`srf bag info/play`) |
| `--ros2` · `--ros2-namespace NS` | `SRF_RECYCLING_WS_ROS2` · `_ROS2_NAMESPACE` | 끔 | ROS 2 브리지 (ROS `/cmd_vel` 은 `cmd_vel_teleop` 으로 들어온다) |
| — | `SRF_RECYCLING_WS_DETECT_URL` | `http://127.0.0.1:8768/detect` | 검출기 서버 주소 |
| — | `SRF_RECYCLING_WS_CONFIG_DIR` · `_CALIBRATION_DIR` · `_POLICY_DIR` | 빌드 때 박힌 `artifacts/configs…` | 설정 파일 위치 |

- peer 네트워크: viz 텔레옵은 `cmd_vel` 로 보내지만 로봇은 `cmd_vel_teleop` 으로 받는다 (`receive_remap`). 느린 Wi-Fi 에서 카메라 큰 프레임이 명령을 막지 않게 32 KiB 넘는 메시지는 조각내고 송신 버퍼를 128 KiB 로 둔다 (`engine/run.cpp:281-287`).
- 실기는 켤 때 **마지막 지도와 위치**를 이어 받는다 (`map_restore = map_and_pose`, 파일 `artifacts/maps/map.json`). `--slam` 이면 이어 받지 않는다.
- 정지: Pi 에서 `./stop.sh` — `build/srf_recycling_ws_real`(과 `_data_engine`)에 SIGINT, 5 초 안에 안 끝나면 SIGKILL.

### data-maker 프로필

학습 데이터 수집용 최소 조합이다. `--profile data-maker` 를 주면 라이다 · SLAM · 지도 · Nav2 · 충돌 감시 · MoveIt · 자원 감시를 끄고 바퀴 · 팔 · 카메라 · 로봇 상태 · TF 만 남긴다 (`engine/run.cpp:395-409`). `data-maker/engines/engine-pi/main.cpp` 는 같은 함수를 기본 프로필 `data-maker` 로 부르는 실행 파일(`srf_recycling_ws_data_engine`)이다.

### 시뮬레이터 — `srf_recycling_ws_simulator`

`./run-simulator.sh` (먼저 `./build.sh simulator`). `simulator/main.cpp` 가 시뮬레이터 장치(`SimulatorOpenCr` · `SimulatorLds` · `SimulatorRealSense`)를 만들어 **같은 `Engine`** 에 넣는다. 엔진 쪽에서 실기와 다른 점만:

| | 실기 (`engine/run.cpp`) | 시뮬레이터 (`simulator/main.cpp:236, 275-319`) |
|---|---|---|
| 시계 | `SystemTimeSource` | `SimulatedTimeSource` (월드 스텝이 시간을 민다 · 배속) |
| 지도 복원 | `map_and_pose` (지도 + 위치) | `map` (위치는 출발 마커), 기본 지도 `recycling_facility` |
| 설정 파일 | `real_*` | `sim_*` (그리퍼 마스크 · 검출 거르기 · VLA offset) |
| 검출 | 그대로 | 실기에 맞추려고 검출 답을 0.55 s 늦추고 물품 30 % 버림 · 8 % 다른 물품으로 (`--no-noise` 면 끔) |

---

## 4. 장치 → Sensor / Control 층

장치 클래스는 **물리 연결만** 맡고, 토픽 발행은 Sensor 층, 명령 쓰기는 Control 층이 맡는다. 그래야 장치 구현만 갈아 끼워 실기 ↔ 시뮬레이터를 바꿀 수 있다.

| 인터페이스 (`engine/hardwares/`) | 실기 구현 | 논리 층 | 하는 일 |
|---|---|---|---|
| `OpenCrDevice` (`opencr/opencr_device.hpp`) | `OpenCrSerial` (`opencr/opencr_serial.cpp`) | `OpenCrControl` (`controls/opencr/`) · `OpenCrImu` (`sensors/opencr/`) · `robot_status` | 바퀴 속도 · 팔 위치 명령, 바퀴 · 팔 상태, IMU, 부저 |
| `LdsDevice` (`lds03/lds_device.hpp`) | `Lds03Device` (`lds03/lds03_device.cpp`) | `Lds03Sensor` (`sensors/lds03/`) | 360 빔 `LaserScan` |
| `RealSenseCamera` (`realsense/realsense_camera.hpp`) | `RealSenseDevice` (`realsense/realsense_device.cpp`) | `RealSenseSensor` (`sensors/realsense/`) | color(JPEG) · depth(16UC1 mm) |

### OpenCR (`OpenCrSerial`)

- USB 시리얼 115200, 한 줄짜리 ASCII 프로토콜 (펌웨어 쪽은 [firmware/opencr/README.md](../firmware/opencr/README.md)).
  - 보냄: `C,<좌>,<우>` (바퀴 rad/s, 20 ms 마다) · `A,<j1>,<j2>,<j3>,<j4>,<그리퍼 m>` (빈칸 = 유지) · `AT,…` (팔 토크) · `AR,…` (팔 재부팅) · `B,<Hz>,<ms>` (부저).
  - 받음: `S` (바퀴 위치 · 속도 · 전류 · 온도 · 배터리) · `I` (IMU) · `M` (팔 위치 · 속도 · 전류 · 온도) · `F` (팔 에러) · `E` (바퀴 에러). 모르는 줄은 버린다.
- 읽기 스레드가 포트를 비동기로 열고, 끊기면 1 초마다 다시 연다.
- `Twist` → 바퀴 속도 역기구학 (바퀴 반지름 0.033 m · 간격 0.287 m, 바퀴 상한 7.8 rad/s, 좌우 부호 −1 — `engine/run.cpp:73-75, 339`).
- 0.5 s 동안 바퀴 명령이 없으면 0 을 보낸다 (펌웨어 감시와 별개로 한 번 더).
- 팔 목표는 300 ms 마다 다시 보낸다. 펌웨어는 `A` 가 끊기면 "지금 자세 유지" 로 목표를 덮어쓰는데, 그러면 중력으로 처진 자세가 새 목표가 되어 팔이 계속 내려앉기 때문이다.
- 토크를 켜고 끌 때 컨트롤러가 붙들고 있던 옛 팔 명령은 버린다 (`StaleArmCommand`) — 토크를 켜면 지금 자세에서 걸려야지 옛 자세로 튀면 안 되므로.
- 자이로 바이어스 보정 (`GyroBias`): 바퀴가 0.5 s 넘게 서 있으면 자이로 값을 천천히 따라가 뺀다. 펌웨어가 부팅 때 한 번 잰 값이 틀리면 서 있어도 방향이 계속 돌기 때문이다.
- `OpenCrControl` 은 상태(`wheel_*/position·velocity`, `joint1~4 · gripper_*/position·velocity·effort`)를 내보내고, 팔 명령은 컨트롤러가 처음 값을 쓰기 전에는 NaN 이라 **켜자마자 팔이 0 자세로 튀지 않는다**. 팔은 50 ms 마다, 바퀴 `C` 줄과 팔 유지는 `write` 끝의 `tick()` 한 곳에서 보낸다.

### LDS-03 (`Lds03Device`)

- 230400 baud, 시작 명령 `AA 55 F0 0F`. USB2LDS 는 DTR 을 내려야 데이터를 보낸다.
- 패킷 체크섬을 확인하고 한 바퀴를 360 빔(거리 0.05~12 m)으로 모은다. 각도 방향은 뒤집는다(`reverse`).
- 로봇 몸이 찍힌 점(base_link 기준 x −0.21~0.075, y ±0.17 상자 안, 라이다 장착 x = 0.060)은 지운다.
- 발행 프레임 `base_scan`, 1 초 넘게 스캔이 없으면 끊긴 것으로 본다.

### RealSense D435 (`RealSenseDevice`)

- 손목(link5 브라켓)에 단 D435. librealsense2 로 color RGB8 · depth Z16 을 받는다. 실행 기본은 둘 다 640×360 @ 30 fps (`engine/run.cpp:192-199`).
- 워커 스레드가 color 를 JPEG 로, depth 를 16UC1(mm) 로 미리 만들어 두고, Sensor 층은 최신 것만 복사해 간다 (소비자 스레드에서 인코딩하지 않는다).
- 프레임 시각은 찍은 시각이다 — 영상과 그때의 팔 자세(TF)를 맞추려고.
- `RealSenseSensor` 가 `camera/color/image_raw` (`camera_color_optical_frame`) · `camera/depth/image_rect_raw` (`camera_depth_optical_frame`) 로 발행하고, 1 초마다 `diagnostics` 에 상태(`RealSense D435`)를 낸다.
- depth → color 정렬 함수 `engine/hardwares/realsense/align_depth.hpp` 는 시뮬레이터 도구 · 테스트가 쓴다.

### Pi 카메라

차체 앞 Pi 카메라는 URDF 에 자리(`pi_camera_link`)만 있다. **엔진에는 Pi 카메라 드라이버 · 토픽이 없다** (데이터 도구 `simulator/tools/dataset.cpp --sensor picam` 만 쓴다).

---

## 5. 노드 목록

괄호 없는 이름이 SRF 노드 이름이다. `EngineOptions` (`engine/engine.hpp`) 의 `enable_*` 로 켜고 끈다.

| 노드 | 출처 | 켜는 조건 | 하는 일 |
|---|---|---|---|
| (SensorManager) | srf | 늘 | IMU 50 Hz · 라이다 10 Hz · 카메라 60 Hz 확인 → `imu` · `scan` · `camera/*` |
| (ControlManager) | srf | 늘 | 장치 읽기/쓰기 50 Hz + `controller_manager.update` 100 Hz |
| `controller_manager` | srf | 늘 | `joint_state_broadcaster` · `diff_drive_controller` (+ 팔: `joint_trajectory_controller` · `arm_command_controller`) |
| `robot_status` | `engine/nodes/status/` | `status` | OpenCR · 라이다 진단, `arm_status`, 팔 토크 · 정지 · 리셋, 부저 · 멜로디. 켤 때 팔 토크를 켠다 (팔이 중력으로 떨어지지 않게) |
| `resource_monitor` | srf | `resource_monitor` | 이 장비 CPU · RAM · GPU → `diagnostics` (1 초) |
| `robot_state_publisher` | srf | `robot_state_publisher` | URDF → TF |
| `ekf_filter_node` | srf | 늘 | 바퀴 직진 · 회전 속도 + IMU 자이로 → `odom → base_footprint` TF (50 Hz) |
| `cartographer_node` | srf | `map` | 스캔 매칭: `--slam` 이면 지도 만들기, 아니면 위치만 (`idle`) → `map → odom` TF |
| `map_server` · `map_saver` | srf | `map` | `artifacts/maps/` 지도 읽기 · 쓰기 |
| `map_marker` | srf | `map` | 지도 마커 · 구역 (`markers.yaml`) |
| `map_catalog` | srf | `map` | 지도 목록 · 전환 · 저장, 마지막 지도 · 위치 복원 |
| `global_costmap` · `local_costmap` | srf (Nav2) | `nav2` | 정적 지도 · 라이다 장애물 · keepout · 팽창 · 속도 구역 / 몸 둘레 1×1 m |
| `planner_server` | srf (Nav2) | `nav2` | NavFn · ThetaStar · Smac2D · SmacHybrid |
| `controller_server` | srf (Nav2) | `nav2` | RegulatedPurePursuit → `cmd_vel_nav` (50 Hz) |
| `behavior_server` | srf (Nav2) | `nav2` | 회전 · 후진 복구 → `cmd_vel_nav` |
| `bt_navigator` | srf (Nav2) | `nav2` | `navigate_to_pose` · `navigate_through_poses`. 1 초마다 재계획, 복구 3번 |
| `explore` | srf | `nav2` | 프론티어 탐사 |
| `nav_cell_planner` | `engine/nodes/nav/` | `nav2` | 미로 셀 · 게이트 → 웨이포인트 → `navigate_through_poses` |
| `moveit_planner` · `moveit_executor` · `move_group` | srf (MoveIt) | `moveit` | 팔 계획 · 실행 (`move_action`) |
| `joint_state_mux` | srf | `arm` | 팔 관절 명령 중 우선순위 높은 하나 → `arm_joint_command` |
| `arm_servo` | srf | `arm` | 바뀌는 목표를 속도 · 가속 한계로 부드럽게 따라감 → mux (40) |
| `twist_mux` | srf | 늘 | 바퀴 명령 우선순위 → `cmd_vel_mux` |
| `velocity_smoother` | srf | 늘 | 가속 · 속도 제한 → `cmd_vel_smoothed` (충돌 감시 끄면 `cmd_vel`) |
| `collision_monitor` | srf | `collision` | 라이다 앞 다각형 감속 · 정지 → `cmd_vel` |
| `object_detector` | `engine/nodes/detect/` | `camera` | 손목 영상 → 검출기 서버(HTTP) → `object_detector/seen` · `tracks` |
| `vla_pilot` | `engine/nodes/vla/` | `camera` | 액션 `vla_pick` — 미션이 부를 때만 VLA 서버에 묻고 바퀴 · 팔을 움직인다 |
| `mission_manager` | `engine/nodes/mission/` | 늘 | 분리수거 미션 · 스킬 (액션 `recycle`, viz 분리수거 탭) — [mission.md](mission.md) |

---

## 6. 바퀴 명령 체인

바퀴를 움직이려는 쪽이 여럿이라 **우선순위로 하나만 통과**시키고, 부드럽게 만든 뒤 충돌을 거른다 (`engine/engine.cpp:401-448`).

```mermaid
flowchart LR
  N["Nav2 controller · behavior<br/>(mission_manager 도)<br/>cmd_vel_nav · 우선 10 · 0.3 s"] --> M
  R["mission_manager · vla_pilot<br/>cmd_vel_recycle · 우선 50 · 0.5 s"] --> M
  T["사람 (viz · ROS 2)<br/>cmd_vel_teleop · 우선 100 · 0.5 s"] --> M
  M["twist_mux<br/>→ cmd_vel_mux"] --> S["velocity_smoother<br/>0.26 m/s · 1.0 rad/s<br/>가속 0.5 m/s² · 2.0 rad/s²<br/>→ cmd_vel_smoothed"]
  S --> C["collision_monitor<br/>→ cmd_vel"]
  C --> D["diff_drive_controller"] --> O["OpenCR 바퀴"]
```

- 각 입력은 timeout 안에 새 명령이 없으면 빠진다 → 보내던 노드가 죽으면 바퀴가 선다.
- 회전 상한 1.0 rad/s: 빠른 회전이 위치 추정을 깨서 모든 회전을 여기서 묶는다.
- `collision_monitor`: 정지 다각형은 몸 앞 6 cm (x 0~0.13, y ±0.14), 감속 다각형은 몸 앞 20 cm (x 0~0.27, y ±0.17, 0.6 배). 미로는 벽이 늘 가까워 회전은 줄이지 않는다 (`slowdown_rotation=false`). 텔레옵 중과 `cmd_vel_recycle`(물체에 붙는 걸음) 동안은 감시하지 않는다 — 대상 자체를 장애물로 보고 세우기 때문이다.

---

## 7. 팔 명령 체인

컨트롤러를 바꿔 끼우지 않고, 관절 명령 토픽 여럿 중 **우선순위가 높고 살아 있는 하나**를 `joint_state_mux` 가 고른다 (`engine/engine.cpp:149-201`).

```mermaid
flowchart LR
  MV["MoveIt executor"] --> JT["joint_trajectory_controller<br/>→ arm_joint_command_moveit (10)"]
  TR["mission 트래킹 스킬<br/>arm_servo/joint_target"] --> SV["arm_servo<br/>→ arm_joint_command_servo (40)"]
  MS["mission_manager · vla_pilot<br/>arm_joint_command_mission (50)"]
  TP["viz 손 조작<br/>arm_joint_command_teleop (100)"]
  JT & SV & MS & TP --> MUX["joint_state_mux<br/>→ arm_joint_command"]
  MUX --> AC["arm_command_controller<br/>(forward command, 늘 켬)"] --> O["OpenCR A 줄 → 팔"]
```

- 관절: `joint1~4` + `gripper_left_joint` (그리퍼는 손가락 하나 m, −0.010 = 끝까지 닫기 ~ 0.019).
- 관절 한계 (`engine/nodes/mission/mission_policy.hpp:25-26`): joint1~3 ±π, joint4 −1.79~2.04 rad. MoveIt 과 `arm_servo` 가 같이 쓴다.
- MoveIt 파라미터: 관절 속도 0.35 rad/s · 가속 1.0, 직선 이동 0.08 m/s, 끝점 최저 높이 base_link 기준 −0.005 m (바닥 위 5 mm 까지 — 바닥 물체를 집으려고). 이름 붙은 자세는 `artifacts/configs/poses/manipulator.json` 에서 읽는다.

---

## 8. 위치 추정 · TF

```text
map ──(cartographer_node)──▶ odom ──(ekf_filter_node)──▶ base_footprint ──(robot_state_publisher, URDF)──▶ base_link → base_scan · imu_link · link1~5 · camera_* · pi_camera_*
```

- `diff_drive_controller` 는 `odom` 토픽만 내고 TF 는 내지 않는다 (`publish_tf=false`). TF 는 EKF 가 낸다.
- EKF 는 바퀴의 **속도**(직진 · 회전)와 IMU 자이로만 쓴다. 바퀴 각도를 그대로 믿으면 미끄러질 때 방향이 계속 틀어지기 때문이다.
- cartographer 는 예상 위치에서 벗어난 만큼 점수를 크게 깎는다 (`translation/rotation_delta_cost_weight=4.0`) — 사람 · 물건에 스캔 매칭이 끌려가지 않게.

---

## 9. 주요 토픽 · 서비스 · 액션

엔진 기반부(장치 · 상태)가 내는 것:

| 이름 | 종류 | 누가 | 내용 |
|---|---|---|---|
| `imu` | 토픽 Imu | OpenCrImu | 50 Hz 확인 (펌웨어 20 Hz), `imu_link` |
| `scan` | 토픽 LaserScan | Lds03Sensor | 10 Hz, `base_scan` |
| `camera/color/image_raw` · `camera/depth/image_rect_raw` | 토픽 Image | RealSenseSensor | JPEG · 16UC1 mm |
| `odom` · `joint_states` | 토픽 | controller_manager | 바퀴 오도메트리 · 관절 상태 |
| `diagnostics` | 토픽 | robot_status · RealSenseSensor · resource_monitor | OpenCR · LDS-03 · D435 · 장비 자원 |
| `arm_status` | 토픽 String | robot_status | `present=…;err=…` 팔 요약 (0.5 s) |
| `cmd_vel_teleop` · `cmd_vel_nav` · `cmd_vel_recycle` → `cmd_vel` | 토픽 Twist | §6 | 바퀴 명령 체인 |
| `arm_joint_command_*` → `arm_joint_command` | 토픽 JointState | §7 | 팔 명령 체인 |
| `arm/set_torque` | 서비스 SetBool | robot_status | 팔 토크 전체 |
| `arm/set_torque_joints` | 서비스 String | robot_status | `"1,0,,1,"` = joint1~4 · 그리퍼 (1 켬 · 0 끔 · 빈칸 그대로) |
| `arm/stop` · `arm/reset` | 서비스 | robot_status | 지금 자세로 멈춤 · 모터 재부팅 (`all` · 관절 번호 · `gripper`) |
| `buzzer` · `buzzer/melody` | 서비스 | robot_status | 삑 (Hz · ms) · 이름 있는 멜로디 |
| `buzzer/play` | 토픽 String | → robot_status | 멜로디 이름 (미션이 단계마다 낸다) |

분리수거 노드가 내는 것 (자세한 것은 담당 문서):

| 이름 | 종류 | 노드 |
|---|---|---|
| `recycle` | 액션 (String) | mission_manager — 분리수거 · 스킬 명령 |
| `recycle/status` · `skills/status` | 토픽 (latched) | mission_manager |
| `recycle/stop` · `recycle/policies` · `skills/stop` | 서비스 | mission_manager |
| `object_detector/seen` · `tracks` · `status`, `camera/fov` | 토픽 | object_detector |
| `object_detector/watch` · `set_watch` · `model` · `remember` · `forget` | 서비스 | object_detector |
| `object_detector/lock` | 토픽 (입력) | object_detector |
| `vla_pick` | 액션 | vla_pilot |
| `vla_pilot/status` · `vla_pilot/model` | 토픽 · 서비스 | vla_pilot |
| `nav_cell/plan` · `goto` · `preview` · `cancel` | 서비스 | nav_cell_planner |
| `navigate_through_poses` · `compute_path_through_poses` · `move_action` | 액션 (srf) | bt_navigator · planner_server · move_group |

---

## 10. 설정 파일 (`artifacts/configs/`)

위치는 환경 변수로 바꿀 수 있다 (`SRF_RECYCLING_WS_CONFIG_DIR` · `SRF_RECYCLING_WS_CALIBRATION_DIR` 는 `artifacts/configs`, `SRF_RECYCLING_WS_POLICY_DIR` 는 `artifacts/configs/policy/mission`). 다시 학습하지 않고 고칠 값들을 코드 밖에 둔 것이다.

| 파일 | 읽는 쪽 | 언제 | 내용 |
|---|---|---|---|
| `ml/model.json` | object_detector · vla_pilot (`engine/nodes/model_config.hpp`) | 켤 때 · viz 에서 고르면 노드가 고쳐 쓴다 | `{"detector":{"model"}, "vla":{"model","url"}}` 쓸 모델 |
| `poses/manipulator.json` | 엔진(MoveIt 자세) · mission | 엔진 켤 때 · 미션 명령마다 | 이름 붙은 팔 자세(`stow` · `cruise` · `carry` · `home` · 집기 준비)와 동작(밀치기 등) |
| `policy/mission/*.yaml` | mission_manager · vla_pilot | 명령마다 | 미션 정책 (`default` · `vla` · `vla-local`, 형식 `schema.yaml`) |
| `detector/real_realsense_ignore.json` (`sim_…`) | object_detector | 켤 때 | `rgb`: 클래스별 상자 넓이로 헛 검출 거르기 · `depth`: 깊이만으로 잡는 형태 감지 거르기 (그리퍼 마스크 · 벽 · 긴 것 · 높이) |
| `detector/real_realsense_gripper_ignore_mask.json` (`sim_…`) | object_detector | 켤 때 | 손목 화면에서 그리퍼가 비치는 영역 (그리퍼 열림별 다각형 — `rgb`: 컬러 영상 좌표로 검출 상자를 거르고, `depth`: depth 영상 좌표로 깊이 화소를 지운다. 지금 depth 는 rgb 를 화각으로 환산한 근사) |
| `offset/real_vla_gripper_offset.json` (`sim_…`) | mission_manager · vla_pilot | 명령마다 | lock on 조준 offset (px), VLA 관절 offset (rad) |
| `detector/real_picam_ignore.json` (`sim_…`) | — | — | Pi 카메라용. 지금 엔진은 읽지 않는다 |

엔진 안의 값(Nav2 · MoveIt · 충돌 감시 · 컨트롤러 파라미터)은 파일이 아니라 `engine/engine.cpp` 에 코드로 있다.

`engine/nodes/server_health.hpp` 는 검출기 · VLA 서버의 `GET /health` 를 노드가 직접 찔러 그 노드의 status 토픽에 싣는 함수다 — viz 가 브라우저에서 서버에 붙으면 "로봇이 서버에 닿는가" 를 알 수 없어서.

---

## 11. 주기

| 무엇 | 주기 | 근거 |
|---|---|---|
| 제어 훅 (`controller_manager.update`) | 100 Hz | `control_period 0.01` |
| 장치 읽기 · 쓰기 (OpenCR) | 50 Hz | `control_read/write_period 0.02` |
| OpenCR → `S` · `I` · `M` 줄 | 20 Hz | 펌웨어 `STATUS_HZ` |
| IMU 센서 확인 · EKF | 50 Hz | `imu_period` · `frequency` |
| 라이다 | 10 Hz | `scan_period` |
| 카메라 확인 / depth 발행 상한 | 60 Hz / 30 Hz (스트림 30 fps) | `engine/run.cpp:190-196` |
| Nav2 controller | 50 Hz | `controller_frequency` |
| velocity_smoother | 100 Hz | `frequency` |
| local costmap | 10 Hz | `update_frequency` |
| robot_status 진단 / `arm_status` | 1 s / 0.5 s | `robot_status.cpp` |

---

## 12. 폴더 지도

```text
engine/
├── main.cpp                 실기 실행 파일 입구 → run_engine(…, "full")
├── run.cpp · run.hpp        인자 · 환경 변수 → Context · 장치 · Engine (실기)
├── engine.cpp · engine.hpp  Engine: 옵션 → 노드 조립 · start / stop
├── hardwares/               장치 인터페이스 + 실기 구현 (opencr · lds03 · realsense · serial)
├── sensors/                 장치 → Sensor (opencr IMU · lds03 · realsense)
├── controls/opencr/         장치 → Control (바퀴 · 팔 명령 인터페이스)
├── description/             URDF · SRDF · 메시 (turtlebot3_manipulation_description)
└── nodes/
    ├── status/              robot_status
    ├── model_config.hpp     artifacts/configs/ml/model.json 읽기 · 쓰기
    ├── server_health.hpp    AI 서버 /health 확인
    ├── mission/             mission_manager · 스킬 · 정책
    ├── detect/              object_detector
    ├── nav/                 nav_cell_planner
    └── vla/                 vla_pilot
firmware/opencr/             OpenCR 펌웨어 (바퀴 · 팔 · IMU · 부저)
tools/cross/                 Pi 크로스 빌드 · 배포
```

공용 노드(EKF · Cartographer · Nav2 · MoveIt · 지도 · twist_mux · velocity_smoother · collision_monitor · joint_state_mux · arm_servo · resource_monitor)는 `../srf/engine` 에 있다.
