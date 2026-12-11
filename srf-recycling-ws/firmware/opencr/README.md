# OpenCR 펌웨어 (turtlebot_opencr)

OpenCR 1.0 보드에 올리는 Arduino 스케치다. 목표는 **SBC(Raspberry Pi)의 엔진이 바퀴 · 팔 · IMU · 부저를 한 줄짜리 글자 명령으로 직접 다루게** 하는 것이다.
ROBOTIS 순정 펌웨어(ROS 2 전용 프로토콜)를 쓰지 않는 까닭은 엔진(`srf_recycling_ws_real`)이 ROS 없이 돌기 때문이다 — 사람이 읽을 수 있는 ASCII 줄이라 시리얼 모니터로도 바로 시험할 수 있다.

- 소스: `turtlebot_opencr/turtlebot_opencr.ino` (폴더 이름 = 파일 이름이어야 Arduino 가 빌드한다) · 팔 설정 `turtlebot_opencr/arm_config.h`
- 이 펌웨어를 쓰는 쪽: `engine/hardwares/opencr/opencr_serial.cpp` (`OpenCrSerial`) — [documents/engine.md §4](../../documents/engine.md)
- 의존: OpenCR 보드 패키지 1.5.3 (DynamixelSDK 포함) — 설치는 `setup.sh`

## 하드웨어

| 장치 | 연결 | 설정 |
|---|---|---|
| 바퀴 XM430-W210 × 2 | DYNAMIXEL 버스 (OpenCR Serial3), 1 Mbps, Protocol 2.0 | **ID 2 = 왼쪽 · ID 1 = 오른쪽**, 속도 모드 |
| OpenMANIPULATOR-X | 같은 버스 | joint1~4 = ID 11~14 (위치 모드, joint1 만 Extended Position), 그리퍼 = ID 15 (전류 기반 위치 모드) |
| IMU | OpenCR 내장 | 부팅 때 자이로 바이어스를 잰다 → **켜고 ~2 초 가만히** |
| 부저 | OpenCR 내장 | 부팅이 끝나면 낮게 쓸어 올리는 소리 한 번 |

팔은 없어도(뽑음 · 12 V 꺼짐) 바퀴는 그대로 동작하고, 펌웨어가 5 초마다 팔을 다시 찾는다 (찾을 때 `D,11:<모델>,12:x,…` 줄로 어느 ID 가 응답하는지 알린다).

## 프로토콜 (USB CDC, `/dev/opencr`, 115200, 줄 끝 `\n`, SI 단위)

### SBC → OpenCR

| 줄 | 뜻 |
|---|---|
| `C,<좌 rad/s>,<우 rad/s>` | 바퀴 속도. 빈칸 = 그 바퀴 유지. ±8.0 rad/s 로 자른다 (Waffle Pi 0.26 m/s ÷ 0.033 m ≈ 7.9) |
| `T,0` · `T,1` | 바퀴 토크 끔 · 켬 |
| `R` · `R,<좌 0/1>,<우 0/1>` | 바퀴 DYNAMIXEL 재부팅 (Hardware Error 해제). 바퀴당 최대 ~1 초 막힌다. 재부팅된 바퀴의 누적 위치는 한 바퀴 안으로 돌아가 `S` 위치가 튄다 |
| `B` · `B,<Hz>,<ms>` | 부저 (기본 2000 Hz 150 ms, 100~8000 Hz · 10~2000 ms, 기다리지 않음) |
| `A,<j1>,<j2>,<j3>,<j4 rad>,<그리퍼 m>[,<그리퍼 전류 A>]` | 팔 목표. 빈칸 = 유지. 한 패킷(SyncWrite)으로 동시에 반영. 그리퍼 값은 손가락 하나 [m] (0 = 닫힘), 전류는 쥐는 힘 한계 (기본 600 mA) |
| `AT,0` · `AT,1` · `AT,<5칸>` | 팔 토크 (전체 · 관절별 joint1~4 · 그리퍼, 빈칸 = 그대로). 켤 때는 **지금 자세가 목표** — 손으로 옮긴 팔이 튀지 않게 |
| `AR,1` · `AR,<5칸>` | 팔 DYNAMIXEL 재부팅 (Hardware Error 해제) |

### OpenCR → SBC

| 줄 | 뜻 | 주기 |
|---|---|---|
| `S,<좌 위치 rad>,<좌 속도>,<우 위치>,<우 속도>,<uptime ms>,<좌 전류 A>,<우 전류 A>,<좌 온도 ℃>,<우 온도 ℃>,<배터리 V>` | 바퀴 상태 (위치는 누적 다회전) | 20 Hz |
| `I,<gx>,<gy>,<gz rad/s>,<ax>,<ay>,<az m/s²>,<qw>,<qx>,<qy>,<qz>` | 내장 IMU (보드 좌표 = `imu_link`) | `S` 바로 뒤 |
| `M,<5 × (위치, 속도, 전류 A)>,<5 온도 ℃>` | 팔 상태. 그리퍼 위치는 m. 못 읽은 값 `nan` · 온도 `-1` | `I` 바로 뒤 |
| `E,<좌 에러>,<우 에러>` | 바퀴 Hardware Error Status | 바뀔 때 + 에러 중 1 초마다 |
| `F,<5 에러>` | 팔 Hardware Error Status | 바뀔 때 + 에러 중 1 초마다 + 정상이어도 5 초마다 |

에러 값: `0` 정상 · `-1` 무응답 · 비트 합 `1` 입력 전압 · `4` 과열 · `8` 엔코더 · `16` 전기 충격 · `32` 과부하 (예 `36` = 과열 + 과부하). 에러가 나면 DYNAMIXEL 이 스스로 토크를 끄므로 `R` / `AR` 로 재부팅해야 풀린다.

### 안전 장치

| 무엇 | 값 | 왜 |
|---|---|---|
| 바퀴 감시 | `C` 가 500 ms 없으면 바퀴 0 (`CMD_TIMEOUT_MS`) | SBC 프로그램이 죽거나 선이 빠져도 로봇이 서게 |
| 팔 감시 | `A` 가 1.5 s 없으면 지금 자세 유지 (`ARM_CMD_TIMEOUT_MS`) | Wi-Fi 지연이 0.5 s 를 넘겨도 이동 중간에 서지 않게. 엔진은 같은 목표를 300 ms 마다 다시 보낸다 |
| 토크 복구 | 12 V 를 껐다 켜 풀린 팔 모터는 0.5 s 점검에서 다시 켜고 느린 속도로 명령 자세로 돌아간다 | 전원이 흔들려도 팔이 축 늘어진 채 남지 않게 |
| 목표 떨림 방지 | 2 tick (≈0.17°) 보다 작은 목표 변화는 무시 | 같은 목표를 계속 받아도 서보가 떨지 않게 |

## 팔 설정 (`arm_config.h`)

| 값 | 내용 |
|---|---|
| `ARM_IDS` | `{11, 12, 13, 14, 15}` |
| `ARM_DIR` | 관절 부호 `{1, 1, 1, 1}` (0 rad = 서보 중앙 2048) |
| `ARM_WRAP` · `ARM_WRAP_LIMIT_RAD` | joint1 만 Extended Position 모드로 쓰고 펌웨어가 바퀴 수를 정리한다 — 읽기는 한 바퀴 안, 목표는 ±π 로 자른 뒤 지금 바퀴에 붙인다. 엔코더 이음매가 앞 가까이라서다 (모터 Homing Offset 이 앞을 2048 로 둔다) |
| `GRIPPER_FINGER_M` · `GRIPPER_SERVO_RAD` | 그리퍼 손가락 m ↔ 서보각 실측표 (링크 구조라 비선형 → 구간별 직선) |
| `GRIPPER_GOAL_CURRENT_MA` | 쥐는 힘 한계 기본 600 mA (2.69 ~ 1200 mA) |
| `ARM_PROFILE_VELOCITY` · `_ACCELERATION` | 60 (≈1.44 rad/s) · 20 (≈7.5 rad/s²) |
| 위치 PID | P 500 · I 0 (joint2 · 3 은 중력 때문에 30) · D 0 — 기본 P 800 은 팔 무게에서 미세 진동이 날 수 있어 낮췄다 |

## 스크립트 (이 폴더에서 실행, Pi · PC 공통)

```text
firmware/opencr/
├── turtlebot_opencr/        스케치 (폴더 이름 = 파일 이름)
├── common.sh                공통 변수 (source 전용)
├── setup.sh                 arduino-cli + OpenCR 보드 코어 + 업로더 — 처음 한 번 (sudo)
├── compile.sh               → build/turtlebot_opencr/turtlebot_opencr.ino.bin
├── upload.sh                .bin → .opencr 변환 후 업로드
├── setup_compile_upload.sh  위 셋을 한 번에
└── test-firmware            엔진 없이 시리얼로 바퀴 줄(S · E) 읽기 · C · T · R 보내기
```

```bash
./setup.sh                 # 처음 한 번 (apt · arduino-cli · 보드 코어 · opencr_ld_shell)
./compile.sh
./upload.sh                # 포트 기본 /dev/opencr → 없으면 /dev/ttyACM0
./test-firmware            # S 5줄 읽기만 (아무것도 안 보냄)
./test-firmware --wheel 0.5 --yes     # 바퀴를 띄우고! 2 초 돌고 선다
./test-firmware --reboot --yes        # 바퀴 에러(E) 났을 때 재부팅
```

- `setup.sh` 는 Ubuntu 26.04 의 gcc-arm-none-eabi 14 와 OpenCR 코어의 `min`/`max` 매크로가 부딪히는 것을 코어 헤더에 패치해 푼다. Pi(aarch64)는 업로더가 32 비트라 `libc6:armhf` 도 넣는다.
- 업로드가 응답이 없으면: OpenCR **SW2 를 누른 채 RESET** → 부트로더 모드에서 `./upload.sh` 다시.
- 포트를 다른 프로그램이 잡고 있으면 `upload.sh` 가 거부한다 → 엔진부터 끈다 (`../../stop.sh`).
- `/dev/opencr` 고정 이름 · 권한은 udev 규칙으로: `../../../documents/raspberry/udev/install-udev.sh` ([udev 세팅](../../../documents/raspberry/udev-setup.md)). 없이 쓰려면 `sudo usermod -aG dialout $USER` 후 다시 로그인하고 포트는 `/dev/ttyACM0`.
- 보드 설치 자세한 것: [OpenCR 설정 (Ubuntu 26.04)](../../../documents/opencr/opencr-setup-ubuntu26.04.md).
