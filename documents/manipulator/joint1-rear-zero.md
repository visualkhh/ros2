# joint1 영점을 뒤로 — DYNAMIXEL Wizard · Homing Offset · Extended 모드 (2026-12-09)

**왜:** 팔로 몸 **뒤** 물체를 집는다. 앞으로 집으면 팔이 라이다 (base_scan, 몸 앞쪽) 앞을 지나 바닥까지 내려가 라이다를 가리고,
캔을 들면 무게중심이 바퀴 (x = 0) 보다 앞으로 나간다. 뒤는 바퀴 ~ 캐스터 사이라 안정적이다.

**바뀌는 기준 (joint1):**

| | 예전 | 지금 (`arm-rear-zero` 브랜치) |
|---|---|---|
| 0 | 앞 | **뒤** |
| + | 왼쪽 | 왼쪽 (뒤에서 왼쪽으로 돌면 +) |
| 끝 | ±162° (±2.827 rad) | ±162° — 뒤를 가운데로 |
| 못 가는 곳 | 바로 뒤 ±18° | **바로 앞 ±18°** |

OpenCR 펌웨어 (`firmware/opencr/tb3_wheels`) 는 `rad = (raw − 2048) / (4096 / 2π)` 로 읽는다 — **2048 이 0 rad**.
joint1 은 Homing Offset 으로 뒤를 2048 로 옮기고, Extended Position 모드 + 펌웨어 바퀴 정리로 뒤를 가운데로 쓴다 (3 절).

> **모터와 소프트웨어는 같이 바꾼다.** 한쪽만 바뀌면 TF 는 뒤라는데 팔은 앞을 본다 (반대로 움직인다).
> 모터를 바꾼 뒤 `arm-rear-zero` 빌드를 pak 에 올린다. 되돌릴 때도 둘 다.

## 0. 준비

1. **선 다시 감기:** joint1 위로 지나는 선 (joint2 로 가는 다이나믹셀 선 · RealSense USB) 을 팔이 **뒤를 볼 때 안 꼬이게**.
   예전 기준으로 뒤 끝 (162°) 까지 돌렸을 때 RealSense USB 가 끊겼다 (2026-12-09 실기).
2. **pak 엔진 끄기:** `ssh pak "pkill -INT -f '[s]rf_recycling_ws_real'"` — 다이나믹셀 버스를 위자드와 같이 쓰면 안 된다.
3. **연결** — 둘 중 하나:
   - **U2D2 (권장):** 팔 다이나믹셀 선을 OpenCR 에서 빼 U2D2 (+ U2D2 Power Hub, 12 V) 에 꽂는다. 끝나면 OpenCR 에 다시 꽂기만.
   - **OpenCR:** OpenCR 예제 `usb_to_dxl` 을 올리면 PC 가 다이나믹셀을 직접 본다 (USB ↔ 다이나믹셀 중계).
     끝나면 **우리 펌웨어 (`tb3_wheels`) 를 다시 올린다** — 안 올리면 로봇이 바퀴도 팔도 못 움직인다. 아래 "OpenCR 로 연결하기".
   - OpenCR 에 **12 V 전원** 이 들어와 있어야 한다 (USB 전원만으로는 모터가 안 켜져 Scan 에 안 나온다).

### OpenCR 로 연결하기 (`usb_to_dxl` ↔ `tb3_wheels`)

OpenCR 을 PC 에 USB 로 꽂으면 `/dev/ttyACM0` (`lsusb`: `0483:5740 STMicroelectronics Virtual COM Port`,
`/dev/serial/by-id/usb-ROBOTIS_OpenCR_...`) 로 보인다. **우리 펌웨어 `tb3_wheels` 가 올라가 있으면 위자드 Scan 에 아무것도 안 나온다**
(우리 줄 프로토콜만 말하고 다이나믹셀로 넘기지 않는다) — `usb_to_dxl` 로 바꿔야 한다.

PC (pank) 의 도구: arduino-cli `~/install/arduino-cli/arduino-cli` (PATH 에 없다), OpenCR 보드 코어 `~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3`,
업로더 `~/.arduino15/packages/OpenCR/tools/opencr_tools/1.0.0/linux64/opencr_ld`.
(`firmware/opencr/upload.sh` 는 `~/.local/share/opencr_update/opencr_ld_shell_x86` 을 찾는데 이 PC 에는 없다 — 아래처럼 보드 코어의 `opencr_ld` 로 `.bin` 을 바로 올린다.)

```bash
cd ~/workspaces/visualkhh/source/ros2/firmware/opencr
export PATH=~/install/arduino-cli:$PATH
LD=~/.arduino15/packages/OpenCR/tools/opencr_tools/1.0.0/linux64/opencr_ld

# 1) 컴파일 (예제는 폴더명 = 스케치명이어야 해서 복사해서)
mkdir -p /tmp/usb_to_dxl && cp ~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/OpenCR/examples/"10. Etc"/usb_to_dxl/usb_to_dxl.ino /tmp/usb_to_dxl/
./compile.sh /tmp/usb_to_dxl          # → build/usb_to_dxl/usb_to_dxl.ino.bin
./compile.sh tb3_wheels               # → build/tb3_wheels/tb3_wheels.ino.bin (되돌릴 것)

# 2) usb_to_dxl 올리기 (위자드 · ROS 등 포트 잡은 것을 먼저 닫는다: fuser /dev/ttyACM0)
timeout 120 $LD /dev/ttyACM0 115200 build/usb_to_dxl/usb_to_dxl.ino.bin 1

# ... 위자드 작업 (포트 /dev/ttyACM0) ...

# 3) 우리 펌웨어로 되돌리기
timeout 120 $LD /dev/ttyACM0 115200 build/tb3_wheels/tb3_wheels.ino.bin 1
```

**arduino-cli 로 바로 (더 간단 — 예제를 그대로 컴파일 · 업로드):** FQBN `OpenCR:OpenCR:OpenCR`

```bash
export PATH=~/install/arduino-cli:$PATH          # PATH 에 없다 (계속 쓰려면 ~/.bashrc 에)
arduino-cli board list                           # /dev/ttyACM0 이 보이는지
EX=~/.arduino15/packages/OpenCR/hardware/OpenCR/1.5.3/libraries/OpenCR/examples/"10. Etc"/usb_to_dxl
arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR "$EX"
arduino-cli upload  --fqbn OpenCR:OpenCR:OpenCR -p /dev/ttyACM0 "$EX"
# 되돌리기 (우리 펌웨어)
FW=~/workspaces/visualkhh/source/ros2/firmware/opencr/tb3_wheels
arduino-cli compile --fqbn OpenCR:OpenCR:OpenCR "$FW"
arduino-cli upload  --fqbn OpenCR:OpenCR:OpenCR -p /dev/ttyACM0 "$FW"
```

**업로드가 응답 없이 멈추면** (2026-12-09 처음에 그랬다 — 120 초 뒤 끝남): OpenCR **SW2 를 누른 채 RESET** 을 눌렀다 떼면
부트로더 모드 (LED 깜빡임) 가 된다 → 같은 명령을 다시. 위자드가 포트를 잡고 있어도 멈춘다 (`fuser /dev/ttyACM0`).

## 1. 위자드 켜기

이 PC (pank) 에는 sudo 로 설치돼 `/root/ROBOTIS/DYNAMIXEL Wizard 2.0/` 에 있다 (메뉴 바로가기
`/usr/local/share/applications/DynamixelWizard2.desktop` 도 거기를 가리켜 일반 사용자로는 안 켜진다). root 로:

```bash
xhost +si:localuser:root                                   # root 가 내 화면에 창을 띄우게
sudo "/root/ROBOTIS/DYNAMIXEL Wizard 2.0/DynamixelWizard2"
xhost -si:localuser:root                                   # 끝나면 되돌린다
```

root 가 싫으면 내 계정에 다시 설치: `~/Downloads/DynamixelWizard2Setup-linux-x64.run` (sudo 없이 → `~/ROBOTIS`).
계정이 `dialout` 그룹이라 U2D2 포트는 root 없이 열린다.

## 2. 찾기

Options → **Protocol 2.0 · Baudrate 1000000 (1 Mbps)** · 포트 → **Scan**. ID 11 ~ 15 가 나와야 한다
(11 joint1 · 12 joint2 · 13 joint3 · 14 joint4 · 15 그리퍼, `firmware/opencr/tb3_wheels/arm_config.h`).

**Scan 이 느리면** — 기본은 모든 포트 × 모든 통신속도 × 프로토콜 1.0 · 2.0 × ID 0 ~ 252 를 다 훑는다. Options → Scan 에서 좁힌다:
프로토콜 **2.0 만** · 포트 **하나** (U2D2 `/dev/ttyUSB0` · OpenCR `usb_to_dxl` `/dev/ttyACM0`) · 통신속도 **1000000 만** · ID **11 ~ 15**.
U2D2 (FTDI) 는 USB 지연이 기본 16 ms 라 ID 마다 기다린다 — 1 ms 로 (다시 꽂으면 16 으로 돌아간다):

```bash
echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
```

## 3. joint1 (ID 11) — Extended Position 모드 + Homing Offset (2026-12-09 실기로 정함)

**Position 모드 (3) + Homing Offset 으로는 안 된다** (해 보고 확인):
- XM430 매뉴얼 Homing Offset(20): Position 모드에서는 **−1,024 ~ 1,024 밖의 값은 무시** — ±90° 까지만 옮겨진다. 뒤를 0 으로 하려면 180° (2048) 를 옮겨야 한다.
- 이 모터는 엔코더 이음매 (0 / 4095) 가 **바로 뒤** 에 있다 (오프셋 0 에서 뒤 = 28 = 2.5°). Position 모드는 이음매를 못 넘어 반대로 한 바퀴 돈다.

**그래서:** joint1 만 **Extended Position 모드 (4)** — 오프셋 제한이 없고 이음매를 넘어 돈다. 대신 **켜질 (리부팅) 때 위치를 0 ~ 4095 + 오프셋으로
다시 읽어** 뒤 오른쪽에서 켜지면 한 바퀴 (360°) 어긋난다 → 펌웨어 `tb3_wheels` 가 바퀴 수를 정리한다 (`arm_config.h` `ARM_WRAP`):
읽기는 한 바퀴 안 (−180° ~ 180°), 목표는 지금 바퀴에 붙여 보내서 정면 (±180°) 을 지나는 일이 없다. joint1 목표는 펌웨어가 ±162° 로 자른다
(Extended 모드는 모터의 Min/Max Position Limit 이 안 걸린다).

> **사고 (2026-12-09):** 펌웨어 정리 없이 Extended 모드로 시험하다, 오른쪽 30° 에서 리부팅 → +330° 로 읽힘 → +30° 로 보내니 오른쪽으로 195° 돌아
> 정면을 지나갔다. 바퀴 정리는 꼭 펌웨어에 있어야 한다. 시험 스크립트로 직접 움직일 때도 **보내기 전에 지금 위치를 읽는다.**

| 단계 | 주소 | 값 |
|---|---|---|
| 토크 끄기 (EEPROM 은 토크가 꺼져야 써진다) | Torque Enable (64) | **0** |
| Homing Offset 0 으로 → **리부팅** → 팔을 손으로 **바로 뒤** 에 두고 읽기 | Present Position (132) | 이 로봇: **28** (← 이건 라이다 쪽이었다, 아래 정정) |
| 모드 | Operating Mode (11) | **4** (Extended Position) — 펌웨어도 켜질 때 4 로 맞춘다 |
| 오프셋 | Homing Offset (20) | **2048 − (뒤에서 읽은 값)** — 이 로봇: **−28** (정정) |
| 확인: 리부팅 → 뒤 | Present Position (132) | **≈ 2048** (위자드 180°) |

**위자드 각도 ≠ 우리 각도:** 우리 각도 = 위자드 각도 − 180° (한 바퀴 넘으면 360° 더 붙어 보인다 — 리부팅하면 정리).
위자드에서 값 넣기: 왼쪽 트리 `[ID:011]` → **"컨트롤 테이블"** 탭 → 줄 클릭 → 오른쪽 아래 칸에 값 → **저장**. **리부팅** 버튼은 대시보드 위쪽.
90° · 중앙 · −90° 버튼과 다이얼은 토크를 켜고 모터를 움직이니 누르지 않는다.

**방향:** 뒤에서 **왼쪽** (위에서 볼 때 반시계) = **+** (값이 커진다). 라이다 쪽이 **앞** (±180°, 못 가는 ±18°).

**시험 (2026-12-09, PC 에 OpenCR USB):** 펌웨어 올린 뒤 오른쪽 −90° 에서 joint1 리부팅 (`AR,1,,,,`) → `M` 줄 −1.5708 (정리 전이면 +4.71) →
`A` 로 −60° · 0° · +60° · 0° — 뒤를 지나 바르게 움직였다.

선을 로봇 OpenCR 에 다시 꽂는다 (`usb_to_dxl` 을 썼으면 `tb3_wheels` 다시 올리기).

## 4. 소프트웨어 (`arm-rear-zero` 브랜치 — ros2 · srf 둘 다)

- URDF joint1 원점 yaw π (`srf-examples/recycling-ws/engine/description/turtlebot3_manipulation_description/urdf/` xacro · .urdf).
  TF · MoveIt · viz 로봇 · 시뮬 (MuJoCo 는 URDF 에서 만든다) 은 이걸로 따라온다.
- srf IK ([srf-engine](https://github.com/dooboostore-robotics/srf-engine) `src/manipulation/arm_chain.cpp`): joint1 원점 yaw 를 빼서 q1 을 낸다 (테스트 `arm_chain_ik_rotated_joint1_origin`).
- srf 프리셋 (`moveit_planner.cpp`): stow joint1 **2.82** (앞을 보고 몸 위로 접기 — 앞 ±18° 는 못 가 가장 가까운 끝), home −2.64.
- 미션 (`mission_manager.cpp` `kJoint1Zero` · `joint1_of`): 물체 방향 → joint1. 보는 자세 joint1 0 = 몸 뒤를 본다.
- **VLA 는 이 기준에서 못 쓴다** — 앞 기준 joint1 로 학습됐다. 다시 학습하기 전까지 VLA 정책 (`vla.yaml`) 을 고르지 않는다.

배포: pak 에 빌드 · 배포 → 엔진 켜기 → 켜질 때 팔이 stow 로 간다 (옆에서 본다) → 매니퓰레이터 패널로 joint1 0 (뒤) · ±1.5 (옆) · ±2.6 확인.

## 되돌리기

위자드에서 joint1 Homing Offset **0** · Operating Mode **3** → OpenCR 에 예전 `tb3_wheels` (`ARM_WRAP` 전, main) →
`mission-v3-vla` (또는 main) 빌드를 pak 에 배포. 선도 앞 기준으로 다시 감는다. (새 펌웨어를 그대로 두면 켜질 때 모드 4 로 바꾼다.)

## 정정 (2026-12-09 pak 실기)

PC 시험 때 "뒤" 로 잡은 자리 (오프셋 0 에서 28) 는 실제로 **라이다 쪽 (앞)** 이었다 — 오프셋 2020 으로 pak 에 배포하니 0° 가 라이다 쪽을 봤다.
**Homing Offset −28** (= 2020 − 2048) 로 180° 뒤집었다. 오프셋 0 에서 라이다 반대쪽 = 2076 → −28 이면 2048 (우리 0°).
엔코더 이음매 (0/4095) 는 라이다 쪽 (못 가는 ±18°) 에 있다. Extended 모드 + 펌웨어 바퀴 정리는 그대로 둔다 (해가 없다).
pak 에서 레지스터 읽기 · 쓰기: OpenCR 에 `usb_to_dxl` → `opencr_ld_shell_arm` 로 올림, dynamixel_sdk 를 복사해 스크립트 → `tb3_wheels` 다시 올림.
