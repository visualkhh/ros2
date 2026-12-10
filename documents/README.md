# documents

TurtleBot3 Waffle Pi 개조 로봇 (Raspberry Pi 4 · Ubuntu 26.04 · ROS 2 Lyrical) 문서 목차.

| 폴더 | 내용 | 시작 문서 |
|---|---|---|
| [find-ip.md](find-ip.md) | **장비 IP 찾기** — `pak.local` 안 될 때 MAC 으로 IP 찾기 · IP 로 ssh · `/etc/hosts` 고치기 | [find-ip.md](find-ip.md) |
| [raspberry/](raspberry/) | **로봇 Pi(`pak`)** — 설치·설정 내역 요약, 처음부터 세팅 순서, SD카드·SSH·udev | [raspberry/README.md](raspberry/README.md) |
| [realsense-D435/](realsense-D435/) | Intel RealSense D435 — Pi USB 3.2·`/dev/video*`·`video` 그룹 · ROS 2 드라이버 확인 · `srf-default-ws` Hardware/Sensor · 웹 Camera | [realsense-D435/README.md](realsense-D435/README.md) |
| [ros/lyrical/](ros/lyrical/) | ROS 2 Lyrical 설치 (Pi 기준, PC 추가분) · 프로젝트 패키지 · `ros2_ws` 빌드 | [lyrical-setup-ubuntu26.04.md](ros/lyrical/lyrical-setup-ubuntu26.04.md) |
| [opencr/](opencr/) | OpenCR 펌웨어 툴체인·컴파일·업로드 (arm64 Pi에서) | [opencr-setup-ubuntu26.04.md](opencr/opencr-setup-ubuntu26.04.md) |
| [manipulator/](manipulator/) | 팔 — 기준 문서 [ROBOTIS TurtleBot3 Manipulation](https://docs.robotis.com/docs/systems/turtlebot3/manipulation/) · 연결 · 할 일 | [manipulator/README.md](manipulator/README.md) |
| [manipulator/joint1-rear-zero.md](manipulator/joint1-rear-zero.md) | **DYNAMIXEL Wizard 로 모터 각도 (영점) 바꾸기** — 위자드 켜는 법 (`/root` 설치 → sudo) · Scan · joint1 Homing Offset 으로 뒤를 0 으로 · 확인 · 되돌리기 | [manipulator/joint1-rear-zero.md](manipulator/joint1-rear-zero.md) |
| [ai/](ai/) | AI(Claude Code)가 Pi를 비밀번호 없이 다루게 하기 (SSH 키 · sudo) | [ai-passwordless-robot-access.md](ai/ai-passwordless-robot-access.md) |
| [docker/](docker/) | PC 시험대 (Lyrical 컨테이너 · 테스트 스크립트) | [docker/README.md](docker/README.md) |
| [isaac/](isaac/) | Isaac Sim/Lab RL 정책 만들기 (lab PC 학습 → Nav2 `rl_nav_controller` 추론) · **개념 정리**(gain · 지연 · τ) | [isaac/README.md](isaac/README.md) · [isaac/concepts.md](isaac/concepts.md) |
| [ubuntu/](ubuntu/) | Ubuntu 서버/노트북 설정 — **NVIDIA GPU 전력 한도(50W) 풀기** (`nvidia-powerd` 서비스 · D-Bus 정책 · Secure Boot) | [nvidia-gpu-power-limit.md](ubuntu/nvidia-gpu-power-limit.md) |
| [onnxruntime/](onnxruntime/) | ONNX Runtime GPU/CPU 설치 · CUDA provider · CPU fallback · 실제 `_ws` 모델/빌드 경로 | [onnxruntime/README.md](onnxruntime/README.md) |
| [issue-tracking/](issue-tracking/) | 날짜별 작업·**시행착오** (증상 → 원인 → 해결 → 교훈) | [issue-tracking/README.md](issue-tracking/README.md) |
| [turtle-bot/](turtle-bot/) | 로봇 실물 사진 (맨 위 판 제거 후, 위에서 — 위쪽이 앞) | [images/robot-top.jpg](turtle-bot/images/robot-top.jpg) |

저장소의 다른 곳:

| 위치 | 내용 |
|---|---|
| [../ros2_ws/STATE_CONTROL.md](../ros2_ws/STATE_CONTROL.md) | **상태 바꾸기** — 제어 상태 · 경로(직결/RL) · 비상정지: `/cmd_manual_*` 요청 → `/state_*` 확인, tool 명령·메뉴 |
| [../ros2_ws/ARCH.md](../ros2_ws/ARCH.md) | **시스템 노드 계통도** — state_manager · cmd_manager(mux) 명령 경로 · TF · 토픽 · 장치 |
| [../ros2_ws/README.md](../ros2_ws/README.md) | 워크스페이스 패키지 · `deps.repos` · 빌드 · bringup · `/cmd_manual_*` · RL Before/After |
| [../tools/README.md](../tools/README.md) · [MAP_NAV.md](../tools/MAP_NAV.md) | 운영 CLI (`run-cli`, 토픽 보이는 곳 어디서나: 베이스·SLAM·Nav·텔레오퍼·지도·모드/RL/비상정지) · RViz (`run-rviz`) · 지도 만들기→주행 순서 |
| [../firmware/opencr/README.md](../firmware/opencr/README.md) | OpenCR 펌웨어 `tb3_wheels` 프로토콜 (`C`·`T`·`R`·`B` → `S`·`I`·`E`) · 스크립트 |

공통 규칙: `ROS_DOMAIN_ID=25` (PC·Pi·docker) · 코드 갱신은 PC에서 push → `ssh pak 'cd ~/ros2 && git pull'`.
