# turtlebot3_manipulation_description

이 로봇의 몸 모델이다: ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X + **손목 RealSense D435** + **차체 앞 Pi 카메라**.
목표는 엔진 · 시뮬레이터 · viz 가 **같은 몸 정보(관절 · 링크 · 카메라 자리 · 충돌 모양)** 를 쓰는 것이다. 그래야 TF · 팔 계획 · 카메라 투영이 실기와 시뮬레이터에서 같다.

## 누가 쓰나

| 파일 | 쓰는 쪽 |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | 엔진 `robot_state_publisher` (TF), 시뮬레이터 로봇 · 카메라 렌더 · 데이터 도구, viz (`robot_state_publisher` 가 낸 `robot_description` + 메시로 로봇을 그린다) — 경로는 빌드 때 `SRF_RECYCLING_WS_URDF_PATH` 로 박히고 실기는 `--urdf` 로 바꿀 수 있다 |
| `srdf/turtlebot3_manipulation.srdf` | 시뮬레이터 팔 충돌 검사 (`simulator/robot/arm_collision.cpp`) — 서로 늘 닿는 링크 쌍을 빼는 표 |
| `meshes/` | URDF 의 `package://turtlebot3_manipulation_description/meshes/...` → 이 폴더 기준 |
| `urdf/*.xacro`, `ros2_control/`, `gazebo/`, `package.xml` | 원본 xacro (아래 "다시 만들기"). 엔진은 읽지 않는다 |

srf 의 URDF 파서는 xacro 매크로를 풀지 않으므로 펼친 `.urdf` 하나를 쓴다.

## 몸 구성 (펼친 URDF 기준)

| 부분 | 링크 · 관절 | 내용 |
|---|---|---|
| 차체 | `base_footprint` → `base_link` (+0.010 m) | 바퀴 축이 원점. 충돌 상자 0.266 × 0.266 m 가 x = −0.064 에 있다 (그래서 Nav2 footprint 가 앞 0.069 · 뒤 0.197) |
| 바퀴 | `wheel_left_joint` · `wheel_right_joint` | y = ±0.144. 엔진은 실측 간격 0.287 m · 반지름 0.033 m 를 쓴다 (`engine/run.cpp:73-74`) |
| 라이다 | `base_scan` | base_link 기준 (−0.024, 0, 0.122) |
| IMU | `imu_link` | (0, 0, 0.068) |
| 팔 | `link1` (base_link 기준 −0.092, 0, 0.091) → `joint1~4` → `end_effector_link` | joint1~3 ±π, joint4 −1.79 ~ 2.04 rad (엔진 `kArmLower/Upper` 와 같다) |
| 그리퍼 | `gripper_left_joint` (+ `gripper_right_joint` mimic) | −0.010 ~ 0.019 m (손가락 하나) |
| 손목 D435 | `link5` → `wrist_bracket` → `camera_*` | 3D 프린트 브라켓 위, 앞쪽 아래로 30° (0.5236 rad) 숙임. 엔진이 쓰는 프레임은 `camera_color_optical_frame` · `camera_depth_optical_frame` |
| Pi 카메라 | `base_link` → `pi_camera_link` (0.073, −0.011, 0.0468) → `pi_camera_optical_frame` | 순정 브라켓을 뒤집어 차체 3층 앞에 매달고 **정면**을 본다 (pitch 0). 보이는 모양은 `pi_camera_bracket` 메시 |

Pi 카메라 자리는 메시(`base.stl`)로 잡은 **추정값**이다. 실측하면 `urdf/project3_cameras.xacro` 맨 위의 `pi_mount_xyz` · `pi_mount_pitch` 와 펼친 URDF 의 `pi_mount_joint` 를 같이 고친다.

## 메시

| 폴더 | 내용 |
|---|---|
| `meshes/turtlebot3_waffle_pi/` | 차체 · 바퀴. `base_project3.stl` = 순정 Pi 카메라 브라켓을 뺀 차체 |
| `meshes/open_manipulator_x/` | 팔 링크 · 그리퍼 |
| `meshes/mount/` | 손목 브라켓(`project3_wrist.stl` · `project3_link5.stl` · `project3_hardware.stl`), 뒤집은 Pi 카메라 브라켓(`project3_pi_bracket.stl`), D435 몸통 |
| `meshes/make_project3_pi_bracket.py` | `base.stl` 에서 뒤집은 Pi 브라켓 메시를 만든다 |

## 펼친 URDF 를 손으로 고친 곳 — 다시 만들 때 주의

펼친 `urdf/turtlebot3_manipulation.urdf` 의 **팔 관절 한계는 xacro 와 다르다**. 실기 주행 · 수납 자세(joint2 −118.6° 등)가 ROBOTIS 기본 한계 밖이라 펼친 파일에서 joint1~3 을 ±π 로 풀었고, joint4 만 그리퍼가 팔뚝에 닿지 않게 −1.79 ~ 2.04 로 두었다 (엔진 `engine/nodes/mission/mission_policy.hpp:25-26` 과 같은 값). xacro(`urdf/open_manipulator_x.urdf.xacro`)는 아직 옛 한계 그대로다.

그래서 아래처럼 xacro 로 다시 펼치면 **관절 한계가 되돌아간다** → 펼친 뒤 `joint1~4` 의 `<limit>` 을 위 값으로 다시 고쳐야 한다.

## 다시 만들기 (원본 xacro 를 고쳤을 때)

ROS 2 Lyrical 이 있는 PC 면:

```bash
D=$PWD; rm -rf /tmp/p && cp -r $D /tmp/p && cd /tmp/p &&
grep -rlF '$(find turtlebot3_manipulation_description)' urdf ros2_control gazebo | xargs sed -i 's#\$(find turtlebot3_manipulation_description)#/tmp/p#g'
source /opt/ros/lyrical/setup.bash && xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > $D/urdf/turtlebot3_manipulation.urdf
```

ROS 가 없으면 도커로:

```bash
docker run --rm -v $PWD:/w ros:lyrical bash -c '
  apt-get update -qq && apt-get install -y -qq ros-lyrical-xacro >/dev/null && source /opt/ros/lyrical/setup.bash &&
  cp -r /w /tmp/p && cd /tmp/p && grep -rl "\$(find turtlebot3_manipulation_description)" urdf ros2_control gazebo |
  xargs sed -i "s#\$(find turtlebot3_manipulation_description)#/tmp/p#g" &&
  xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > /w/urdf/turtlebot3_manipulation.urdf'
```

`project3_cameras:=true` 를 빼면 순정 카메라 배치(차체 위 D435)로 펼쳐진다. 펼친 뒤 위 "손으로 고친 곳" 을 다시 적용한다.
