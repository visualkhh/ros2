# turtlebot3_manipulation_description

ROBOTIS TurtleBot3 Manipulation(Waffle Pi + OpenMANIPULATOR-X) + **프로젝트 3 카메라 구성(`project3_cameras:=true`)**:
- RealSense **D435 는 손목(link5)** 의 3D 프린트 브라켓 위 (조립도: `waffle-mpx-lyrical/design/project3/wrist_assembly.png`, 앞쪽 아래 30° 숙임).
- **Pi 카메라는 차체 3층 윗면 앞쪽**에, 순정 브라켓을 뒤집어 아래를 보게 달았다 (`pi_camera_link`). 위치·각도는 메시(`base.stl`: 3층 윗면 z=0.0915, 앞 끝 x=0.068)로 잡은 **추정값**이라 장착 뒤 실측해서 `urdf/project3_cameras.xacro` 맨 위의 `pi_mount_xyz` · `pi_mount_pitch` 를 고친다.
- 관절 한계도 프로젝트 3 용이다 (joint2 ≤ 1.12 · joint3 ≤ 0.25 · joint4 -1.30~0.35). 한계 안에서 손목 카메라와 팔·차체의 접촉은 없고, 차체 Pi 카메라는 팔이 앞으로 기울면 link4·link5 와 닿는다.
원본: `waffle-mpx-lyrical/turtlebot3_manipulation_description` (xacro·메시를 그대로 복사). **예외**: `urdf/project3_cameras.xacro` 의 Pi 카메라 마운트(`pi_mount_*`)는 이 프로젝트에서 따로 고쳤다.
`srdf/` 는 같은 변경에 맞춰 `d435_mount`·`base_link↔camera_link` 쌍을 빼고 `pi_camera_link`·`wrist_bracket` 인접 쌍을 넣었다 (원본 `move_group.launch.py` 가 실행 때 하는 일).

- `urdf/turtlebot3_manipulation.urdf`: 원본 xacro를 ROS 2 Lyrical `xacro`로 펼친 것 (`use_sim:=true project3_cameras:=true`).
  srf의 URDF 파서는 xacro 매크로를 풀지 않으므로 이 파일을 쓴다.
- 메시 경로는 `package://turtlebot3_manipulation_description/meshes/...` → 이 폴더 기준.

다시 만들기 (원본 xacro를 고쳤을 때). ROS Lyrical 이 있는 PC 면 Docker 없이:

```bash
D=$PWD; rm -rf /tmp/p && cp -r $D /tmp/p && cd /tmp/p &&
grep -rlF '$(find turtlebot3_manipulation_description)' urdf ros2_control gazebo | xargs sed -i 's#\$(find turtlebot3_manipulation_description)#/tmp/p#g'
source /opt/ros/lyrical/setup.bash && xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > $D/urdf/turtlebot3_manipulation.urdf
```

Docker 로 (옛 방식, `project3_cameras:=true` 를 붙여야 한다):

```bash
docker run --rm -v $PWD:/w ros:lyrical bash -c '
  apt-get update -qq && apt-get install -y -qq ros-lyrical-xacro >/dev/null && source /opt/ros/lyrical/setup.bash &&
  cp -r /w /tmp/p && cd /tmp/p && grep -rl "\$(find turtlebot3_manipulation_description)" urdf ros2_control gazebo |
  xargs sed -i "s#\$(find turtlebot3_manipulation_description)#/tmp/p#g" &&
  xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > /w/urdf/turtlebot3_manipulation.urdf'
```
