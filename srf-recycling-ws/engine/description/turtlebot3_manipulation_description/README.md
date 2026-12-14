# turtlebot3_manipulation_description

The robot's body model: ROBOTIS TurtleBot3 Waffle Pi + OpenMANIPULATOR-X + **wrist RealSense D435** + **front Pi camera on the chassis**.
The goal is for the engine, simulator and viz to use **the same body information (joints · links · camera poses · collision shapes)**, so TF, arm planning and camera projection match between the real robot and the simulator.

## Who uses it

| File | Used by |
|---|---|
| `urdf/turtlebot3_manipulation.urdf` | Engine `robot_state_publisher` (TF); simulator robot · camera rendering · data tools; viz (draws the robot from the `robot_description` published by `robot_state_publisher` + meshes) — the path is baked in at build time as `SRF_RECYCLING_WS_URDF_PATH` and can be overridden on the real robot with `--urdf` |
| `srdf/turtlebot3_manipulation.srdf` | Simulator arm collision checking (`simulator/robot/arm_collision.cpp`) — the table of always-touching link pairs to exclude |
| `meshes/` | `package://turtlebot3_manipulation_description/meshes/...` in the URDF → relative to this folder |
| `urdf/*.xacro`, `ros2_control/`, `gazebo/`, `package.xml` | Source xacro (see "Regenerating" below). The engine does not read them |

srf's URDF parser does not expand xacro macros, so a single expanded `.urdf` is used.

## Body layout (per the expanded URDF)

| Part | Links · joints | Details |
|---|---|---|
| Chassis | `base_footprint` → `base_link` (+0.010 m) | Origin at the wheel axle. The 0.266 × 0.266 m collision box sits at x = −0.064 (hence the Nav2 footprint of 0.069 front · 0.197 rear) |
| Wheels | `wheel_left_joint` · `wheel_right_joint` | y = ±0.144. The engine uses the measured separation 0.287 m · radius 0.033 m (`engine/run.cpp:73-74`) |
| Lidar | `base_scan` | (−0.024, 0, 0.122) from base_link |
| IMU | `imu_link` | (0, 0, 0.068) |
| Arm | `link1` (−0.092, 0, 0.091 from base_link) → `joint1~4` → `end_effector_link` | joint1~3 ±π, joint4 −1.79 ~ 2.04 rad (same as the engine's `kArmLower/Upper`) |
| Gripper | `gripper_left_joint` (+ `gripper_right_joint` mimic) | −0.010 ~ 0.019 m (per finger) |
| Wrist D435 | `link5` → `wrist_bracket` → `camera_*` | On a 3D-printed bracket, tilted 30° (0.5236 rad) forward and down. The engine uses frames `camera_color_optical_frame` · `camera_depth_optical_frame` |
| Pi camera | `base_link` → `pi_camera_link` (0.073, −0.011, 0.0468) → `pi_camera_optical_frame` | The stock bracket is flipped and hung at the front of the chassis's third layer, facing **straight ahead** (pitch 0). Its visual is the `pi_camera_bracket` mesh |

The Pi camera pose is an **estimate** taken from the mesh (`base.stl`). After measuring it, update both `pi_mount_xyz` · `pi_mount_pitch` at the top of `urdf/project3_cameras.xacro` and `pi_mount_joint` in the expanded URDF.

## Meshes

| Folder | Contents |
|---|---|
| `meshes/turtlebot3_waffle_pi/` | Chassis · wheels. `base_project3.stl` = chassis without the stock Pi camera bracket |
| `meshes/open_manipulator_x/` | Arm links · gripper |
| `meshes/mount/` | Wrist bracket (`project3_wrist.stl` · `project3_link5.stl` · `project3_hardware.stl`), flipped Pi camera bracket (`project3_pi_bracket.stl`), D435 body |
| `meshes/make_project3_pi_bracket.py` | Builds the flipped Pi bracket mesh from `base.stl` |

## Hand edits in the expanded URDF — beware when regenerating

The **arm joint limits in the expanded `urdf/turtlebot3_manipulation.urdf` differ from the xacro**. The real robot's driving and stowed poses (joint2 −118.6° etc.) lie outside ROBOTIS's default limits, so in the expanded file joint1~3 were relaxed to ±π, and only joint4 was kept at −1.79 ~ 2.04 so the gripper does not hit the forearm (same values as the engine's `engine/nodes/mission/mission_policy.hpp:25-26`). The xacro (`urdf/open_manipulator_x.urdf.xacro`) still has the old limits.

So re-expanding from xacro as below **reverts the joint limits** → after expanding, re-edit the `<limit>` of `joint1~4` to the values above.

## Regenerating (after editing the source xacro)

On a PC with ROS 2 Lyrical:

```bash
D=$PWD; rm -rf /tmp/p && cp -r $D /tmp/p && cd /tmp/p &&
grep -rlF '$(find turtlebot3_manipulation_description)' urdf ros2_control gazebo | xargs sed -i 's#\$(find turtlebot3_manipulation_description)#/tmp/p#g'
source /opt/ros/lyrical/setup.bash && xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > $D/urdf/turtlebot3_manipulation.urdf
```

Without ROS, use Docker:

```bash
docker run --rm -v $PWD:/w ros:lyrical bash -c '
  apt-get update -qq && apt-get install -y -qq ros-lyrical-xacro >/dev/null && source /opt/ros/lyrical/setup.bash &&
  cp -r /w /tmp/p && cd /tmp/p && grep -rl "\$(find turtlebot3_manipulation_description)" urdf ros2_control gazebo |
  xargs sed -i "s#\$(find turtlebot3_manipulation_description)#/tmp/p#g" &&
  xacro urdf/turtlebot3_manipulation.urdf.xacro use_sim:=true project3_cameras:=true > /w/urdf/turtlebot3_manipulation.urdf'
```

Without `project3_cameras:=true` it expands with the stock camera layout (D435 on top of the chassis). After expanding, reapply the "hand edits" above.
