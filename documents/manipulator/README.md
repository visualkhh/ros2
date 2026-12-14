# 매니퓰레이터 (팔)

**기준 문서: <https://docs.robotis.com/docs/systems/openmanipulator_x/overview/>** (ROBOTIS OpenMANIPULATOR-X) — 4축 + 그리퍼, 손목 roll 없음. 조립·배선·소프트웨어는 이 문서에 맞춘다.

## 연결 (2026-11-19)

- OpenCR의 **3번째 핀(포트)** 에 꽂음 — 정확히 어느 커넥터(Dynamixel TTL 3번 / 전원 / 확장 핀)인지는 실제 확인 후 여기에 적을 것.
- 펌웨어 `tb3_wheels`에 팔 구동(`A`·`AT`·`AR` 명령, `M`·`F` 상태)을 추가했고 **OpenCR에 업로드·실행 확인**했다. [firmware/opencr](../../firmware/opencr/README.md)
- C++ srf-examples `default-ws`가 `M`/`F`를 파싱해 ros2_control `OpenCrSystem` state interface로 넣고,
  `joint_state_broadcaster`가 `joint_states`를 발행한다. 팔 명령은 `joint_trajectory_controller`가
  `FollowJointTrajectory` 액션으로 받아 `OpenCrSystem` command interface → `A`로 보낸다.
  수동 `arm_joint_command`는 `forward_command_controller`가 활성일 때 같은 경로를 쓴다.
  URDF는 `srf-examples/default-ws/engine/description/urdf/turtlebot3_real.urdf`.

## joint1 영점을 뒤로 (2026-12-09)

[joint1-rear-zero.md](joint1-rear-zero.md) — joint1 0 = 몸 뒤 (±162°): Homing Offset −28 + Extended Position 모드 + 펌웨어 바퀴 정리, 위자드 켜는 법 · OpenCR `usb_to_dxl` · 되돌리기.

## 할 일

- [x] ROBOTIS 문서의 배선·전원·Dynamixel ID/보레이트 확인 (ID 11~15 응답, ID16 없음)
- [x] 팔 서보 ID 11~15 (joint1~4=11~14, gripper=15) · 펌웨어 업로드
- [ ] 관절 부호(`ARM_DIR`)·그리퍼 전류 실측 (현재 모두 +1)
- [x] Pi C++: `M`·`F` 파싱 / `A` 전송, `joint_states`·`arm_joint_command`
- [x] ros2_control: `OpenCrSystem` hardware plugin, `controller_manager`, JSB/JTC/forward controller
- [x] MoveIt: `move_group` + kinematics/planner/controller_manager 플러그인
- [ ] Viz 팔 슬라이더/그리퍼 UI
