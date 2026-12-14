#include "robot/waffle_pi_arm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <sstream>
#include <utility>
#include <vector>

#include "srf/tf/math.hpp"

#include "robot/arm_collision.hpp"
#include "world/recycling_world.hpp"
#include "robot/urdf_robot_visualizer.hpp"

namespace srf_recycling_ws::sim {

namespace msgs = srf::msgs;
namespace tfmath = srf::tfmath;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

std::pair<double, double> wheel_speeds(const msgs::Twist& command, double wheel_radius,
                                       double separation) {
  const double half = separation / 2.0;
  return {(command.linear.x - command.angular.z * half) / wheel_radius,
          (command.linear.x + command.angular.z * half) / wheel_radius};
}

}  // namespace

WafflePiArm::WafflePiArm(bool noisy, std::optional<std::uint32_t> seed,
                         std::string urdf_path, std::string srdf_path)
    : noisy_(noisy), rng_(seed ? *seed : std::random_device{}()), urdf_path_(urdf_path) {
  radius = kBodyRadius;
  height = kBodyHeight;
  mass = 1.8;
  friction = 0.3;
  movable = false;
  body = "base_footprint";  // 3D 물리에서 이 로봇의 뿌리 몸 (attach_physics)

  if (urdf_path.empty()) {
    return;
  }
  std::ifstream stream(urdf_path);
  if (!stream) {
    std::fprintf(stderr, "[waffle_pi_arm] URDF를 읽지 못했다: %s\n", urdf_path.c_str());
    return;
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  try {
    visualizer_ = std::make_unique<UrdfRobotVisualizer>(buffer.str());
  } catch (const std::exception& error) {
    std::fprintf(stderr, "[waffle_pi_arm] URDF visual 파싱 실패: %s\n", error.what());
  }
  if (!srdf_path.empty()) {
    try {
      collision_ = std::make_unique<ArmCollision>(urdf_path, srdf_path);
    } catch (const std::exception& error) {
      std::fprintf(stderr, "[waffle_pi_arm] 충돌 모델을 만들지 못했다 (충돌 없이 돈다): %s\n", error.what());
    }
  }
}

WafflePiArm::~WafflePiArm() {
  if (robot_spec_ != nullptr) mj_deleteSpec(robot_spec_);
}

// URDF 를 MuJoCo 몸으로 (srf::simulator::Physics 의 spec 에 붙인다).
//   충돌 형상·질량·관절·한계는 URDF 그대로. URDF 에 없는 실물 값만 여기서 넣는다:
//   - 바퀴: 속도 모터 (Dynamixel XM430-W210, 정지 토크 3.0 Nm), 고무 마찰
//   - 볼 캐스터 2개: 구, 마찰 거의 없음 (URDF 는 작은 상자)
//   - 팔 관절: 위치 모터 (XM430-W350, 4.1 Nm), 그리퍼 손가락 2개: 위치 모터 + 힘 한도 — 물체에 닿으면 그 폭에서 멈춘다
//   - base_link 무게 중심: URDF 는 바퀴 축(0,0,0) 으로 적혀 있어 앞으로 넘어진다 → 몸체 상자 가운데 (-0.064, 0, 0.047)
void WafflePiArm::attach_physics(srf::simulator::Physics& physics) {
  attached_ = true;
  std::ifstream stream(urdf_path_);
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  std::string urdf = buffer.str();
  const std::string package = "package://turtlebot3_manipulation_description/";
  const std::string root = urdf_path_.substr(0, urdf_path_.rfind("/urdf/")) + "/";
  for (std::size_t at = urdf.find(package); at != std::string::npos; at = urdf.find(package, at)) {
    urdf.replace(at, package.size(), root);
  }
  if (const std::size_t robot = urdf.find("<robot"); robot != std::string::npos) {
    urdf.insert(urdf.find('>', robot) + 1,
                "<mujoco><compiler strippath=\"false\" discardvisual=\"true\" fusestatic=\"false\" balanceinertia=\"true\"/></mujoco>");
  }
  char error[1024] = "";
  robot_spec_ = mj_parseXMLString(urdf.c_str(), nullptr, error, sizeof(error));
  if (robot_spec_ == nullptr) {
    std::fprintf(stderr, "[waffle_pi_arm] MuJoCo URDF 파싱 실패: %s\n", error);
    return;
  }
  mjsBody* base = mjs_findBody(robot_spec_, "base_footprint");
  if (base == nullptr) {
    std::fprintf(stderr, "[waffle_pi_arm] URDF 에 base_footprint 가 없다\n");
    return;
  }
  // 자유 관절에는 이름을 붙인다 — 다시 컴파일할 때 상태를 관절 이름으로 옮긴다 (이름이 없으면 원점으로 돌아가 겹쳐 튄다)
  mjs_setString(mjs_addFreeJoint(base)->name, "base_footprint_free");
  if (mjsBody* base_link = mjs_findBody(robot_spec_, "base_link")) {
    base_link->ipos[0] = -0.064;
    base_link->ipos[1] = 0.0;
    base_link->ipos[2] = 0.047;
  }
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_GEOM); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsGeom* g = mjs_asGeom(e);
    g->contype = srf::simulator::kRobotContype;
    g->conaffinity = srf::simulator::kRobotConaffinity;
    g->group = srf::simulator::kRobotGroup;
    g->condim = 3;
    g->friction[0] = 0.6;
  }
  const auto first_geom = [&](const char* link) -> mjsGeom* {
    mjsBody* b = mjs_findBody(robot_spec_, link);
    return b ? mjs_asGeom(mjs_firstChild(b, mjOBJ_GEOM, false)) : nullptr;
  };
  for (const char* wheel : {"wheel_left_link", "wheel_right_link"}) {
    if (mjsGeom* g = first_geom(wheel)) g->friction[0] = 1.0;  // 고무 바퀴 · 카펫
  }
  for (const char* caster : {"caster_back_right_link", "caster_back_left_link"}) {
    if (mjsGeom* g = first_geom(caster)) {
      g->type = mjGEOM_SPHERE;
      g->size[0] = 0.0049;  // 캐스터 링크 아래 끝이 바닥에 닿는다 (URDF 상자 아래면과 같다)
      g->friction[0] = 0.001;
      g->friction[1] = g->friction[2] = 0.0;
    }
  }
  // 손가락 충돌: 메시 (gripper_*_palm.stl) 는 MuJoCo 가 볼록 껍질로 바꾼다 — 가장 안쪽이 끝이 아니라 뿌리 (x 0, y −12 mm) 라 껍질의 안쪽 면이
  //   뿌리에서 끝으로 벌어지는 쐐기가 됐고, 끝으로 쥔 원통 (캔 · 페트) 이 경사를 타고 손끝 밖으로 빠졌다 (사용자 2026-12-13: 잡았다가 놓친다).
  //   → 메시는 충돌에서 빼고 (보이는 모양은 그대로), 실제로 물체에 닿는 손가락 끝 (x 35 ~ 65 mm) 의 안쪽 면 (y = 0, 서로 마주 본다) 에 평평한 상자 패드를 둔다
  for (const auto& [finger, inward] : {std::pair{"gripper_left_link", 1.0}, std::pair{"gripper_right_link", -1.0}}) {
    mjsBody* body = mjs_findBody(robot_spec_, finger);
    if (mjsGeom* g = first_geom(finger)) g->contype = g->conaffinity = 0;
    if (body == nullptr) continue;
    mjsGeom* pad = mjs_addGeom(body, nullptr);
    pad->type = mjGEOM_BOX;
    pad->size[0] = 0.015, pad->size[1] = 0.004, pad->size[2] = 0.012;  // 길이 30 · 두께 8 · 높이 24 mm
    pad->pos[0] = 0.050, pad->pos[1] = inward * 0.004, pad->pos[2] = 0.0;  // 안쪽 면이 y = 0 (왼쪽은 +y 쪽으로 두께, 오른쪽은 −y)
    pad->contype = srf::simulator::kRobotContype;
    pad->conaffinity = srf::simulator::kRobotConaffinity;
    pad->group = srf::simulator::kRobotGroup;
    pad->condim = 4;  // 비틀림 마찰까지 — 쥔 물체가 손가락 사이에서 돌지 않게
    pad->friction[0] = 1.0;
    pad->friction[1] = 0.01;
    pad->solref[0] = 0.005;  // 단단한 접촉 (기본 0.02 는 물러서 조이면 파고들었다가 튕겨 낸다)
    pad->mass = 0.0;
    pad->density = 0.0;
  }
  for (mjsElement* e = mjs_firstElement(robot_spec_, mjOBJ_JOINT); e != nullptr; e = mjs_nextElement(robot_spec_, e)) {
    mjsJoint* j = mjs_asJoint(e);
    if (j->type == mjJNT_FREE) continue;
    j->armature = 0.01;  // 감속기를 거친 모터 회전자 관성
    j->damping = 0.05;
    // URDF effort="1" 을 MuJoCo 는 관절 토크 한도로 읽는다 (1 N·m 이면 팔이 제 무게도 못 든다). 한도는 모터 (실물 값) 에만 둔다
    j->actfrclimited = mjLIMITED_FALSE;
  }
  // 관절 범위: URDF 의 joint2~4 상한(1.12 · 0.25 · 0.35)과 joint4 하한(-1.30)은 바닥 집기 계획용 (xacro floor_pick — MoveIt 이 쓴다).
  //   srf 엔진은 관절 명령을 그 범위로 자르지 않으니 실물 팔은 기계 범위 (xacro floor_pick=false 값) 까지 간다 → 물리도 기계 범위
  const auto range = [&](const char* name, double lower, double upper) {
    if (mjsJoint* j = mjs_asJoint(mjs_findElement(robot_spec_, mjOBJ_JOINT, name))) {
      j->range[0] = lower;
      j->range[1] = upper;
    }
  };
  // 실기 · 엔진 URDF 와 같게 (대역은 진짜와 1:1): joint1~3 ±180° (사용자 2026-12-10 — ROBOTIS 기본 한계가 실기 주행 자세 joint2 −118.6° · 수납 joint3 87.5° 를 잘랐다),
  //   joint4 는 ROBOTIS 원래 −102.6° ~ 117° (넘으면 그리퍼가 팔뚝에 닿는다, 2026-12-11). 시뮬만 예전 joint3 −54° ~ 79° 로 묶여 있어
  //   엔진이 낸 자세 (joint3 −0.95 rad 아래) 를 팔이 못 따라가 멈췄다 — 집기 벤치 stuck 이 거의 다 joint3 −0.948 에 붙어 있었다 (2026-12-13)
  range("joint2", -kPi, kPi);
  range("joint3", -kPi, kPi);
  range("joint4", -kPi * 0.57, kPi * 0.65);
  // 그리퍼 손가락: URDF 그대로 −10 ~ 19 mm 를 단단히 (사용자 2026-12-14). 기본 한계 (solref 0.02) 는 물러서 쥐는 힘에 −15 mm 까지 넘어갔다 —
  //   두 손가락이 엇갈려 종이팩 속심 안에 들어가고, 열어도 (10 N) 접촉이 손가락을 붙잡아 종이팩이 안 떨어졌다
  for (const char* name : {"gripper_left_joint", "gripper_right_joint"}) {
    if (mjsJoint* j = mjs_asJoint(mjs_findElement(robot_spec_, mjOBJ_JOINT, name))) {
      j->limited = mjLIMITED_TRUE;
      j->range[0] = -0.010;
      j->range[1] = 0.019;
      j->solref_limit[0] = 0.005;  // 패드 · 속심 접촉과 같은 단단함
      j->solimp_limit[0] = 0.99, j->solimp_limit[1] = 0.999;
    }
  }

  mjsFrame* frame = mjs_addFrame(physics.world_body(), nullptr);
  frame->pos[0] = pose.x;
  frame->pos[1] = pose.y;
  frame->quat[0] = std::cos(pose.theta / 2.0);
  frame->quat[3] = std::sin(pose.theta / 2.0);
  if (mjs_attachBody(frame, base, "", "") == nullptr) {
    std::fprintf(stderr, "[waffle_pi_arm] MuJoCo: 로봇을 붙이지 못했다: %s\n", mjs_getError(physics.spec()));
    return;
  }
  mjSpec* spec = physics.spec();
  const auto motor = [spec](const char* name, const char* joint, double kp, double kv, double force) {
    mjsActuator* a = mjs_addActuator(spec, nullptr);
    mjs_setString(a->name, name);
    mjs_setString(a->target, joint);
    a->trntype = mjTRN_JOINT;
    a->gaintype = mjGAIN_FIXED;
    a->biastype = mjBIAS_AFFINE;
    a->gainprm[0] = kp > 0.0 ? kp : kv;  // 위치 모터: kp·(목표 - q) - kv·q̇,  속도 모터: kv·(목표 - q̇)
    a->biasprm[0] = 0.0;
    a->biasprm[1] = -kp;
    a->biasprm[2] = -kv;
    a->forcelimited = 1;
    a->forcerange[0] = -force;
    a->forcerange[1] = force;
  };
  motor("wheel_left", "wheel_left_joint", 0.0, 2.0, kWheelStallTorque);
  motor("wheel_right", "wheel_right_joint", 0.0, 2.0, kWheelStallTorque);
  for (const char* joint : {"joint1", "joint2", "joint3", "joint4"}) motor(joint, joint, kArmKp, kArmKv, kArmStallTorque);
  motor("gripper_left", "gripper_left_joint", kGripKp, kGripKv, kGripForce);
  motor("gripper_right", "gripper_right_joint", kGripKp, kGripKv, kGripForce);
  physics.changed();
}

void WafflePiArm::set_command(const msgs::Twist& command) {
  std::lock_guard<std::mutex> lock(command_mutex_);
  command_ = command;
}

msgs::Twist WafflePiArm::command() const {
  std::lock_guard<std::mutex> lock(command_mutex_);
  return command_;
}

void WafflePiArm::tick(double time, double dt) {
  if (dt <= 0.0) {
    return;
  }
  srf::simulator::Physics* physics = world != nullptr ? world->physics() : nullptr;
  if (physics != nullptr && !attached_) attach_physics(*physics);
  msgs::Twist command;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command = command_;
  }
  // 바퀴: 차동 구동 목표 속도 → 바퀴 속도 모터 (실제로 얼마나 굴렀나·미끄러졌나는 물리가 정한다)
  const auto [left_target, right_target] = wheel_speeds(command, kWheelRadius, kWheelSeparation);

  std::array<double, 5> arm_target{};
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    auto& position = manual_ ? manual_position_ : controller_position_;
    const auto& target = manual_ ? manual_target_ : controller_target_;
    auto next = position;
    if (manual_) {
      step_towards(next, target, dt);
    } else {
      next = target;
    }
    move_arm(position, next);  // 자기 몸에 닿는 명령은 멈춘다 (물리에서 로봇끼리는 부딪히지 않는다)
    arm_target = position;
  }
  if (physics == nullptr) {  // 물리 없는 월드 (도구·단위 시험): 명령한 곳에 그대로 있다
    std::lock_guard<std::mutex> lock(arm_mutex_);
    measured_ = arm_target;
  }
  if (physics != nullptr && physics->model() != nullptr && std::getenv("SIM_DEBUG_GRASP") != nullptr) {  // DEBUG grasp
    // 닫히거나 열기 시작하면 3 s 동안 0.25 s 마다: 그리퍼 명령·실제 (왼 · 오른), 손끝, 가까운 물체 높이·쥠 (열어도 낀 종이팩 2026-12-14)
    static double last_grip = 1.0, until = -1.0, next = 0.0;
    if ((last_grip >= 0.0) != (arm_target[4] >= 0.0)) {
      until = time + 3.0;
      next = time;
    }
    last_grip = arm_target[4];
    if (time <= until && time >= next) {
      next = time + 0.25;
      const auto tip = physics->body_pose(physics->body("end_effector_link"));
      const mjModel* mm = physics->model();
      const int rj = mj_name2id(mm, mjOBJ_JOINT, "gripper_right_joint");
      std::fprintf(stderr, "[DEBUG grasp] t+%.2f 명령 %.4f 실제 %.4f 오른 %.4f 힘 %.1f 손끝 (%.3f,%.3f,%.3f)", 3.0 - (until - time), arm_target[4], measured_[4],
                   rj >= 0 ? physics->data()->qpos[mm->jnt_qposadr[rj]] : 0.0, effort_[4], tip.x, tip.y, tip.z);
      for (auto& o : world->objects()) {
        if (o && o->graspable && std::hypot(o->pose.x - tip.x, o->pose.y - tip.y) < 0.2)
        {
          std::fprintf(stderr, " | 물체 (%.3f,%.3f,z%.3f) 쥠 %d", o->pose.x, o->pose.y, o->z, o->held);
          if (arm_target[4] >= 0.0 && o->z > 0.03) {  // 열었는데 떠 있다: 무엇에 닿아 있나 (로봇 몸 이름 · 껍질/속심 · 파고든 깊이)
            const mjModel* mm = physics->model();
            const mjData* dd = physics->data();
            const int ob = physics->body(o->body);
            for (int c = 0; c < dd->ncon; ++c) {
              const mjContact& con = dd->contact[c];
              int side[2];
              for (int k = 0; k < 2; ++k)
                side[k] = con.geom[k] >= 0 ? mm->geom_bodyid[con.geom[k]] : con.flex[k] >= 0 ? mm->body_parentid[mm->flex_nodebodyid[mm->flex_nodeadr[con.flex[k]]]] : -1;
              const int mine = side[0] == ob ? 1 : side[1] == ob ? 0 : -1;
              if (mine < 0) continue;
              const char* other = side[mine] >= 0 ? mj_id2name(mm, mjOBJ_BODY, side[mine]) : "?";
              std::fprintf(stderr, " [닿음 %s %s %.1fmm]", other ? other : "?", con.flex[1 - mine] >= 0 ? "껍질" : "속심", con.dist * 1000);
            }
          }
        }
      }
      std::fprintf(stderr, "\n");
    }
  }
  if (physics != nullptr && physics->model() != nullptr) {
    mjData* d = physics->data();
    const auto set = [&](const char* name, double value) {
      if (const int id = physics->actuator(name); id >= 0) d->ctrl[id] = value;
    };
    set("wheel_left", left_target);
    set("wheel_right", right_target);
    // 팔: 실기 XM430 처럼 목표로 바로 뛰지 않고 프로파일 (최대 속도·가속) 로 간 목표를 모터에 준다
    const char* joints[4] = {"joint1", "joint2", "joint3", "joint4"};
    for (std::size_t i = 0; i < 4; ++i) {
      if (!profiled_) {
        const int j = physics->joint(joints[i]);
        profile_q_[i] = j >= 0 ? d->qpos[physics->model()->jnt_qposadr[j]] : arm_target[i];
        profile_v_[i] = 0.0;
      }
      const double error = arm_target[i] - profile_q_[i];
      const double want = std::clamp(std::copysign(std::sqrt(2.0 * kArmProfileAccel * std::abs(error)), error),
                                     -kArmProfileVelocity, kArmProfileVelocity);  // 이 속도면 감속해서 딱 선다
      profile_v_[i] += std::clamp(want - profile_v_[i], -kArmProfileAccel * dt, kArmProfileAccel * dt);
      if (profile_v_[i] * error >= 0.0 && std::abs(error) <= std::abs(profile_v_[i]) * dt) {
        profile_q_[i] = arm_target[i];  // 이번 step 에 닿는다
        profile_v_[i] = 0.0;
      } else {
        profile_q_[i] += profile_v_[i] * dt;
      }
      set(joints[i], profile_q_[i]);
    }
    profiled_ = true;
    set("gripper_left", arm_target[4]);
    set("gripper_right", arm_target[4]);
  }

  camera_accum_ += dt;
  if (camera_accum_ + 1e-12 >= kCameraPeriod) {
    camera_accum_ = std::fmod(camera_accum_, kCameraPeriod);  // 0 으로 되돌리면 스텝 (2 ms) 만큼씩 늦어 29.4 Hz 였다
    if (camera_callback_) {
      camera_callback_(time);
    }
  }

  imu_accum_ += dt;
  if (imu_accum_ + 1e-12 >= kImuPeriod) {
    const double imu_dt = imu_accum_;
    imu_accum_ = 0.0;
    sample_imu(time, imu_dt);
  }
  scan_accum_ += dt;
  if (scan_accum_ + 1e-12 >= kScanPeriod) {
    scan_accum_ = 0.0;
    sample_scan(time);
  }
}

// 물리 한 step 뒤: 몸 자세 · 바퀴 엔코더 · 관절 · 모터 힘 · 무엇을 쥐었나 (손가락 둘 다 닿은 물체)
void WafflePiArm::sync(const srf::simulator::Physics& physics) {
  srf::simulator::WorldObject::sync(physics);
  const mjModel* m = physics.model();
  const mjData* d = physics.data();
  if (m == nullptr) return;
  const auto joint_q = [&](const char* name) {
    const int j = physics.joint(name);
    return j >= 0 ? d->qpos[m->jnt_qposadr[j]] : 0.0;
  };
  const auto joint_v = [&](const char* name) {
    const int j = physics.joint(name);
    return j >= 0 ? d->qvel[m->jnt_dofadr[j]] : 0.0;
  };
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_position_ = joint_q("wheel_left_joint");
    right_position_ = joint_q("wheel_right_joint");
    left_velocity_ = joint_v("wheel_left_joint");
    right_velocity_ = joint_v("wheel_right_joint");
    // 몸의 실제 속도 (IMU): 자유 관절 속도 — 선속도는 월드, 각속도는 몸 기준
    const int root = physics.body("base_footprint");
    if (const int j = root >= 0 ? m->body_jntadr[root] : -1; j >= 0) {
      const mjtNum* v = d->qvel + m->jnt_dofadr[j];
      last_linear_velocity_ = v[0] * std::cos(pose.theta) + v[1] * std::sin(pose.theta);
      last_angular_velocity_ = v[5];
    }
  }
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    const char* names[5] = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    const char* motors[5] = {"joint1", "joint2", "joint3", "joint4", "gripper_left"};
    for (std::size_t i = 0; i < 5; ++i) {
      measured_[i] = joint_q(names[i]);
      arm_velocity_[i] = joint_v(names[i]);
      const int a = physics.actuator(motors[i]);
      effort_[i] = a >= 0 ? d->actuator_force[a] : 0.0;
    }
  }
  // 쥐었나: 두 손가락이 다 닿은 물체. 상판에 실렸나: 몸통 위(8 cm 넘게)에 닿은 물체
  const int left = physics.body("gripper_left_link"), right = physics.body("gripper_right_link");
  const int base_link = physics.body("base_link");
  std::map<int, std::pair<bool, bool>> fingers;
  std::set<int> on_deck;
  // 접촉한 몸: geom 이면 그 몸, 물품 껍질 (flex, 노드로 움직임) 이면 노드의 부모 = 물품 몸
  const auto contact_body = [&](const mjContact& con, int side) {
    if (con.geom[side] >= 0) return m->geom_bodyid[con.geom[side]];
    const int f = con.flex[side];
    if (f < 0 || m->flex_nodenum[f] == 0) return -1;
    return m->body_parentid[m->flex_nodebodyid[m->flex_nodeadr[f]]];
  };
  for (int c = 0; c < d->ncon; ++c) {
    const int b1 = contact_body(d->contact[c], 0), b2 = contact_body(d->contact[c], 1);
    for (const auto& [mine, other] : {std::pair{b1, b2}, std::pair{b2, b1}}) {
      if (mine == left) fingers[other].first = true;
      if (mine == right) fingers[other].second = true;
      if (mine == base_link) on_deck.insert(other);
    }
  }
  const auto* was_held = held_;
  held_ = nullptr;
  if (world != nullptr) {
    for (auto& object : world->objects()) {
      if (!object || object.get() == this || object->body.empty() || !object->graspable) continue;
      const int id = physics.body(object->body);
      const auto f = fingers.find(id);
      object->held = f != fingers.end() && f->second.first && f->second.second;
      object->on_robot = !object->held && on_deck.count(id) > 0 && object->z > 0.08;
      if (object->held) held_ = object.get();
    }
  }
  gripping_ = held_ != nullptr;
  if (std::getenv("SIM_DEBUG_GRASP") != nullptr && held_ != nullptr) {  // DEBUG hold: 쥔 동안 1 s 마다 손가락이 쥔 것에 가장 깊이 파고든 깊이 (열어도 안 떨어진 종이팩, 2026-12-14)
    static double next_print = 0.0;
    if (d->time >= next_print) {
      next_print = d->time + 1.0;
      const int ob = physics.body(held_->body);
      double deepest = 0.0;
      for (int c = 0; c < d->ncon; ++c) {
        const int b1 = contact_body(d->contact[c], 0), b2 = contact_body(d->contact[c], 1);
        if ((b1 == ob && (b2 == left || b2 == right)) || (b2 == ob && (b1 == left || b1 == right))) deepest = std::min(deepest, d->contact[c].dist);
      }
      std::fprintf(stderr, "[DEBUG hold] 쥔 중 t=%.1f 그리퍼 %.4f 힘 %.1f 가장 깊이 %.1f mm 관절 %.2f %.2f %.2f %.2f\n", d->time, measured_[4], effort_[4], deepest * 1000, measured_[0], measured_[1],
                   measured_[2], measured_[3]);
    }
  }
  if (std::getenv("SIM_DEBUG_GRASP") != nullptr && was_held != held_) {  // DEBUG grasp: 쥠·놓침 순간
    const auto tip = physics.body_pose(physics.body("end_effector_link"));
    std::fprintf(stderr, "[DEBUG hold] %s t=%.2f 손끝 (%.3f,%.3f,%.3f) 그리퍼 %.4f 관절 %.2f %.2f %.2f %.2f\n", held_ ? "쥠" : "놓침", d->time, tip.x, tip.y,
                 tip.z, measured_[4], measured_[0], measured_[1], measured_[2], measured_[3]);
  }
}

std::array<double, 3> WafflePiArm::tcp_world() const {
  if (const auto* physics = world != nullptr ? world->physics() : nullptr; physics != nullptr && physics->model() != nullptr) {
    const auto p = physics->body_pose(physics->body("end_effector_link"));
    return {p.x, p.y, p.z};
  }
  return {pose.x, pose.y, 0.0};
}

msgs::Pose2D WafflePiArm::scan_pose() const {
  return {pose.x + kLidarMountX * std::cos(pose.theta),
          pose.y + kLidarMountX * std::sin(pose.theta), pose.theta};
}

std::map<std::string, double> WafflePiArm::joint_positions() const {
  std::map<std::string, double> result;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    result["wheel_left_joint"] = left_position_;
    result["wheel_right_joint"] = right_position_;
  }
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    result["joint1"] = measured_[0];  // 물리에서 잰 관절 (명령이 아니라 실제로 간 곳)
    result["joint2"] = measured_[1];
    result["joint3"] = measured_[2];
    result["joint4"] = measured_[3];
    result["gripper_left_joint"] = measured_[4];
    result["gripper_right_joint"] = measured_[4];
  }
  return result;
}

double WafflePiArm::left_position() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return left_position_;
}

double WafflePiArm::right_position() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return right_position_;
}

double WafflePiArm::left_velocity() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return left_velocity_;
}

double WafflePiArm::right_velocity() const {
  std::lock_guard<std::mutex> lock(state_mutex_);
  return right_velocity_;
}

void WafflePiArm::set_scan_callback(
    std::function<void(const srf::msgs::LaserScan&)> callback) {
  scan_callback_ = std::move(callback);
}

void WafflePiArm::set_imu_callback(
    std::function<void(const srf::msgs::Imu&)> callback) {
  imu_callback_ = std::move(callback);
}

void WafflePiArm::set_camera_callback(std::function<void(double)> callback) {
  camera_callback_ = std::move(callback);
}

void WafflePiArm::sample_scan(double time) {
  const double inc = kTwoPi / kScanBeams;
  double sensor_x = pose.x + kLidarMountX * std::cos(pose.theta);
  double sensor_y = pose.y + kLidarMountX * std::sin(pose.theta);
  double sensor_z = kLidarMountHeight;
  if (const auto* physics = world != nullptr ? world->physics() : nullptr; physics != nullptr && physics->model() != nullptr) {
    const auto p = physics->body_pose(physics->body("base_scan"));  // 실제 라이다 자리 (몸이 기울면 같이)
    sensor_x = p.x;
    sensor_y = p.y;
    sensor_z = p.z;
  }
  std::vector<double> angles(static_cast<std::size_t>(kScanBeams));
  for (int i = 0; i < kScanBeams; ++i) {
    angles[static_cast<std::size_t>(i)] = pose.theta + static_cast<double>(i) * inc;
  }
  std::vector<float> hits;
  if (world != nullptr) {
    world->ray_distances(sensor_x, sensor_y, angles, sensor_z, hits);
  } else {
    hits.assign(static_cast<std::size_t>(kScanBeams), std::numeric_limits<float>::infinity());
  }
  for (auto& range : hits) {
    if (!(static_cast<double>(range) >= kScanRangeMin &&
          static_cast<double>(range) <= kScanRangeMax)) {
      range = std::numeric_limits<float>::infinity();
    }
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    truth_scan_ranges_ = hits;
    truth_scan_pose_ = {sensor_x, sensor_y, pose.theta};
  }
  msgs::LaserScan scan;
  scan.header.stamp = time;
  scan.header.frame_id = "base_scan";
  scan.angle_min = 0.0;
  scan.angle_max = kTwoPi - inc;
  scan.angle_increment = inc;
  scan.range_min = kScanRangeMin;
  scan.range_max = kScanRangeMax;
  scan.ranges = std::move(hits);
  if (scan_callback_) {
    scan_callback_(scan);
  }
}

void WafflePiArm::sample_imu(double time, double imu_dt) {
  // 여기서는 진실 IMU만 만든다. 실제 센서 잡음은 SimulatorOpenCr이 입힌다.
  const double true_linear = last_linear_velocity_;
  const double true_angular = last_angular_velocity_;
  const double forward_accel =
      imu_dt > 0.0 ? (true_linear - last_imu_linear_velocity_) / imu_dt : 0.0;
  const double lateral_accel = true_linear * true_angular;
  last_imu_linear_velocity_ = true_linear;
  const double gravity = world != nullptr ? world->gravity() : 9.81;

  msgs::Imu imu;
  imu.header.stamp = time;
  imu.header.frame_id = "imu_link";
  imu.orientation = tfmath::from_yaw(pose.theta);
  imu.angular_velocity = {0.0, 0.0, true_angular};
  imu.linear_acceleration = {forward_accel, lateral_accel, gravity};
  if (imu_callback_) {
    imu_callback_(imu);
  }
}

void WafflePiArm::set_manual_arm(bool manual) {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  if (manual_ == manual) {
    return;
  }
  manual_ = manual;
  if (manual_) {
    manual_position_ = controller_position_;
    manual_target_ = manual_position_;
  } else {
    controller_position_ = manual_position_;
    controller_target_ = controller_position_;
  }
}

bool WafflePiArm::manual_arm() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  return manual_;
}

void WafflePiArm::set_arm_target(const std::array<double, 5>& target) {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  manual_ = true;
  manual_target_ = target;
}

void WafflePiArm::set_controller_arm_target(const std::array<double, 5>& target) {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  if (!manual_) {
    for (std::size_t i = 0; i < 5; ++i) {
      if (std::isfinite(target[i])) controller_target_[i] = target[i];  // NaN = 이 관절 명령 없음 (실기 OpenCR 과 같이 그대로)
    }
  }
}

opencr_srf::ArmStatus WafflePiArm::arm_status() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  opencr_srf::ArmStatus status;
  status.position = measured_;
  status.velocity = arm_velocity_;
  // 전류(A): 모터가 내는 힘 / 토크 상수 + 대기 전류 (XM430: 약 1.8 Nm/A)
  for (std::size_t i = 0; i < 4; ++i) status.current[i] = 0.05 + std::abs(effort_[i]) / 1.8;
  // 그리퍼는 실기 (2026-12-08, 집기 13번) 처럼: 물체를 누르면 전류 한도 ~0.598 A 에 붙고, 빈손으로 끝까지 닫히면 0 A · 위치 0
  //   (실기 OpenCR 은 닫힌 그리퍼를 0.0000 으로 읽는다 — 시뮬은 -0.010 까지 내려가 "빈손 기준 < -0.008" 이 시뮬에서만 맞았다)
  status.position[4] = std::max(0.0, measured_[4]);
  //   양쪽 손가락이 같은 물체에 닿아 있으면 (물리 접촉 — 진실값 held 와 같은 판정) 한도 전류. 얇은 연성 물체 (찌그러진 페트) 를 끝까지 닫아 쥐면 손가락이 관절 한계에 걸려
  //   모터 힘이 0 에 가까워 힘만 보면 0 A 로 읽혔다 — 쥐고 있는데 "빈손" 으로 놓았다 (seed 42: 페트 held 6 번 중 6 번 오판, 2026-12-13). 실기는 물고 있으면 전류가 한도에 붙는다
  status.current[4] = (gripping_ || std::abs(effort_[4]) >= 0.5 * kGripForce) ? 0.598 : 0.0;
  status.present = true;
  return status;
}

std::string WafflePiArm::noise_summary() const {
  if (!noisy_) {
    return "off (--no-noise)";
  }
  char buffer[192];
  std::snprintf(buffer, sizeof(buffer),
                "wheel slip sigma=%.3f m/s scale=%+.1f%%/%+.1f%% (physical)",
                left_slip_.sigma, left_slip_.scale * 100.0, right_slip_.scale * 100.0);
  return buffer;
}

namespace {

std::map<std::string, double> arm_joints(const std::array<double, 5>& q) {
  return {{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]},
          {"gripper_left_joint", q[4]}, {"gripper_right_joint", q[4]}};
}

std::set<std::string> contact_set(const std::vector<ArmCollision::Contact>& contacts) {
  std::set<std::string> result;
  for (const auto& contact : contacts) {
    result.insert(contact.a + "↔" + contact.b);
  }
  return result;
}

}  // namespace

void WafflePiArm::move_arm(std::array<double, 5>& position, const std::array<double, 5>& next) {
  if (!collision_) {
    position = next;
    return;
  }
  // 이미 닿아 있던 쌍(시작 자세·접은 자세)은 허용하고, 새로 닿는 쌍이 생기는 자세로는 가지 않는다.
  // ponytail: 이미 닿은 쌍 안에서 더 파고드는 것은 못 막는다 (침투 깊이를 안 잰다).
  // 바닥은 물리가 실제 접촉으로 받친다 → 여기서는 자기 몸끼리만 (물리에서 로봇끼리는 부딪히지 않는다).
  //   바닥을 막으면 손끝이 바닥 가까이에서 팔도 그리퍼 닫기도 멈춰, 누운 물체를 못 쥐었다
  const auto self = [&](const std::array<double, 5>& q) {
    auto all = collision_->contacts(arm_joints(q));
    all.erase(std::remove_if(all.begin(), all.end(), [](const ArmCollision::Contact& c) { return c.a == "floor" || c.b == "floor"; }), all.end());
    return all;
  };
  const auto allowed = contact_set(self(position));
  std::vector<ArmCollision::Contact> blocking;
  const auto free = [&](const std::array<double, 5>& q) {
    std::vector<ArmCollision::Contact> fresh;
    for (const auto& contact : self(q)) {
      if (allowed.count(contact.a + "↔" + contact.b) == 0) {
        fresh.push_back(contact);
      }
    }
    if (fresh.empty()) {
      return true;
    }
    blocking = std::move(fresh);
    return false;
  };
  // 한 번에 크게 움직이면 얇은 부품을 뚫고 지나가므로 관절 0.02 rad(그리퍼 2 mm)씩 나눠 본다.
  int steps = 1;
  for (std::size_t i = 0; i < 5; ++i) {
    steps = std::max(steps, static_cast<int>(std::ceil(std::abs(next[i] - position[i]) / (i == 4 ? 0.002 : 0.02))));
  }
  bool blocked = false;
  const auto start = position;
  for (int k = 1; k <= steps; ++k) {
    std::array<double, 5> candidate{};
    for (std::size_t i = 0; i < 5; ++i) {
      candidate[i] = start[i] + (next[i] - start[i]) * k / steps;
    }
    if (free(candidate)) {
      position = candidate;
      continue;
    }
    // 막힌 관절만 멈추고 나머지는 계속 (실기에서도 닿은 서보만 걸린다)
    blocked = true;
    for (std::size_t i = 0; i < 5; ++i) {
      auto one = position;
      one[i] = candidate[i];
      if (one[i] != position[i] && free(one)) {
        position = one;
      }
    }
  }
  const std::string by = blocked ? to_string(blocking) : std::string{};
  if (by != blocked_by_ && !by.empty()) {
    std::fprintf(stderr, "[waffle_pi_arm] 팔 충돌로 멈춤: %s\n", by.c_str());
  }
  blocked_by_ = by;
}

void WafflePiArm::release_all() {
  // 물리에서는 놓을 것이 없다 (쥔 것은 손가락 마찰로만 붙어 있다). 월드 물체를 지우기 전 표시만 지운다
  held_ = nullptr;
}

std::string WafflePiArm::arm_blocked_by() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  return blocked_by_;
}

void WafflePiArm::step_towards(std::array<double, 5>& position,
                               const std::array<double, 5>& target, double dt) {
  for (std::size_t index = 0; index < position.size(); ++index) {
    const double max_step = (index == 4 ? 0.03 : 1.2) * dt;
    const double delta = std::clamp(target[index] - position[index], -max_step, max_step);
    position[index] += delta;
  }
}

srf::simulator::RobotState WafflePiArm::state() const {
  srf::simulator::RobotState result;
  result.command = command();
  result.joints = joint_positions();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    result.scan_ranges = truth_scan_ranges_;
    result.scan_pose = truth_scan_pose_;
  }
  if (visualizer_) {
    result.visuals = visualizer_->visuals(pose, result.joints);
  }
  return result;
}

}  // namespace srf_recycling_ws::sim
