#include "robot/waffle_pi_arm.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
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
constexpr double kMaxSubstep = 0.05;

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

std::pair<double, double> wheel_speeds(const msgs::Twist& command, double wheel_radius,
                                       double separation) {
  const double half = separation / 2.0;
  return {(command.linear.x - command.angular.z * half) / wheel_radius,
          (command.linear.x + command.angular.z * half) / wheel_radius};
}

struct Mat34 {
  double m[3][4]{};
};

Mat34 multiply(const Mat34& a, const Mat34& b) {
  Mat34 result;
  for (int row = 0; row < 3; ++row) {
    for (int column = 0; column < 3; ++column) {
      result.m[row][column] = a.m[row][0] * b.m[0][column] +
                              a.m[row][1] * b.m[1][column] +
                              a.m[row][2] * b.m[2][column];
    }
    result.m[row][3] = a.m[row][0] * b.m[0][3] + a.m[row][1] * b.m[1][3] +
                       a.m[row][2] * b.m[2][3] + a.m[row][3];
  }
  return result;
}

Mat34 translate(double x, double y, double z) {
  Mat34 matrix;
  matrix.m[0][0] = 1.0;
  matrix.m[1][1] = 1.0;
  matrix.m[2][2] = 1.0;
  matrix.m[0][3] = x;
  matrix.m[1][3] = y;
  matrix.m[2][3] = z;
  return matrix;
}

Mat34 rotate_y(double angle) {
  Mat34 matrix;
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  matrix.m[0][0] = c;
  matrix.m[0][2] = s;
  matrix.m[1][1] = 1.0;
  matrix.m[2][0] = -s;
  matrix.m[2][2] = c;
  return matrix;
}

Mat34 rotate_z(double angle) {
  Mat34 matrix;
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  matrix.m[0][0] = c;
  matrix.m[0][1] = -s;
  matrix.m[1][0] = s;
  matrix.m[1][1] = c;
  matrix.m[2][2] = 1.0;
  return matrix;
}

}  // namespace

WafflePiArm::WafflePiArm(bool noisy, std::optional<std::uint32_t> seed,
                         std::string urdf_path, std::string srdf_path)
    : noisy_(noisy), rng_(seed ? *seed : std::random_device{}()) {
  radius = kBodyRadius;
  height = kBodyHeight;
  mass = 1.8;
  friction = 0.3;
  movable = false;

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

WafflePiArm::~WafflePiArm() = default;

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
  msgs::Twist command;
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command = command_;
  }
  const auto [left_target, right_target] = wheel_speeds(command, kWheelRadius, kWheelSeparation);

  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    left_velocity_ = left_target;
    right_velocity_ = right_target;
    left_angle_ += left_velocity_ * dt;
    right_angle_ += right_velocity_ * dt;
    left_position_ = left_angle_;
    right_position_ = right_angle_;
  }

  // 정지 중에는 바퀴 슬립 잡음을 넣지 않는다. 실제 바퀴도 구동하지 않으면
  // 제자리에서 랜덤하게 굴러가지 않는다.
  const double contact_left =
      noisy_ && std::abs(left_velocity_) > 1e-6 ? left_slip_.apply(left_velocity_, rng_)
                                                : left_velocity_;
  const double contact_right =
      noisy_ && std::abs(right_velocity_) > 1e-6 ? right_slip_.apply(right_velocity_, rng_)
                                                 : right_velocity_;
  const double linear = kWheelRadius * (contact_left + contact_right) / 2.0;
  const double angular = kWheelRadius * (contact_right - contact_left) / kWheelSeparation;
  apply_motion(dt, linear, angular);

  camera_accum_ += dt;
  if (camera_accum_ + 1e-12 >= kCameraPeriod) {
    camera_accum_ = 0.0;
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

  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    auto& position = manual_ ? manual_position_ : controller_position_;
    const auto& target = manual_ ? manual_target_ : controller_target_;
    const auto before = position;
    auto next = position;
    if (manual_) {
      step_towards(next, target, dt);
    } else {
      next = target;
    }
    move_arm(position, next);
    for (std::size_t i = 0; i < 5; ++i) {
      arm_velocity_[i] = (position[i] - before[i]) / dt;
      arm_stalled_[i] = std::abs(next[i] - position[i]) > 1e-6;
    }
  }
  update_grasp();
  update_payload();
}

// 접촉: 닫힌 그리퍼 끝(반지름 12 mm 원)이 바닥 물품의 발자국에 파고들면 물품을 밀어낸다.
//   누운 물품은 긴 축 선분(+ 굵기 반지름)으로 보고, 끝을 밀수록 덜 밀리고 더 돈다 (막대의 관성: 중심 L²/12).
//   recycler 의 정렬("쳐서 세로로")을 시뮬레이터에서 시험하기 위한 것이다. 열린 그리퍼(집으러 내려갈 때)는 밀지 않는다.
// ponytail: 마찰·속도 없이 파고든 만큼만 밀어낸다 (위치 기반). 물품끼리·벽과의 접촉은 월드 물리가 따로 한다.
void WafflePiArm::push_items(const Tcp& tcp, double grip) {
  constexpr double kFinger = 0.012;
  if (world == nullptr || grip > 0.004) return;
  // 박스: 닫힌 그리퍼 끝이 박스 높이 안에서 파고들면 박스가 밀리고 돈다 (일부러 미는 것 — 충돌 감점이 아니다)
  if (auto* recycling = dynamic_cast<RecyclingWorld*>(world); recycling != nullptr && tcp.z > 0.0 && tcp.z < RecyclingWorld::kObstacleHeight) {
    recycling->bump_obstacles(tcp.x, tcp.y, kFinger + 0.01, false);
  }
  for (auto& object : world->objects()) {
    auto* item = dynamic_cast<srf_recycling_ws::sim::RecyclableItem*>(object.get());
    if (item == nullptr || item->held || item->on_robot || item->z > 0.02) continue;
    if (tcp.z < item->z - 0.01 || tcp.z > item->z + item->height + 0.005) continue;
    const double half = item->lying ? item->length / 2.0 : 0.0;
    const double ux = std::cos(item->pose.theta), uy = std::sin(item->pose.theta);
    const double px = tcp.x - item->pose.x, py = tcp.y - item->pose.y;
    const double along = std::clamp(px * ux + py * uy, -half, half);
    const double qx = item->pose.x + along * ux, qy = item->pose.y + along * uy;  // 긴 축에서 가장 가까운 점
    double nx = qx - tcp.x, ny = qy - tcp.y;
    const double distance = std::hypot(nx, ny);
    const double depth = item->diameter / 2.0 + kFinger - distance;
    if (depth <= 0.0) continue;
    if (distance < 1e-6) {
      nx = -uy;  // 축 위에 정확히 있으면 옆으로
      ny = ux;
    } else {
      nx /= distance;
      ny /= distance;
    }
    const double dx = nx * depth, dy = ny * depth;  // 물품이 밀려날 만큼
    if (!item->lying) {
      item->pose.x += dx;
      item->pose.y += dy;
      continue;
    }
    // 끝을 밀면 돈다: 회전 몫 = s² / (L²/12 + s²)
    const double inertia = item->length * item->length / 12.0;
    const double share = along * along / (inertia + along * along);
    item->pose.x += dx * (1.0 - share);
    item->pose.y += dy * (1.0 - share);
    if (std::abs(along) > 1e-6) {
      const double torque = along * ux * dy - along * uy * dx;  // (s·u) × d
      item->pose.theta = std::atan2(std::sin(item->pose.theta + share * torque / (along * along)),
                                    std::cos(item->pose.theta + share * torque / (along * along)));
    }
  }
}

WafflePiArm::Tcp WafflePiArm::tcp_pose(const std::array<double, 5>& joints) const {
  // URDF 체인: base_footprint -> base_link -> arm_base -> link1..link5 -> TCP
  Mat34 transform = translate(pose.x, pose.y, 0.0);
  transform = multiply(transform, rotate_z(pose.theta));
  transform = multiply(transform, translate(0.0, 0.0, 0.010));
  transform = multiply(transform, translate(-0.092, 0.0, 0.091));
  transform = multiply(transform, translate(0.012, 0.0, 0.017));
  transform = multiply(transform, rotate_z(joints[0]));
  transform = multiply(transform, translate(0.0, 0.0, 0.0595));
  transform = multiply(transform, rotate_y(joints[1]));
  transform = multiply(transform, translate(0.024, 0.0, 0.128));
  transform = multiply(transform, rotate_y(joints[2]));
  transform = multiply(transform, translate(0.124, 0.0, 0.0));
  transform = multiply(transform, rotate_y(joints[3]));
  transform = multiply(transform, translate(0.126, 0.0, 0.0));
  return {transform.m[0][3], transform.m[1][3], transform.m[2][3],
          pose.theta + joints[0]};
}

std::array<double, 3> WafflePiArm::tcp_world() const {
  std::array<double, 5> joints{};
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    joints = manual_ ? manual_position_ : controller_position_;
  }
  const Tcp tcp = tcp_pose(joints);
  return {tcp.x, tcp.y, tcp.z};
}

void WafflePiArm::update_grasp() {
  std::array<double, 5> joints{};
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    joints = manual_ ? manual_position_ : controller_position_;
  }
  const Tcp tcp = tcp_pose(joints);
  // 쥔 물체·상판에 실은 물체가 월드에서 지워졌으면 (장면 재배치·사람이 치움) 잊는다 — 지워진 물체를 가리키면 죽는다
  if (world != nullptr && (held_ != nullptr || !payloads_.empty())) {
    const auto alive = [this](const srf::simulator::WorldObject* object) {
      for (const auto& o : world->objects()) {
        if (o.get() == object) return true;
      }
      return false;
    };
    if (held_ != nullptr && !alive(held_)) held_ = nullptr;
    payloads_.erase(std::remove_if(payloads_.begin(), payloads_.end(), [&](const Payload& p) { return !alive(p.object); }),
                    payloads_.end());
  }
  if (held_ == nullptr) {
    // 닫히는 손가락 사이에 물품이 있으면 먼저 문다 — 미는 것(push_items)은 못 물었을 때만 (닫힌 끝으로 친 것)
    if (joints[4] > 0.012 || world == nullptr) {
      push_items(tcp, joints[4]);
      return;
    }
    for (auto& object : world->objects()) {
      if (!object || !object->graspable || object->held) {
        continue;
      }
      const double dx = object->pose.x - tcp.x;
      const double dy = object->pose.y - tcp.y;
      if (std::hypot(dx, dy) > 0.05) {
        continue;
      }
      if (tcp.z < object->z - 0.03 || tcp.z > object->z + object->height + 0.03) {
        continue;
      }
      // 눕거나 모난 물품은 손가락이 닫히는 방향의 폭이 그리퍼 최대 열림(약 70 mm)보다 크면 못 문다 (팔 방향과 나란해야 한다)
      if (const auto* item = dynamic_cast<const srf_recycling_ws::sim::RecyclableItem*>(object.get());
          item != nullptr && item->jaw_width(tcp.yaw) > kMaxJawOpening) {
        continue;
      }
      held_ = object.get();
      held_->held = true;
      held_->on_robot = false;
      payloads_.erase(
          std::remove_if(payloads_.begin(), payloads_.end(),
                         [&](const Payload& payload) {
                           return payload.object == held_;
                         }),
          payloads_.end());
      const double c = std::cos(tcp.yaw);
      const double s = std::sin(tcp.yaw);
      held_dx_ = c * dx + s * dy;
      held_dy_ = -s * dx + c * dy;
      held_dz_ = object->z - tcp.z;
      held_dyaw_ = object->pose.theta - tcp.yaw;
      return;
    }
    push_items(tcp, joints[4]);
    return;
  }
  if (joints[4] > 0.015) {
    const double c = std::cos(pose.theta);
    const double s = std::sin(pose.theta);
    const double tx = tcp.x - pose.x;
    const double ty = tcp.y - pose.y;
    const double local_x = c * tx + s * ty;
    const double local_y = -s * tx + c * ty;
    // 상판 위(로봇 base_link x/y, deck 높이)에서 열면 payload로 로봇에 붙인다.
    const bool on_body = local_x > -0.20 && local_x < 0.07 &&
                         std::abs(local_y) < 0.14 && tcp.z > 0.11;
    held_->held = false;
    if (on_body) {
      held_->on_robot = true;
      payloads_.push_back(Payload{held_, local_x, local_y, 0.104,
                                  held_->pose.theta - pose.theta});
    } else {
      held_->z = std::max(0.0, held_->z);  // 그 높이에서 놓는다 → RecyclableItem::tick 이 떨어뜨리고 낙하를 판정
    }
    held_ = nullptr;
    return;
  }
  const double c = std::cos(tcp.yaw);
  const double s = std::sin(tcp.yaw);
  held_->pose.x = tcp.x + c * held_dx_ - s * held_dy_;
  held_->pose.y = tcp.y + s * held_dx_ + c * held_dy_;
  held_->pose.theta = tcp.yaw + held_dyaw_;
  held_->z = std::max(0.0, tcp.z + held_dz_);
}

void WafflePiArm::update_payload() {
  const double c = std::cos(pose.theta);
  const double s = std::sin(pose.theta);
  for (const Payload& payload : payloads_) {
    if (payload.object == nullptr) {
      continue;
    }
    payload.object->pose.x = pose.x + c * payload.dx - s * payload.dy;
    payload.object->pose.y = pose.y + s * payload.dx + c * payload.dy;
    payload.object->pose.theta = pose.theta + payload.dyaw;
    payload.object->z = payload.dz;
  }
}

void WafflePiArm::apply_motion(double dt, double linear, double angular) {
  const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(linear) * dt / kMaxSubstep)));
  const double h = dt / static_cast<double>(steps);
  for (int i = 0; i < steps; ++i) {
    const double middle = pose.theta + angular * h / 2.0;
    double x = pose.x + linear * std::cos(middle) * h;
    double y = pose.y + linear * std::sin(middle) * h;
    if (world != nullptr) {
      if (auto* recycling = dynamic_cast<RecyclingWorld*>(world)) recycling->bump_obstacles(x, y, radius);  // 가벼운 골판지 벽은 밀린다
      const auto [px, py] = world->push_out(x, y, radius);
      x = px;
      y = py;
    }
    pose.x = x;
    pose.y = y;
    pose.theta = wrap(pose.theta + angular * h);
  }
  last_linear_velocity_ = linear;
  last_angular_velocity_ = angular;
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
    result["joint1"] = manual_ ? manual_position_[0] : controller_position_[0];
    result["joint2"] = manual_ ? manual_position_[1] : controller_position_[1];
    result["joint3"] = manual_ ? manual_position_[2] : controller_position_[2];
    result["joint4"] = manual_ ? manual_position_[3] : controller_position_[3];
    result["gripper_left_joint"] = manual_ ? manual_position_[4] : controller_position_[4];
    result["gripper_right_joint"] = result["gripper_left_joint"];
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
  const double sensor_x = pose.x + kLidarMountX * std::cos(pose.theta);
  const double sensor_y = pose.y + kLidarMountX * std::sin(pose.theta);
  std::vector<double> angles(static_cast<std::size_t>(kScanBeams));
  for (int i = 0; i < kScanBeams; ++i) {
    angles[static_cast<std::size_t>(i)] = pose.theta + static_cast<double>(i) * inc;
  }
  std::vector<float> hits;
  if (world != nullptr) {
    world->ray_distances(sensor_x, sensor_y, angles, kLidarMountHeight, hits);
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
    controller_target_ = target;
  }
}

ArmStatus WafflePiArm::arm_status() const {
  std::lock_guard<std::mutex> lock(arm_mutex_);
  ArmStatus status;
  status.position = manual_ ? manual_position_ : controller_position_;
  status.velocity = arm_velocity_;
  // 전류(A) 근사: 대기 + 속도 비례, 충돌로 걸리면 정지 전류, 그리퍼가 물체를 쥐면 쥐는 전류.
  // ponytail: 중력 토크·가속을 안 본다. 실물 Dynamixel 로그로 맞출 때 계수를 바꾼다.
  for (std::size_t i = 0; i < 5; ++i) {
    status.current[i] = arm_stalled_[i] ? 0.9 : 0.05 + std::abs(arm_velocity_[i]) * (i == 4 ? 4.0 : 0.15);
  }
  if (held_ != nullptr) {
    status.current[4] = 0.45;
  }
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
  const auto allowed = contact_set(collision_->contacts(arm_joints(position)));
  std::vector<ArmCollision::Contact> blocking;
  const auto free = [&](const std::array<double, 5>& q) {
    std::vector<ArmCollision::Contact> fresh;
    for (const auto& contact : collision_->contacts(arm_joints(q))) {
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
  std::lock_guard<std::mutex> lock(arm_mutex_);
  if (held_ != nullptr) {
    held_->held = false;
    held_ = nullptr;
  }
  for (auto& payload : payloads_) {
    payload.object->on_robot = false;
  }
  payloads_.clear();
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
