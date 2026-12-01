// step 실행 (navigate · pick/place/press · turn · wait)과 그 밑의 동작
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <thread>

#include "../ai/vocabulary.hpp"
#include "coordinator.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/nodes/map/map_marker.hpp"

namespace srf_recycling_ws {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kNavTimeout = 180.0;
constexpr double kVlaTimeout = 150.0;

srf::Json make(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

}  // namespace

Coordinator::Outcome Coordinator::navigate(const std::string& requested) {
  srf::msgs::MapMarker target;
  std::string marker = requested;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    // 매트·바구니·패널 중심은 로봇이 들어갈 수 없다 → 앞(_approach) 마커가 있으면 그리로
    if (srf::nodes::find_marker(markers_, marker + "_approach") != nullptr) marker += "_approach";
    const auto* found = srf::nodes::find_marker(markers_, marker);
    if (found == nullptr) return {false, "지도 마커가 없다: " + requested, {}};
    target = *found;
  }
  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header = srf::msgs::Header{now(), target.frame_id.empty() ? "map" : target.frame_id};
  goal.pose.pose = target.pose;
  std::string error;
  const auto result = await_goal<NavClient, srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback>(
      *nav_, goal, kNavTimeout, error, [this, marker](const srf::msgs::nav2::NavigateToPoseFeedback& feedback) {
        report("progress", make({{"navigate", marker}, {"remaining", feedback.distance_remaining}}));
      });
  if (!result) return {false, error, {}};
  if (result->status == srf::GoalStatus::Succeeded) return {true, {}, make({{"marker", marker}})};
  error = "이동 실패: " + marker;
  if (const auto* nav = std::any_cast<srf::msgs::nav2::NavigateToPoseResult>(&result->result);
      nav != nullptr && !nav->error_msg.empty()) {
    error += " (" + nav->error_msg + ")";
  }
  return {false, error, {}};
}

Coordinator::Outcome Coordinator::vla(const srf::Json& step) {
  const std::string name = step["step"].as_string();
  if (name == "pick" && step["target_xyz"].as_array().size() != 3) return {false, "no_depth: 집을 물체의 3D 위치를 모른다", {}};
  std::string error;
  const auto reply = call(*vla_, make({{"step", step}, {"instruction", ai::vla_instruction(step)}}), kVlaTimeout, error,
                          [this](const srf::Json& feedback) { report("progress", make({{"vla", feedback}})); });
  if (!reply) return {false, error, {}};
  if (!(*reply)["ok"].as_bool()) return {false, "vla: " + (*reply)["error"].as_string("실패"), {}};
  // 쥔 채 팔을 앞에 두면 라이다·충돌 모니터가 막혀 Nav2 가 recovery 에 빠진다 → 접는다 (그리퍼는 그대로)
  if (name == "pick") (void)arm_preset("stow");
  return {true, {}, *reply};
}

Coordinator::Outcome Coordinator::wait(double seconds) {
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(std::clamp(seconds, 0.0, 30.0));
  while (std::chrono::steady_clock::now() < until) {
    if (cancelled()) return {false, "취소", {}};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return {true, {}, {}};
}

// 직진(meters, - = 뒤로) 또는 제자리 회전(degrees, + = 왼쪽). odom 으로 재고, 2 s 동안 안 움직이면 막힌 것.
Coordinator::Outcome Coordinator::move_base(double meters, double degrees) {
  const bool turn = meters == 0.0;
  double x0 = 0.0, y0 = 0.0, yaw0 = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!odom_seen_) return {false, "odom 이 아직 없다", {}};
    x0 = odom_x_;
    y0 = odom_y_;
    yaw0 = odom_yaw_;
  }
  const double goal = turn ? std::abs(degrees) * kPi / 180.0 : std::abs(meters);
  const double sign = (turn ? degrees : meters) >= 0.0 ? 1.0 : -1.0;
  const auto started = std::chrono::steady_clock::now();
  auto progressed = started;
  double best = 0.0;
  const auto stop = [this] { publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{}); };
  while (true) {
    if (cancelled()) {
      stop();
      return {false, "취소", {}};
    }
    const std::string unsafe = safety_stop_reason(true);
    if (!unsafe.empty()) {
      stop();
      return {false, "안전 정지: " + unsafe, {}};
    }
    double done = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      done = turn ? std::abs(wrap(odom_yaw_ - yaw0)) : std::hypot(odom_x_ - x0, odom_y_ - y0);
    }
    if (done + (turn ? 0.02 : 0.0) >= goal) {
      stop();
      return {true, {}, make({{turn ? "degrees" : "meters", turn ? done * 180.0 / kPi : done}})};
    }
    const auto t = std::chrono::steady_clock::now();
    if (done > best + (turn ? 0.02 : 0.01)) {
      best = done;
      progressed = t;
    } else if (t - progressed > std::chrono::seconds(2)) {
      stop();
      return {false, turn ? "회전이 막혔다 (충돌?)" : "주행이 막혔다 (충돌?)", {}};
    }
    if (t - started > std::chrono::seconds(30)) {
      stop();
      return {false, "주행 시간 초과", {}};
    }
    publish<srf::msgs::Twist>("cmd_vel_nav", turn ? srf::msgs::Twist{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.8 * sign}}
                                                  : srf::msgs::Twist{{0.15 * sign, 0.0, 0.0}, {0.0, 0.0, 0.0}});
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
}

bool Coordinator::switch_arm(bool manual) {
  srf::control::SwitchControllerRequest request;
  request.start_controllers = {manual ? "arm_command_controller" : "joint_trajectory_controller"};
  request.stop_controllers = {manual ? "joint_trajectory_controller" : "arm_command_controller"};
  request.strictness = 0;
  try {
    return context()
        .services()
        .call<srf::control::SwitchControllerRequest, srf::control::SwitchControllerResponse>("controller_manager/switch_controller",
                                                                                            request)
        .ok;
  } catch (const std::exception&) {
    return false;
  }
}

std::string Coordinator::safety_stop_reason(bool moving) const {
  srf::Json state;
  double baseline = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (robot_context_.empty()) return {};
    state = srf::Json::parse(robot_context_).value_or(srf::Json());
    baseline = front_baseline_;
  }
  const auto text = [](double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.1f", value);
    return std::string(buffer);
  };
  if (state["battery"]["percent"].is_number() && state["battery"]["percent"].as_double() < 10.0) {
    return "배터리 부족 (" + text(state["battery"]["percent"].as_double()) + "%)";
  }
  if (state["arm"]["max_temperature"].is_number() && state["arm"]["max_temperature"].as_double() >= 75.0) {
    return "매니퓰레이터 과열 (" + text(state["arm"]["max_temperature"].as_double()) + "°C)";
  }
  // 팔이 라이다 앞을 가릴 수 있다 → 시작 때보다 새로 가까워졌을 때만 장애물
  const double front = state["lidar"]["front"].as_double(0.0);
  if (moving && front > 0.0 && baseline > 0.0 && front < 0.12 && front < baseline - 0.04) {
    return "전방 장애물 (" + text(front) + " m)";
  }
  return {};
}

}  // namespace srf_recycling_ws
