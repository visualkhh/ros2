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
#include "srf/tf/math.hpp"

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

// 한 번의 Nav2 이동. 25 s 동안 남은 거리가 0.15 m 도 안 줄면 정체 (길이 막혔다) → 취소하고 "정체" 로 돌려준다.
Coordinator::Outcome Coordinator::navigate_once(Job& job, const srf::msgs::MapMarker& target, const std::string& marker) {
  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header = srf::msgs::Header{now(), target.frame_id.empty() ? "map" : target.frame_id};
  goal.pose.pose = target.pose;
  std::string error;
  struct Watch {
    double best = 1e9;
    std::chrono::steady_clock::time_point improved = std::chrono::steady_clock::now();
    std::mutex mutex;
  };
  auto watch = std::make_shared<Watch>();
  const auto result = await_goal<NavClient, srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback>(job, 
      *nav_, goal, kNavTimeout, error,
      [this, &job, marker, watch](const srf::msgs::nav2::NavigateToPoseFeedback& feedback) {
        {
          std::lock_guard<std::mutex> lock(watch->mutex);
          if (feedback.distance_remaining < watch->best - 0.15) {
            watch->best = feedback.distance_remaining;
            watch->improved = std::chrono::steady_clock::now();
          }
        }
        report(job, "progress", make({{"navigate", marker}, {"remaining", feedback.distance_remaining}}));
      },
      [watch] {
        std::lock_guard<std::mutex> lock(watch->mutex);
        return std::chrono::steady_clock::now() - watch->improved > std::chrono::seconds(25);
      },
      "정체: 25 s 동안 목표에 다가가지 못했다 (길이 막혔다?)");
  if (!result) return {false, error, {}};
  if (result->status == srf::GoalStatus::Succeeded) return {true, {}, make({{"marker", marker}})};
  error = "이동 실패: " + marker;
  if (const auto* nav = std::any_cast<srf::msgs::nav2::NavigateToPoseResult>(&result->result);
      nav != nullptr && !nav->error_msg.empty()) {
    error += " (" + nav->error_msg + ")";
  }
  return {false, error, {}};
}

srf::msgs::MapMarker Coordinator::derive_approach(const srf::msgs::MapMarker& bin) {
  constexpr double kWall = 0.0031, kGap = 0.05, kRobotFront = 0.14;
  const double yaw = srf::tfmath::yaw_of(bin.pose.orientation);
  const double distance = bin.scale.x / 2.0 + kWall + kGap + kRobotFront;
  srf::msgs::MapMarker approach;
  approach.name = bin.name + "_approach";
  approach.kind = "waypoint";
  approach.frame_id = bin.frame_id;
  approach.pose.position = {bin.pose.position.x - std::cos(yaw) * distance, bin.pose.position.y - std::sin(yaw) * distance, 0.0};
  approach.pose.orientation = bin.pose.orientation;  // 통 안쪽 (+x) 을 본다
  approach.properties = {{"for", bin.name}, {"source", "derived"}};
  approach.persistent = false;
  return approach;
}

// 이동: 길이 막히면 (정체·실패) 뒤로 물러나고 방향을 틀어 경로를 다시 찾는다 (최대 3번). 물러날 때 라이다 뒤가 막혀 있으면 안전 정지.
Coordinator::Outcome Coordinator::navigate(Job& job, const std::string& requested) {
  srf::msgs::MapMarker target;
  std::string marker = requested;
  const auto resolve = [&]() -> bool {
    marker = requested;
    std::lock_guard<std::mutex> lock(state_mutex_);
    // 매트·바구니·패널 중심은 로봇이 들어갈 수 없다 → 앞(_approach) 마커가 있으면 그리로
    const std::string suffix = "_approach";
    const bool asked_approach = marker.size() > suffix.size() && marker.compare(marker.size() - suffix.size(), suffix.size(), suffix) == 0;
    const std::string base = asked_approach ? marker.substr(0, marker.size() - suffix.size()) : marker;
    const auto* approach = srf::nodes::find_marker(markers_, base + suffix);
    const auto* base_marker = srf::nodes::find_marker(markers_, base);
    if (approach != nullptr) {  // 지도에 적힌 접근 자세가 우선
      target = *approach;
      marker = base + suffix;
    } else if (base_marker != nullptr && base_marker->kind == "drop") {
      target = derive_approach(*base_marker);  // 회수통은 통 중심으로 갈 수 없다: 접근 자세를 통 위치에서 계산한다 (bin_can 으로 불러도, bin_can_approach 로 불러도)
      marker = base + suffix;
    } else if (base_marker != nullptr) {
      target = *base_marker;
      marker = base;
    } else {
      return false;
    }
    return true;
  };
  // 회수통은 지도에 아직 없을 수 있다: VLM 이 보면 object_marker 가 마커를 만든다 → 제자리에서 돌며 찾는다 (다른 이름은 돌아도 생기지 않는다)
  if (!resolve()) {
    if (requested.rfind("bin_", 0) != 0) return {false, "지도 마커가 없다: " + requested, {}};
    bool found = false;
    constexpr double kSearch[4] = {72.0, 72.0, -216.0, -72.0};  // 좌우 번갈아 (한쪽 최대 144°: 유선 전원 선이 꼬이지 않게)
    for (int turn = 1; turn <= 4 && !found && !cancelled(job); ++turn) {
      event(job, "retry", "지도에 " + requested + " 가 아직 없다 → 제자리에서 돌며 찾는다 (" + std::to_string(turn) + "/4)",
            make({{"marker", requested}}));
      (void)move_base(job, 0.0, kSearch[turn - 1]);
      (void)wait(job, 6.0);  // VLM 관찰 주기(5 s) 한 번은 지나야 새로 본 회수통이 마커가 된다
      found = resolve();
    }
    if (!found) return {false, "지도 마커가 없다: " + requested + " (좌우로 돌며 찾았지만 못 봤다)", {}};
  }
  Outcome outcome;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    outcome = navigate_once(job, target, marker);
    if (outcome.ok || cancelled(job)) return outcome;
    if (attempt == 3) break;
    event(job, "retry", "이동 " + marker + " 막힘 (" + std::to_string(attempt) + "/3): " + outcome.error + " → 뒤로 물러나 방향을 바꿔 경로를 다시 찾는다",
          make({{"marker", marker}}));
    // 뒤로 0.35 m (막혔던 쪽에서 빠져나온다) → 번갈아 ±70° 돌아 다른 쪽을 보게 한다 → 새 경로
    const Outcome back = move_base(job, -0.35, 0.0);
    if (!back.ok && !cancelled(job)) event(job, "retry", "뒤로 물러나지 못했다: " + back.error);
    if (cancelled(job)) break;
    (void)move_base(job, 0.0, attempt % 2 == 1 ? 70.0 : -70.0);
  }
  return outcome;
}

Coordinator::Outcome Coordinator::vla(Job& job, const srf::Json& step) {
  const std::string name = step["step"].as_string();
  if (name == "pick" && step["target_xyz"].as_array().size() != 3) return {false, "no_depth: 집을 물체의 3D 위치를 모른다", {}};
  std::string error;
  const auto reply = call(job, *vla_, make({{"step", step}, {"instruction", ai::vla_instruction(step)}}), kVlaTimeout, error,
                          [this, &job](const srf::Json& feedback) { report(job, "progress", make({{"vla", feedback}})); });
  if (!reply) return {false, error, {}};
  if (!(*reply)["ok"].as_bool()) return {false, "vla: " + (*reply)["error"].as_string("실패"), {}};
  // 쥔 채 팔을 앞에 두면 라이다 앞을 가려 충돌 감시·Nav2 가 막힌다. 접으면 물체가 몸통에 닿는다 → vla 노드가 pick 끝에 팔을 위로 올린다.
  return {true, {}, *reply};
}

// 손목 RealSense 가 로봇 앞 바닥을 보게 팔을 내린다 (data-maker poses.json top-lookdown: 0°, 8°, -16°, 68°). 팔은 그 자세로 둔다 (pick 이 이어서 쓴다)
Coordinator::Outcome Coordinator::look_floor(Job& job) {
  switch_arm(true);
  for (int tick = 0; tick < 25; ++tick) {  // 2.5 s: 1.44 rad/s 팔이 stow 에서 오기에 넉넉하다
    if (cancelled(job)) return {false, "취소", {}};
    srf::msgs::JointState command;
    command.header.stamp = now();
    command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    command.position = {0.0, 8.0 * kPi / 180.0, -16.0 * kPi / 180.0, 68.0 * kPi / 180.0, 0.019};  // 그리퍼는 벌려 둔다 (vla pregrasp 와 같다)
    publish<srf::msgs::JointState>("arm_joint_command", std::move(command));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return {true, {}, make({{"pose", "floor"}})};
}

// 손목(joint4)만 degrees 만큼 숙인다(+)/든다(-): 다가가는 동안 물체를 손목 카메라 가운데에 둔다
Coordinator::Outcome Coordinator::tilt_wrist(Job& job, double degrees) {
  srf::Json joints;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    joints = srf::Json::parse(robot_context_).value_or(srf::Json())["arm"]["joints"];
  }
  const auto& q = joints.as_array();
  if (q.size() < 4) return {false, "팔 관절 값이 없다", {}};
  switch_arm(true);
  const double j4 = std::clamp(q[3].as_double() + std::clamp(degrees, -30.0, 30.0) * kPi / 180.0, -1.7, 2.0);
  for (int tick = 0; tick < 8; ++tick) {
    if (cancelled(job)) return {false, "취소", {}};
    srf::msgs::JointState command;
    command.header.stamp = now();
    command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    command.position = {q[0].as_double(), q[1].as_double(), q[2].as_double(), j4, 0.019};
    publish<srf::msgs::JointState>("arm_joint_command", std::move(command));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return {true, {}, make({{"joint4", j4}})};
}

Coordinator::Outcome Coordinator::wait(Job& job, double seconds) {
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(std::clamp(seconds, 0.0, 30.0));
  while (std::chrono::steady_clock::now() < until) {
    if (cancelled(job)) return {false, "취소", {}};
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return {true, {}, {}};
}

// 직진(meters, - = 뒤로) 또는 제자리 회전(degrees, + = 왼쪽). odom 으로 재고, 2 s 동안 안 움직이면 막힌 것.
Coordinator::Outcome Coordinator::move_base(Job& job, double meters, double degrees) {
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
    if (cancelled(job)) {
      stop();
      return {false, "취소", {}};
    }
    const std::string unsafe = safety_stop_reason(job, true);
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
    // 남은 만큼 줄여 다가간다: 일정 속도로 가다 서면 odom 지연·감속만큼 (0.8 rad/s 면 ~14°) 넘어가 좌우로 왔다 갔다 한다
    const double remaining = goal - done;
    publish<srf::msgs::Twist>("cmd_vel_nav", turn ? srf::msgs::Twist{{0.0, 0.0, 0.0}, {0.0, 0.0, std::clamp(remaining * 2.0, 0.15, 0.8) * sign}}
                                                  : srf::msgs::Twist{{std::clamp(remaining * 1.5, 0.04, 0.15) * sign, 0.0, 0.0}, {0.0, 0.0, 0.0}});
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

std::string Coordinator::safety_stop_reason(const Job& job, bool moving) const {
  srf::Json state;
  double baseline = 0.0;
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (robot_context_.empty()) return {};
    state = srf::Json::parse(robot_context_).value_or(srf::Json());
    baseline = job.front_baseline;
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
