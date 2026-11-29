#include "vla.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <thread>
#include <utility>

#include "srf/control/controller_manager.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/tf/math.hpp"
#include "srf/urdf.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"


namespace srf_recycling_ws {

namespace {

constexpr std::array<const char*, 5> kJointNames{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
// 공식 OpenMANIPULATOR-X 범위
constexpr std::array<std::array<double, 2>, 5> kJointLimits{{{-2.827433388230814, 2.827433388230814},
                                                            {-1.790707812546182, 1.5707963267948966},
                                                            {-0.9424777960769379, 1.382300767579509},
                                                            {-1.790707812546182, 2.0420352248333655},
                                                            {-0.010, 0.019}}};
constexpr double kMaxV = 0.10;  // VLA 접근 속도 상한 (m/s) — Nav 보다 훨씬 느리게
constexpr double kMaxW = 0.50;  // rad/s
constexpr double kBaseLinkZ = 0.010;

srf::Json numbers(const double* v, std::size_t n) {
  srf::Json out = srf::Json::array();
  for (std::size_t i = 0; i < n; ++i) out.push(std::isfinite(v[i]) ? v[i] : 0.0);
  return out;
}

srf::Json image_json(const srf::msgs::Image& image) {
  srf::Json out = srf::Json::object();
  out["b64"] = srf::base64::encode(image.data);
  out["encoding"] = image.encoding;
  out["width"] = static_cast<std::int64_t>(image.width);
  out["height"] = static_cast<std::int64_t>(image.height);
  out["step"] = static_cast<std::int64_t>(image.step);
  return out;
}

}  // namespace

Vla::Vla(srf::Context& context, Options options) : Node(context, "vla"), options_(std::move(options)) {
  if (!options_.urdf.empty()) {
    std::string error;
    chain_ = srf::manipulation::ArmChain::from_urdf(srf::parse_urdf(options_.urdf), "base_link", "end_effector_link",
                                                    {"joint1", "joint2", "joint3", "joint4"}, error);
    if (!chain_) logger().warn("Vla: 팔 체인 실패 (엔드이펙터 자세 0): %s", error.c_str());
  }
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
    color_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depth_ = m;
    depth_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
  joints_subscription_ = subscribe<srf::msgs::JointState>("joint_states", [this](const srf::msgs::JointState& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    joints_ = m;
    joints_seen_ = true;
  });
  odom_subscription_ = subscribe<srf::msgs::Odometry>("odom", [this](const srf::msgs::Odometry& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_v_ = m.twist.twist.linear.x;
    odom_w_ = m.twist.twist.angular.z;
    odom_seen_ = true;
  });
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    // 앞 ±20° 최소 거리 (ml/vla 와 같다)
    double best = 3.5;
    for (std::size_t i = 0; i < m.ranges.size(); ++i) {
      double angle = m.angle_min + m.angle_increment * static_cast<double>(i);
      angle = std::atan2(std::sin(angle), std::cos(angle));
      const double r = m.ranges[i];
      if (std::abs(angle) <= 20.0 * 3.14159265358979323846 / 180.0 && std::isfinite(r) && r > 0.0) best = std::min(best, r);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    front_ = best;
  }, srf::QOS_SENSOR_DATA);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  server_ = std::make_unique<Server>(context, "vla/execute", [this](Handle& handle) { return execute(handle); });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "vla/stop", [this](const srf::msgs::TriggerRequest&) {
        emergency_stop();
        return srf::msgs::TriggerResponse{true, "vla stop"};
      });
  logger().info("Vla: ready action=vla/execute sidecar=%s period=%.2fs replan=%zu", options_.url.c_str(),
                options_.period_s, options_.replan_steps);
}

Vla::~Vla() {
  stop_.store(true);
  server_.reset();
  shutdown();
}

void Vla::emergency_stop() {
  stop_.store(true);
  stop_motion();
}

void Vla::stop_motion() { publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{}); }

std::optional<srf::Json> Vla::state_json(const std::optional<srf::msgs::Point>& target_odom,
                                               const std::string& bin, std::string& error) {
  srf::msgs::JointState joints;
  double v = 0.0, w = 0.0, front = 3.5;
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_seen_ || !odom_seen_) {
      error = !joints_seen_ ? "joint_states 가 없다" : "odom 이 없다";
      return std::nullopt;
    }
    joints = joints_;
    v = odom_v_;
    w = odom_w_;
    front = front_;
    markers = markers_;
  }
  std::array<double, 5> q{}, dq{}, cur{};
  for (std::size_t j = 0; j < 5; ++j) {
    for (std::size_t i = 0; i < joints.name.size(); ++i) {
      if (joints.name[i] != kJointNames[j]) continue;
      q[j] = i < joints.position.size() ? joints.position[i] : 0.0;
      dq[j] = i < joints.velocity.size() ? joints.velocity[i] : 0.0;
      cur[j] = i < joints.effort.size() ? joints.effort[i] : 0.0;
    }
  }
  std::array<double, 5> ee{};
  if (chain_) {
    const std::array<double, 4> q4{q[0], q[1], q[2], q[3]};
    const auto tcp = chain_->tcp(q4);
    ee = {tcp.x, tcp.y, tcp.z, chain_->pitch_down(q4), chain_->tool_yaw(q4)};
  }
  std::array<double, 3> target{}, bin_xyz{};
  try {
    if (target_odom) {
      const auto t = tf_buffer_.lookup_transform("base_link", "odom", std::nullopt, 0.2);
      const auto p = srf::tfmath::apply(t.transform, *target_odom);
      target = {p.x, p.y, p.z};
    }
    if (const auto* marker = srf::nodes::find_marker(markers, bin)) {
      const auto t = tf_buffer_.lookup_transform("base_link", marker->frame_id.empty() ? "map" : marker->frame_id, std::nullopt, 0.2);
      const auto p = srf::tfmath::apply(t.transform, marker->pose.position);
      // 바구니는 height 속성(테두리 높이), 버튼처럼 높이 속성이 없으면 마커 자세의 높이 그대로
      const auto height = srf::nodes::marker_property_number(marker->properties, "height");
      bin_xyz = {p.x, p.y, height ? *height - kBaseLinkZ : p.z};
    }
  } catch (const std::exception& exception) {
    error = std::string("TF: ") + exception.what();
    return std::nullopt;
  }
  if (target_odom == std::nullopt) target = bin_xyz;  // place·press: 목표 = 바구니·버튼 마커 (시범 데이터와 같다)
  srf::Json state = srf::Json::object();
  state["odom"]["v"] = v;
  state["odom"]["w"] = w;
  state["scan_front_min"] = front;
  state["arm"]["position"] = numbers(q.data(), 5);
  state["arm"]["velocity"] = numbers(dq.data(), 5);
  state["arm"]["current"] = numbers(cur.data(), 5);
  state["ee"] = numbers(ee.data(), 5);
  state["target_xyz"] = numbers(target.data(), 3);
  state["bin_xyz"] = numbers(bin_xyz.data(), 3);
  return state;
}

std::optional<std::vector<Vla::Action>> Vla::request(const std::string& instruction,
                                                             const srf::Json& state, std::string& error) {
  srf::msgs::Image color, depth;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!color_seen_ || !depth_seen_) {
      error = !color_seen_ ? "카메라 color 가 없다" : "카메라 depth 가 없다";
      return std::nullopt;
    }
    color = color_;
    depth = depth_;
  }
  srf::Json body = srf::Json::object();
  body["instruction"] = instruction;
  body["state"] = state;
  body["rgb"] = image_json(color);
  body["depth"] = image_json(depth);
  const srf::http::Response response = srf::http::post_json(options_.url, body.dump(), options_.request_timeout_s);
  if (!response.ok) {
    error = "sidecar: " + response.error;
    return std::nullopt;
  }
  const auto reply = srf::Json::parse(response.body);
  if (!reply || !(*reply)["actions"].is_array() || (*reply)["actions"].as_array().empty()) {
    error = "sidecar 응답에 actions 가 없다";
    return std::nullopt;
  }
  std::vector<Action> actions;
  for (const auto& step : (*reply)["actions"].as_array()) {
    const auto& values = step.as_array();
    if (values.size() != 8 && values.size() != 9) {
      error = "actions 한 스텝은 8개 또는 9개 (v, w, j1-4, gripper, buzzer[, arm_speed])";
      return std::nullopt;
    }
    Action a{};
    for (std::size_t i = 0; i < values.size(); ++i) a[i] = values[i].as_double();
    if (values.size() == 8) a[8] = 0.8;  // 구버전 v1 head
    actions.push_back(a);
  }
  return actions;
}

void Vla::apply(const Action& a, double duration, bool& buzzer_on, std::string& clipped) {
  const double v = std::clamp(a[0], -kMaxV, kMaxV), w = std::clamp(a[1], -kMaxW, kMaxW);
  if (v != a[0] || w != a[1]) clipped = "base";
  publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{{v, 0.0, 0.0}, {0.0, 0.0, w}});

  std::array<double, 5> target{};
  for (std::size_t j = 0; j < 5; ++j) {
    target[j] = std::clamp(a[2 + j], kJointLimits[j][0], kJointLimits[j][1]);
    if (target[j] != a[2 + j]) clipped = kJointNames[j];
  }
  const double speed = std::isfinite(a[8]) ? std::clamp(a[8], 0.05, 1.2) : 0.8;
  if (std::abs(speed - a[8]) > 1e-9) clipped = "speed";

  // 4Hz 위치 목표를 50ms 간격으로 보간한다. arm_speed = 최대 관절 속도(rad/s).
  // 그리퍼는 별도 속도(24 mm/s)로 움직인다.
  const int substeps = std::max(1, static_cast<int>(std::lround(duration / 0.05)));
  const double dt = duration / substeps;
  constexpr double kGripperSpeed = 0.024;
  for (int step = 0; step < substeps; ++step) {
    for (std::size_t j = 0; j < 4; ++j) {
      const double delta = std::clamp(target[j] - commanded_[j], -speed * dt, speed * dt);
      commanded_[j] += delta;
    }
    commanded_[4] += std::clamp(target[4] - commanded_[4], -kGripperSpeed * dt, kGripperSpeed * dt);
    srf::msgs::JointState command;
    command.header.stamp = now();
    command.name.assign(kJointNames.begin(), kJointNames.end());
    for (double value : commanded_) command.position.push_back(value);
    publish<srf::msgs::JointState>("arm_joint_command", std::move(command));
    std::this_thread::sleep_for(std::chrono::duration<double>(dt));
  }

  const bool on = a[7] > 0.5;
  if (on && !buzzer_on) {
    try {
      (void)context().services().call<srf::msgs::String, srf::msgs::TriggerResponse>("buzzer/melody",
                                                                                   srf::msgs::String{"beep"});
    } catch (const std::exception&) {
    }
  }
  buzzer_on = on;
}


srf::msgs::String Vla::execute(Handle& handle) {
  stop_.store(false);
  const srf::Json goal = srf::Json::parse(handle.goal().data).value_or(srf::Json::object());
  const std::string kind = goal["kind"].as_string("pick");
  const std::string instruction = goal["instruction"].as_string("pick up the can");
  const std::string bin = goal["bin"].as_string();
  const auto result = [&](bool ok, srf::Json extra) {
    stop_motion();
    std::string error;
    (void)switch_arm(false, error);
    srf::Json out = extra.is_object() ? std::move(extra) : srf::Json::object();
    out["ok"] = ok;
    out["kind"] = kind;
    return srf::msgs::String{out.dump()};
  };
  const auto failure = [&](const std::string& error) {
    srf::Json extra = srf::Json::object();
    extra["error"] = error;
    return result(false, std::move(extra));
  };
  // 대상(base_link) → odom 에 고정: 로봇이 다가가도 같은 물체를 가리킨다
  std::optional<srf::msgs::Point> target_odom;
  if (kind == "pick") {
    const auto& xyz = goal["target_xyz"].as_array();
    if (xyz.size() != 3) return failure("pick 에 target_xyz 가 없다");
    try {
      const auto t = tf_buffer_.lookup_transform("odom", "base_link", std::nullopt, 0.2);
      target_odom = srf::tfmath::apply(t.transform, srf::msgs::Point{xyz[0].as_double(), xyz[1].as_double(), xyz[2].as_double()});
    } catch (const std::exception& exception) {
      return failure(std::string("TF odom<-base_link: ") + exception.what());
    }
  }
  std::string error;
  if (!switch_arm(true, error)) return failure("컨트롤러 전환: " + error);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t j = 0; j < 5; ++j) {
      commanded_[j] = 0.0;
      for (std::size_t i = 0; i < joints_.name.size() && i < joints_.position.size(); ++i) {
        if (joints_.name[i] == kJointNames[j]) {
          commanded_[j] = joints_.position[i];
          break;
        }
      }
    }
  }

  const auto started = std::chrono::steady_clock::now();
  const auto period = std::chrono::duration<double>(options_.period_s);
  int step = 0, still = 0, requests = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  int no_progress = 0;
  const auto goal_distance = [&](const srf::Json& state) -> std::optional<double> {
    const auto& ee = state["ee"].as_array();
    const auto& goal = kind == "pick" ? state["target_xyz"].as_array() : state["bin_xyz"].as_array();
    if (ee.size() < 3 || goal.size() < 3) return std::nullopt;
    const double dx = ee[0].as_double() - goal[0].as_double();
    const double dy = ee[1].as_double() - goal[1].as_double();
    const double dz = ee[2].as_double() - goal[2].as_double();
    return std::sqrt(dx * dx + dy * dy + dz * dz);
  };
  bool buzzer_on = false;
  std::string clipped_log;
  while (true) {
    if (handle.is_cancel_requested() || stop_.load()) return failure("취소");
    if (std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count() > options_.timeout_s) {
      srf::Json extra = srf::Json::object();
      extra["error"] = "시간 초과";
      extra["steps"] = step;
      return result(false, std::move(extra));
    }
    const auto state = state_json(target_odom, bin, error);
    if (!state) return failure(error);
    if (const auto distance = goal_distance(*state)) {
      if (*distance < best_distance - 0.005) {
        best_distance = *distance;
        no_progress = 0;
      } else {
        ++no_progress;
      }
      if (no_progress >= 10) {
        srf::Json extra = srf::Json::object();
        extra["error"] = "목표에 접근하지 못함";
        extra["distance"] = *distance;
        extra["steps"] = step;
        return result(false, std::move(extra));
      }
    }
    const auto chunk = request(instruction, *state, error);
    if (!chunk) return failure(error);
    ++requests;
    // 청크가 "멈춤"(바퀴 0, 관절·그리퍼 변화 없음)이면 할 일이 끝난 것
    bool static_chunk = true;
    for (const auto& a : *chunk) {
      if (std::abs(a[0]) > 0.01 || std::abs(a[1]) > 0.03) static_chunk = false;
      for (std::size_t j = 2; j < 6; ++j)
        if (std::abs(a[j] - chunk->front()[j]) > 0.02) static_chunk = false;
      if (std::abs(a[6] - chunk->front()[6]) > 0.002) static_chunk = false;
    }
    still = static_chunk ? still + 1 : 0;
    if (still >= 2) {
      srf::Json extra = srf::Json::object();
      extra["steps"] = step;
      extra["requests"] = requests;
      if (!clipped_log.empty()) extra["clipped"] = clipped_log;
      return result(true, std::move(extra));
    }
    const std::size_t run = std::min(options_.replan_steps == 0 ? chunk->size() : options_.replan_steps, chunk->size());
    for (std::size_t k = 0; k < run; ++k) {
      if (handle.is_cancel_requested() || stop_.load()) return failure("취소");
      std::string clipped;
      const Action& a = (*chunk)[k];
      apply(a, period.count(), buzzer_on, clipped);
      if (!clipped.empty()) clipped_log = clipped;  // 마지막으로 범위 밖이었던 것
      srf::Json feedback = srf::Json::object();
      feedback["kind"] = kind;
      feedback["step"] = step;
      feedback["v"] = a[0];
      feedback["w"] = a[1];
      srf::Json joints = srf::Json::array();
      for (std::size_t j = 0; j < 4; ++j) joints.push(a[2 + j]);
      feedback["joints"] = joints;  // 모델 원출력 (어댑터 전)
      feedback["gripper"] = a[6];
      feedback["buzzer"] = a[7] > 0.5;
      feedback["speed"] = a[8];
      if (!clipped.empty()) feedback["clipped"] = clipped;
      handle.publish_feedback(srf::msgs::String{feedback.dump()});
      ++step;
    }
  }
}

bool Vla::switch_arm(bool manual, std::string& error) {
  srf::control::SwitchControllerRequest request;
  request.start_controllers = manual ? std::vector<std::string>{"arm_command_controller"}
                                     : std::vector<std::string>{"joint_trajectory_controller"};
  request.stop_controllers = manual ? std::vector<std::string>{"joint_trajectory_controller"}
                                    : std::vector<std::string>{"arm_command_controller"};
  request.strictness = 0;
  try {
    const auto response = context().services().call<srf::control::SwitchControllerRequest,
                                                    srf::control::SwitchControllerResponse>(
        "controller_manager/switch_controller", request);
    if (!response.ok) {
      error = response.message;
      return false;
    }
    return true;
  } catch (const std::exception& exception) {
    error = exception.what();
    return false;
  }
}

}  // namespace srf_recycling_ws
