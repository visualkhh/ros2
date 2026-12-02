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

#include "../ai/vocabulary.hpp"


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
constexpr const char* kVlaCmdTopic = "cmd_vel_vla";  // Nav2(cmd_vel_nav)와 분리, twist_mux가 우선순위로 고른다
constexpr double kPickAlign = 0.30;  // 이 거리부터 제자리 정렬
constexpr double kPickStop = 0.24;   // teacher standoff_pick 과 같게 (press 도 0.24)
constexpr double kPlaceStop = 0.30;  // teacher standoff_place (바구니 중심까지). 접근은 충돌 감시를 끄고 (engine.cpp ignore_topics) 여기까지 간다
constexpr std::array<double, 3> kReach{0.22, 0.16, 30.0};  // teacher reach_x, reach_z, reach_pitch (ml/vla/teacher.json)
constexpr double kShakeAmp = 0.15;                         // teacher shake_amp
constexpr double kGripClose = -0.005;                      // teacher grip_close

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

std::string sidecar_base(const std::string& url) {
  const auto slash = url.rfind('/');
  return slash == std::string::npos ? url : url.substr(0, slash);
}

srf::msgs::String http_error(const srf::http::Response& response) {
  srf::Json out = srf::Json::object();
  out["ok"] = false;
  out["error"] = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
  return srf::msgs::String{out.dump()};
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
  truth_subscription_ = subscribe<srf::msgs::String>(
      "recycling/truth", [this](const srf::msgs::String& message) {
        const auto document = srf::Json::parse(message.data);
        if (!document || !document->is_object()) return;
        bool held = false;
        std::string category;
        for (const auto& item : (*document)["items"].as_array()) {
          if (item["state"].as_string() == "held") {
            held = true;
            category = item["category"].as_string();
            break;
          }
        }
        std::lock_guard<std::mutex> lock(truth_mutex_);
        truth_seen_.store(true);
        truth_held_.store(held);
        truth_held_category_ = std::move(category);
      }, srf::QOS_DEFAULT);
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "vla/stop", [this](const srf::msgs::TriggerRequest&) {
        emergency_stop();
        return srf::msgs::TriggerResponse{true, "vla stop"};
      });
  create_service<srf::msgs::String, srf::msgs::String>(
      "vla/models", [this](const srf::msgs::String& request) { return handle_models(request); });
  create_service<srf::msgs::String, srf::msgs::String>(
      "vla/model", [this](const srf::msgs::String& request) { return handle_model(request); });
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

void Vla::stop_motion() { publish<srf::msgs::Twist>(kVlaCmdTopic, srf::msgs::Twist{}); }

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
  publish<srf::msgs::Twist>(kVlaCmdTopic, srf::msgs::Twist{{v, 0.0, 0.0}, {0.0, 0.0, w}});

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


bool Vla::scripted_grasp(const srf::Json& state, double period, bool& buzzer_on, std::string& error) {
  if (!chain_) {
    error = "scripted grasp: 팔 체인 없음";
    return false;
  }
  const auto& target = state["target_xyz"].as_array();
  if (target.size() != 3) {
    error = "scripted grasp: target_xyz 없음";
    return false;
  }
  const double tx = target[0].as_double();
  const double ty = target[1].as_double();
  const double tz = std::max(0.045, target[2].as_double());  // 팔이 닿는 최소 높이 (teacher grasp_min_z 0.055 서기 · 0.04 누움 사이)
  std::array<double, 4> q4{};
  double grip_now = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t j = 0; j < 4; ++j) q4[j] = commanded_[j];
    grip_now = commanded_[4];
  }
  constexpr double kPi = 3.14159265358979323846;
  const auto solve = [&](double dz, double pitch_deg, std::array<double, 4>& solution) {
    const srf::msgs::Vector3 goal{tx, ty, tz + dz};
    for (const double pitch : {pitch_deg, pitch_deg + 10.0, pitch_deg - 10.0, pitch_deg + 20.0}) {
      std::string ik_error;
      if (chain_->ik(goal, pitch * kPi / 180.0, q4, solution, ik_error, false)) return true;
    }
    return false;
  };
  std::array<double, 4> reach{}, pregrasp{}, descend{}, lift{};
  {
    // 먼저 팔을 앞으로 뻗는다 (teacher reach_x/z/pitch 와 같다 — 어깨가 카메라 뒤라 접은 채로는 닿지 않는다)
    std::string ik_error;
    if (!chain_->ik({kReach[0], 0.0, kReach[1]}, kReach[2] * kPi / 180.0, q4, reach, ik_error, false)) reach = q4;
  }
  if (!solve(0.07, 35.0, pregrasp) || !solve(0.03, 45.0, descend) || !solve(0.12, 20.0, lift)) {  // dz: teacher.json pregrasp 0.07 · descend 0.03 · lift 0.12
    error = "scripted grasp: IK 실패 (목표가 팔 범위 밖)";
    return false;
  }
  const auto move = [&](const std::array<double, 4>& goal, double grip, int max_steps) {
    return move_arm(goal, grip, max_steps, period, buzzer_on);
  };
  if (!move(reach, grip_now > 0.0 ? grip_now : 0.019, 30)) { error = "scripted grasp: reach 시간 초과"; return false; }
  if (!move(pregrasp, 0.019, 30)) { error = "scripted grasp: pregrasp 시간 초과"; return false; }
  if (!move(descend, 0.019, 30)) { error = "scripted grasp: descend 시간 초과"; return false; }
  if (!move(descend, -0.005, 35)) { error = "scripted grasp: close 시간 초과"; return false; }
  if (!move(lift, -0.005, 30)) { error = "scripted grasp: lift 시간 초과"; return false; }
  (void)shake(period, buzzer_on);   // 흔들어 본다 (쥐었는지는 execute 가 held() 로)
  // 들고 다닐 자세: 팔을 위로 (물체가 몸통·카메라·라이다 높이에 걸리지 않는다). 뻗은 자세 그대로는 라이다 앞을 가린다.
  (void)move({0.0, -1.0, 0.3, 0.7}, -0.005, 45);
  return true;
}

bool Vla::scripted_place(const srf::Json& state, double period, bool& buzzer_on, std::string& error) {
  if (!chain_) {
    error = "scripted place: 팔 체인 없음";
    return false;
  }
  const auto& bin = state["bin_xyz"].as_array();
  if (bin.size() != 3) {
    error = "scripted place: bin_xyz 없음";
    return false;
  }
  const double bx = bin[0].as_double();
  const double by = bin[1].as_double();
  const double bz = bin[2].as_double();
  std::array<double, 4> q4{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t j = 0; j < 4; ++j) q4[j] = commanded_[j];
  }
  constexpr double kPi = 3.14159265358979323846;
  const auto solve = [&](double x, double y, double z, double pitch_deg, std::array<double, 4>& solution) {
    const srf::msgs::Vector3 goal{x, y, z};
    for (const double pitch : {pitch_deg, pitch_deg + 10.0, pitch_deg - 10.0, pitch_deg + 20.0}) {
      std::string ik_error;
      if (chain_->ik(goal, pitch * kPi / 180.0, q4, solution, ik_error, false)) return true;
    }
    return false;
  };
  std::array<double, 4> over{}, ready{0.0, -1.0, 0.3, 0.7};
  const auto move = [&](const std::array<double, 4>& goal, double grip, int max_steps) {
    return move_arm(goal, grip, max_steps, period, buzzer_on);
  };
  // 쥔 채로 먼저 팔을 위로 (몸통·카메라에 안 닿는 자세): 거기서 IK 를 풀면 접힌 자세에서 풀 때보다 잘 풀린다.
  (void)move(ready, -0.005, 40);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t j = 0; j < 4; ++j) q4[j] = commanded_[j];
  }
  // 바구니 위: costmap 때문에 바구니 가까이(바깥 가장자리)까지만 올 수 있다 (바구니 중심까지 0.43 m 안팎, 팔은 ~0.34 m 까지).
  // 바구니 안쪽 가까운 절반 위에 놓는다: 중심 앞 0.06 m 가 닿으면 거기, 아니면 닿는 데까지 (가장자리 안쪽 0.11 m 까지만 당긴다).
  constexpr double kReachX = 0.34, kHalfBin = 0.11;
  const double drop_x = std::clamp(kReachX, bx - kHalfBin, bx - 0.06) == kReachX ? kReachX : std::clamp(bx - 0.06, bx - kHalfBin, kReachX);
  bool solved = false;
  for (const double height : {0.08, 0.11, 0.05}) {
    for (const double x : {drop_x, drop_x - 0.03, drop_x - 0.06}) {
      if ((solved = solve(x, by, bz + height, 45.0, over))) break;
    }
    if (solved) break;
  }
  if (!solved) {
    error = "scripted place: over_bin IK 실패 (바구니 x=" + std::to_string(bx) + ")";
    return false;
  }
  if (!move(over, -0.005, 35)) { error = "scripted place: over_bin 시간 초과"; return false; }
  if (!move(over, 0.019, 35)) { error = "scripted place: open 시간 초과"; return false; }
  (void)move(ready, 0.019, 40);
  return true;
}

bool Vla::move_arm(const std::array<double, 4>& goal, double grip, int max_steps, double period, bool& buzzer_on) {
  for (int n = 0; n < max_steps; ++n) {
    if (stop_.load()) return false;
    std::array<double, 4> now{};
    double grip_cmd = 0.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (std::size_t j = 0; j < 4; ++j) now[j] = commanded_[j];
      grip_cmd = commanded_[4];
    }
    double delta = 0.0;
    for (std::size_t j = 0; j < 4; ++j) delta = std::max(delta, std::abs(now[j] - goal[j]));
    if (delta < 0.015 && std::abs(grip_cmd - grip) < 0.001) return true;
    Action a{};
    for (std::size_t j = 0; j < 4; ++j) a[2 + j] = goal[j];
    a[6] = grip;
    a[8] = 0.6;  // rad/s
    std::string clipped;
    apply(a, period, buzzer_on, clipped);
  }
  return false;
}

// 든 자리에서 joint1 을 좌우로 한 번씩 (teacher shake_amp · shake_count 와 같다) → 놓쳤으면 여기서 떨어진다
bool Vla::shake(double period, bool& buzzer_on) {
  std::array<double, 4> center{};
  double grip = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t j = 0; j < 4; ++j) center[j] = commanded_[j];
    grip = commanded_[4];
  }
  bool ok = true;
  for (const double side : {1.0, -1.0}) {
    std::array<double, 4> goal = center;
    goal[0] += side * kShakeAmp;
    ok = move_arm(goal, grip, 20, period, buzzer_on) && ok;
  }
  return move_arm(center, grip, 20, period, buzzer_on) && ok;
}

// 쥐고 있나: 시뮬레이터는 진실값. 실기는 그리퍼 위치(물체가 손가락을 막아 다 안 닫힘) + 그리퍼 전류(막힌 손가락을 계속 미는 힘)
std::optional<bool> Vla::held() {
  if (truth_seen_.load()) return truth_held_.load();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!joints_seen_) return std::nullopt;
  for (std::size_t i = 0; i < joints_.name.size() && i < joints_.position.size(); ++i) {
    if (joints_.name[i] != "gripper_left_joint") continue;
    const bool blocked = joints_.position[i] > kGripClose + 0.004;  // 닫기 명령(-0.005)보다 4 mm 이상 열려 있다
    // 전류가 없으면(effort 비어 있음) 위치만. 있으면 같이 본다: 시뮬레이터에서 쥐면 0.45, 쉬면 0.05 (ml/vla 학습 입력과 같은 값)
    // shortcut: 문턱 0.2 A 하나. 실기 D435·Dynamixel 시험에서 실제 쥘 때 값을 재서 고친다.
    const bool pushing = i >= joints_.effort.size() || std::abs(joints_.effort[i]) > 0.2;
    return blocked && pushing;
  }
  return std::nullopt;
}

srf::msgs::String Vla::execute(Handle& handle) {
  stop_.store(false);
  const srf::Json message = srf::Json::parse(handle.goal().data).value_or(srf::Json::object());
  const srf::Json& order = message["step"];  // VLM step
  const std::string kind = order["step"].as_string();
  if (kind != "pick" && kind != "place" && kind != "press") {
    srf::Json out = srf::Json::object();
    out["ok"] = false;
    out["error"] = "VLA 가 하는 step 이 아니다: " + kind;
    return srf::msgs::String{out.dump()};
  }
  const std::string instruction = message["instruction"].as_string(ai::vla_instruction(order));
  // 목표 마커: place = 바구니, press = 버튼, pick = 그 분류의 바구니 (진실값으로 쥔 분류를 맞춰 본다)
  const std::string bin = kind == "place" ? order["bin"].as_string()
                          : kind == "press" ? "button_" + order["button"].as_string()
                                            : "bin_" + order["category"].as_string();
  srf::Json goal = srf::Json::object();
  goal["bin"] = bin;
  goal["target_xyz"] = order["target_xyz"];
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
  // pick 끝: 흔들어 보고 그래도 쥐고 있어야 성공 (놓쳤으면 실패 → VLM 이 새 관측으로 다시 고른다)
  bool shake_buzzer = false;
  const auto finish_pick = [&](srf::Json extra) {
    (void)shake(options_.period_s, shake_buzzer);
    const auto holding = held();
    if (holding && !*holding) return failure("not_held: 흔들어 본 뒤 손에 없다");
    extra["held"] = holding ? srf::Json(true) : srf::Json("unknown");
    extra["shaken"] = true;
    (void)move_arm({0.0, -1.0, 0.3, 0.7}, -0.005, 45, options_.period_s, shake_buzzer);  // 들고 다닐 자세: 팔 위로
    return result(true, std::move(extra));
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
    if (kind == "pick" && truth_held_.load()) {
      std::string held_category;
      {
        std::lock_guard<std::mutex> lock(truth_mutex_);
        held_category = truth_held_category_;
      }
      const std::string target_category = goal["bin"].as_string().rfind("bin_", 0) == 0
                                              ? goal["bin"].as_string().substr(4) : std::string{};
      if (target_category.empty() || held_category.empty() || held_category == target_category) {
        srf::Json extra = srf::Json::object();
        extra["held_category"] = held_category;
        extra["target_category"] = target_category;
        extra["steps"] = step;
        return finish_pick(std::move(extra));
      }
    }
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
    // 목표 앞까지 다가가는 것은 결정론적 어댑터가 한다 (teacher 의 approach 단계와 같다):
    //   pick = 대상 · place = 바구니 · press = 버튼. Nav2 접근 자세는 대상에서 0.5~0.7 m 라 팔이 닿지 않는다 (팔 닿는 거리 ~0.36 m).
    //   standoff: pick 0.24 · place 0.30 · press 0.24 (ml/vla/teacher.json). 닿는 거리 안이면 팔 동작 (대체 동작 또는 모델).
    const auto& target_state = (*state)["target_xyz"].as_array();
    const double target_x = target_state.size() == 3 ? target_state[0].as_double() : 1.0;
    const double target_y = target_state.size() == 3 ? target_state[1].as_double() : 0.0;
    const double standoff = kind == "place" ? kPlaceStop : kPickStop;
    // pick: 팔 닿는 거리 안(≤ standoff+5 mm)까지 바퀴로 다가가야 마지막 grasp(target_x<0.25)가 시작된다.
    // 예전 +4 cm 는 바닥 투영 위치 오차(±3 cm)에 걸려 0.275 m 에서 멈춘 채 아무 일도 안 했다.
    const bool in_reach = target_x < standoff + (kind == "pick" ? 0.005 : 0.04) && std::abs(target_y) < 0.08;
    if (kind == "place" && in_reach) {
      stop_motion();
      std::string place_error;
      if (scripted_place(*state, period.count(), buzzer_on, place_error)) {
        srf::Json extra = srf::Json::object();
        extra["scripted_place"] = true;
        extra["bin_xyz"] = (*state)["bin_xyz"];
        extra["steps"] = step;
        return result(true, std::move(extra));
      }
      if (!place_error.empty()) logger().warn("Vla: %s", place_error.c_str());
    }
    // B: 카메라가 물체를 못 볼 만큼 가까워지면, 마지막 grasp는 IK로 보장한다.
    if (kind == "pick" && target_x < 0.25 && target_x > 0.10 && std::abs(target_y) < 0.05) {
      stop_motion();
      std::string grasp_error;
      if (scripted_grasp(*state, period.count(), buzzer_on, grasp_error)) {
        srf::Json extra = srf::Json::object();
        extra["scripted_grasp"] = true;
        extra["target_xyz"] = (*state)["target_xyz"];
        extra["steps"] = step;
        const auto holding = held();  // scripted_grasp 가 이미 흔들었다
        if (holding && !*holding) return failure("not_held: 흔들어 본 뒤 손에 없다");
        extra["held"] = holding ? srf::Json(true) : srf::Json("unknown");
        return result(true, std::move(extra));
      }
      if (!grasp_error.empty()) logger().warn("Vla: %s", grasp_error.c_str());
    }
    const bool hold_base = in_reach;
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
      if (kind == "pick") return finish_pick(std::move(extra));
      return result(true, std::move(extra));
    }
    const std::size_t run = std::min(options_.replan_steps == 0 ? chunk->size() : options_.replan_steps, chunk->size());
    for (std::size_t k = 0; k < run; ++k) {
      if (handle.is_cancel_requested() || stop_.load()) return failure("취소");
      std::string clipped;
      Action a = (*chunk)[k];
      if (target_state.size() == 3) {
        // teacher와 같은 결정론적 접근: 목표 방위로 회전, 정렬되면 standoff까지 전진.
        // 정책 v/w를 그대로 쓰면 목표 앞에서 앞뒤로 진동한다.
        const double bearing = std::atan2(target_y, target_x + 0.08);
        if (in_reach) {
          a[0] = a[1] = 0.0;
        } else {
          a[1] = std::clamp(1.2 * bearing, -0.35, 0.35);
          a[0] = std::abs(bearing) < 0.35 ? std::clamp(0.9 * (target_x - standoff), -0.04, 0.06) : 0.0;
          // 충돌 감시를 껐으니 진짜 부딪히지 않게 우리가 막는다: 앞 라이다가 0.10 m 안이면 전진하지 않는다 (물러나는 것은 허용)
          if (a[0] > 0.0 && (*state)["scan_front_min"].as_double(3.5) < 0.10) a[0] = 0.0;
        }
      } else {
        a[0] = a[1] = 0.0;
      }
      apply(a, period.count(), buzzer_on, clipped);
      if (!clipped.empty()) clipped_log = clipped;  // 마지막으로 범위 밖이었던 것
      srf::Json feedback = srf::Json::object();
      feedback["kind"] = kind;
      feedback["step"] = step;
      feedback["v"] = a[0];
      feedback["w"] = a[1];
      feedback["base_hold"] = hold_base;
      feedback["target_xyz"] = (*state)["target_xyz"];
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

srf::msgs::String Vla::handle_models(const srf::msgs::String&) {
  const auto response = srf::http::get(sidecar_base(options_.url) + "/models", options_.request_timeout_s);
  if (!response.ok) return http_error(response);
  return srf::msgs::String{response.body};
}

srf::msgs::String Vla::handle_model(const srf::msgs::String& request) {
  srf::Json body = srf::Json::parse(request.data).value_or(srf::Json::object());
  if (!body.contains("name")) body["name"] = request.data;
  const auto response = srf::http::post_json(sidecar_base(options_.url) + "/model", body.dump(),
                                             options_.request_timeout_s);
  if (!response.ok) return http_error(response);
  return srf::msgs::String{response.body};
}

}  // namespace srf_recycling_ws
