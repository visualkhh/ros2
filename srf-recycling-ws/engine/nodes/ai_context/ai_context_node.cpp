#include "ai_context_node.hpp"

#include <ctime>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <exception>
#include <limits>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"

#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

namespace {

// 소수 digits 자리로 반올림한 Json 숫자 (사람·LLM 이 읽기 쉽게, NaN 은 null)
srf::Json rounded(double value, int digits = 3) {
  if (!std::isfinite(value)) return srf::Json();
  const double scale = std::pow(10.0, digits);
  return srf::Json(std::round(value * scale) / scale);
}

template <class Container>
srf::Json rounded_list(const Container& values, int digits) {
  srf::Json out = srf::Json::array();
  for (const double value : values) out.push(rounded(value, digits));
  return out;
}

double yaw_of(const srf::msgs::Quaternion& q) {
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

double battery_percent(double voltage) {
  if (!std::isfinite(voltage) || voltage <= 0.0) {
    return 0.0;
  }
  // 3S Li-ion: 9.6V(0%) ~ 12.6V(100%). 참고값.
  return std::clamp((voltage - 9.6) / 3.0 * 100.0, 0.0, 100.0);
}

std::string base_url(std::string url) {
  while (!url.empty() && url.back() == '/') {
    url.pop_back();
  }
  return url;
}

std::string health_url(const std::string& url) {
  const std::string base = base_url(url);
  const std::size_t slash = base.rfind('/');
  if (slash != std::string::npos) {
    const std::string tail = base.substr(slash);
    if (tail == "/query" || tail == "/plan" || tail == "/act" || tail == "/detect") {  // vlm /query, vla /act, detect /detect
      return base.substr(0, slash) + "/health";
    }
  }
  return base + "/health";
}

std::string tags_url(const std::string& url) {
  return base_url(url) + "/api/tags";
}

std::vector<std::string> split(const std::string& text, char separator) {
  std::vector<std::string> parts;
  std::size_t start = 0;
  while (start <= text.size()) {
    const std::size_t end = text.find(separator, start);
    parts.push_back(text.substr(start, end == std::string::npos ? std::string::npos
                                                                : end - start));
    if (end == std::string::npos) {
      break;
    }
    start = end + 1;
  }
  return parts;
}

std::string field_value(const std::vector<std::string>& fields, const std::string& prefix) {
  for (const auto& field : fields) {
    if (field.rfind(prefix, 0) == 0) {
      return field.substr(prefix.size());
    }
  }
  return {};
}

std::vector<double> number_list(const std::string& text) {
  std::vector<double> values;
  for (const auto& item : split(text, ',')) {
    if (item.empty() || item == "x") {
      continue;
    }
    try {
      values.push_back(std::stod(item));
    } catch (const std::exception&) {
    }
  }
  return values;
}

std::vector<int> int_list(const std::string& text) {
  std::vector<int> values;
  for (const auto& item : split(text, ',')) {
    if (item.empty() || item == "x") {
      values.push_back(-1);
      continue;
    }
    try {
      values.push_back(std::stoi(item));
    } catch (const std::exception&) {
      values.push_back(-1);
    }
  }
  return values;
}

std::string health_detail(const srf::http::Response& response) {
  if (!response.ok) {
    return response.error.empty() ? "연결 실패" : response.error;
  }
  // sidecar /health → {"model": ...}
  return srf::Json::parse(response.body).value_or(srf::Json())["model"].as_string("ok");
}

double value_of(const srf::msgs::DiagnosticStatus& status, const std::string& key,
                double fallback = 0.0) {
  for (const auto& value : status.values) {
    if (value.key == key) {
      try {
        return std::stod(value.value);
      } catch (const std::exception&) {
        return fallback;
      }
    }
  }
  return fallback;
}

}  // namespace

AiContextNode::AiContextNode(srf::Context& context, std::string scan_topic,
                             std::string color_topic, std::string depth_topic,
                             RobotGeometry geometry, AiServerConfig servers)
    : Node(context, "robot_context"),
      scan_topic_(std::move(scan_topic)),
      color_topic_(std::move(color_topic)),
      depth_topic_(std::move(depth_topic)),
      geometry_(geometry),
      servers_(std::move(servers)) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  odom_subscription_ = subscribe<srf::msgs::Odometry>(
      "odom", [this](const srf::msgs::Odometry& message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        odom_x_ = message.pose.pose.position.x;
        odom_y_ = message.pose.pose.position.y;
        odom_yaw_ = yaw_of(message.pose.pose.orientation);
        odom_linear_ = message.twist.twist.linear.x;
        odom_angular_ = message.twist.twist.angular.z;
        odom_stamp_ = now();
        odom_seen_ = true;
      }, srf::QOS_SENSOR_DATA);
  scan_subscription_ = subscribe<srf::msgs::LaserScan>(
      scan_topic_, [this](const srf::msgs::LaserScan& message) {
        double front = std::numeric_limits<double>::infinity();
        double left = front;
        double right = front;
        double rear = front;
        for (std::size_t index = 0; index < message.ranges.size(); ++index) {
          const float raw = message.ranges[index];
          if (!std::isfinite(raw) || raw < message.range_min || raw > message.range_max) {
            continue;
          }
          const double angle = message.angle_min +
                               static_cast<double>(index) * message.angle_increment;
          const double c = std::cos(angle);
          const double s = std::sin(angle);
          if (c > 0.90) front = std::min(front, static_cast<double>(raw));
          if (c < -0.90) rear = std::min(rear, static_cast<double>(raw));
          if (s > 0.90) left = std::min(left, static_cast<double>(raw));
          if (s < -0.90) right = std::min(right, static_cast<double>(raw));
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        scan_front_ = std::isfinite(front) ? front : 0.0;
        scan_left_ = std::isfinite(left) ? left : 0.0;
        scan_right_ = std::isfinite(right) ? right : 0.0;
        scan_rear_ = std::isfinite(rear) ? rear : 0.0;
        scan_stamp_ = now();
        scan_seen_ = true;
      }, srf::QOS_SENSOR_DATA);
  joint_subscription_ = subscribe<srf::msgs::JointState>(
      "joint_states", [this](const srf::msgs::JointState& message) {
        std::vector<double> arm(4, 0.0);
        double gripper = 0.0;
        double wheel_left = 0.0, wheel_right = 0.0;
        double wheel_left_velocity = 0.0, wheel_right_velocity = 0.0;
        bool have_arm = false, have_gripper = false;
        bool have_wheel = false;
        for (std::size_t index = 0; index < message.name.size() &&
                                    index < message.position.size(); ++index) {
          const std::string& name = message.name[index];
          const double position = message.position[index];
          const double velocity = index < message.velocity.size()
                                      ? message.velocity[index] : 0.0;
          if (name == "joint1") { arm[0] = position; have_arm = true; }
          else if (name == "joint2") { arm[1] = position; have_arm = true; }
          else if (name == "joint3") { arm[2] = position; have_arm = true; }
          else if (name == "joint4") { arm[3] = position; have_arm = true; }
          else if (name == "gripper_left_joint") {
            gripper = position;
            have_gripper = true;
          } else if (name == "wheel_left_joint" || name.find("wheel_left") != std::string::npos) {
            wheel_left = position;
            wheel_left_velocity = velocity;
            have_wheel = true;
          } else if (name == "wheel_right_joint" || name.find("wheel_right") != std::string::npos) {
            wheel_right = position;
            wheel_right_velocity = velocity;
            have_wheel = true;
          }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        if (have_arm) arm_joints_ = arm;
        gripper_ = gripper;
        if (have_gripper) joints_seen_ = true;
        if (have_wheel) {
          wheel_left_pos_ = wheel_left;
          wheel_right_pos_ = wheel_right;
          wheel_left_vel_ = wheel_left_velocity;
          wheel_right_vel_ = wheel_right_velocity;
          wheel_seen_ = true;
        }
        joints_stamp_ = now();
      }, srf::QOS_DEFAULT);
  arm_status_subscription_ = subscribe<srf::msgs::String>(
      "arm_status", [this](const srf::msgs::String& message) {
        const auto fields = split(message.data, ';');
        std::vector<double> temperatures = number_list(field_value(fields, "temp="));
        std::vector<double> currents = number_list(field_value(fields, "cur="));
        std::vector<int> errors = int_list(field_value(fields, "err="));
        std::lock_guard<std::mutex> lock(state_mutex_);
        arm_present_ = field_value(fields, "present=") == "1";
        arm_temperature_ = std::move(temperatures);
        arm_current_ = std::move(currents);
        arm_error_ = std::move(errors);
        arm_status_stamp_ = now();
        arm_status_seen_ = true;
      }, srf::QOS_DEFAULT);
  diagnostics_subscription_ = subscribe<srf::msgs::DiagnosticArray>(
      "diagnostics", [this](const srf::msgs::DiagnosticArray& message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        for (const auto& status : message.status) {
          if (status.name.find("OpenCR") != std::string::npos) {
            opencr_message_ = status.message;
            battery_voltage_ = value_of(status, "battery", 0.0);
            battery_percent_ = battery_percent(battery_voltage_);
            wheel_left_temperature_ = value_of(status, "left_temperature", 0.0);
            wheel_right_temperature_ = value_of(status, "right_temperature", 0.0);
            wheel_left_current_ = value_of(status, "left_current", 0.0);
            wheel_right_current_ = value_of(status, "right_current", 0.0);
          }
        }
      }, srf::QOS_DEFAULT);
  color_subscription_ = subscribe<srf::msgs::Image>(
      color_topic_, [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        color_width_ = message.width;
        color_height_ = message.height;
        color_stamp_ = message.header.stamp > 0.0 ? message.header.stamp : now();
        color_seen_ = true;
      }, srf::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf::msgs::Image>(
      depth_topic_, [this](const srf::msgs::Image& message) {
        std::vector<double> values;
        if (message.encoding == "16UC1" && message.width > 0 && message.height > 0) {
          const std::uint32_t step = message.step > 0 ? message.step : message.width * 2;
          const std::uint32_t x0 = message.width / 3;
          const std::uint32_t x1 = message.width * 2 / 3;
          const std::uint32_t y0 = message.height / 3;
          const std::uint32_t y1 = message.height * 2 / 3;
          for (std::uint32_t y = y0; y < y1; y += 2) {
            const std::uint8_t* row = message.data.data() + static_cast<std::size_t>(y) * step;
            for (std::uint32_t x = x0; x < x1; x += 2) {
              const std::uint16_t mm = static_cast<std::uint16_t>(row[x * 2]) |
                                       (static_cast<std::uint16_t>(row[x * 2 + 1]) << 8);
              if (mm > 50 && mm < 3000) {
                values.push_back(static_cast<double>(mm) / 1000.0);
              }
            }
          }
        }
        std::lock_guard<std::mutex> lock(state_mutex_);
        depth_width_ = message.width;
        depth_height_ = message.height;
        depth_stamp_ = message.header.stamp > 0.0 ? message.header.stamp : now();
        depth_seen_ = true;
        if (!values.empty()) {
          std::sort(values.begin(), values.end());
          depth_min_ = values.front();
          depth_median_ = values[values.size() / 2];
        }
      }, srf::QOS_SENSOR_DATA);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    map_info_ = m.info;  // 칸 데이터는 안 들고 있는다 (크기·해상도·원점만)
    map_seen_ = true;
  }, srf::QOS_LATCHED);
  map_name_subscription_ = subscribe<srf::msgs::String>("map_name", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    map_name_ = m.data;
  }, srf::QOS_LATCHED);
  slam_subscription_ = subscribe<srf::msgs::String>("slam_status", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    slam_mode_ = m.data;
  }, srf::QOS_LATCHED);
  objects_subscription_ = subscribe<srf::msgs::String>("vlm/objects", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    objects_ = srf::Json::parse(m.data).value_or(srf::Json());
    objects_stamp_ = now();
  }, srf::QOS_LATCHED);
  task_subscription_ = subscribe<srf::msgs::String>("coordinator/job", [this](const srf::msgs::String& m) {
    // [job, …] (실행 중 + 최근 끝난 것). job 은 하나가 아니다: 동시에 도는 것을 LLM 이 다 알아야 한다.
    const srf::Json list = srf::Json::parse(m.data).value_or(srf::Json());
    srf::Json latest, running = srf::Json::array();
    for (const auto& job : list.as_array()) {
      latest = job;
      const std::string state = job["state"].as_string();
      if (state == "done" || state == "failed" || state == "cancelled") continue;
      srf::Json brief = srf::Json::object();
      brief["text"] = job["text"];
      brief["state"] = job["state"];
      brief["tasks"] = job["tasks"];
      running.push(std::move(brief));
    }
    std::lock_guard<std::mutex> lock(state_mutex_);
    task_ = std::move(latest);
    running_ = std::move(running);
  }, srf::QOS_LATCHED);
  schedules_subscription_ = subscribe<srf::msgs::String>("scheduler/status", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    schedules_ = srf::Json::parse(m.data).value_or(srf::Json());
  }, srf::QOS_LATCHED);
  timer_ = create_timer(0.2, [this] { update(); });
  logger().info("AiContextNode: ready scan=%s color=%s depth=%s",
                scan_topic_.c_str(), color_topic_.c_str(), depth_topic_.c_str());
  logger().info("AiContextNode: geometry footprint=%.3fx%.3f height=%.3f "
                "arm_reach=%.3f source=%s",
                geometry_.footprint[0], geometry_.footprint[1], geometry_.footprint[2],
                geometry_.arm_reach, geometry_.from_urdf ? "urdf" : "fallback");
  health_thread_ = std::thread([this] { health_loop(); });
}

AiContextNode::~AiContextNode() {
  health_stop_.store(true);
  if (health_thread_.joinable()) {
    health_thread_.join();
  }
}

void AiContextNode::health_loop() {
  while (!health_stop_.load()) {
    probe_servers();
    for (int tick = 0; tick < 30 && !health_stop_.load(); ++tick) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  }
}

void AiContextNode::probe_servers() {
  AiServerHealth llm;
  llm.enabled = servers_.llm_enabled && !servers_.llm_url.empty();
  if (llm.enabled) {
    const srf::http::Response response = srf::http::get(tags_url(servers_.llm_url), 0.8);
    // 모델 선택은 llm_server.py가 소유한다. Pi가 모델을 모르면 연결만 확인한다.
    const bool check_model = !servers_.llm_model.empty();
    const bool model_found = response.ok &&
                             (!check_model ||
                              response.body.find(servers_.llm_model) != std::string::npos);
    llm.ok = model_found;
    llm.detail = model_found
                     ? (check_model ? servers_.llm_model : health_detail(response))
                     : (response.ok ? "model not found" : health_detail(response));
  } else {
    llm.detail = "disabled";
  }
  llm.checked_at = now();

  AiServerHealth vlm;
  vlm.enabled = servers_.vlm_enabled && !servers_.vlm_url.empty();
  if (vlm.enabled) {
    const srf::http::Response response = srf::http::get(health_url(servers_.vlm_url), 0.8);
    vlm.ok = response.ok;
    vlm.detail = health_detail(response);
  } else {
    vlm.detail = "disabled";
  }
  vlm.checked_at = now();

  AiServerHealth vla;
  vla.enabled = servers_.vla_enabled && !servers_.vla_url.empty();
  if (vla.enabled) {
    const srf::http::Response response = srf::http::get(health_url(servers_.vla_url), 0.8);
    vla.ok = response.ok;
    vla.detail = health_detail(response);
  } else {
    vla.detail = "disabled";
  }
  vla.checked_at = now();

  AiServerHealth detect;
  detect.enabled = servers_.detect_enabled && !servers_.detect_url.empty();
  if (detect.enabled) {
    const srf::http::Response response = srf::http::get(health_url(servers_.detect_url), 0.8);
    detect.ok = response.ok;
    detect.detail = health_detail(response);
  } else {
    detect.detail = "disabled";
  }
  detect.checked_at = now();

  std::lock_guard<std::mutex> lock(health_mutex_);
  llm_health_ = std::move(llm);
  vlm_health_ = std::move(vlm);
  vla_health_ = std::move(vla);
  detect_health_ = std::move(detect);
}

void AiContextNode::update() {
  const double current = now();
  srf::Json out = srf::Json::object();
  out["stamp"] = rounded(current, 3);
  {
    // 사람 시각 (스케줄 "10시에", "내일" 을 알아들으려면)
    const std::time_t wall = std::time(nullptr);
    std::tm local{};
    localtime_r(&wall, &local);
    char text[64];
    std::strftime(text, sizeof(text), "%Y-%m-%d %H:%M (%a)", &local);
    out["time"] = text;
  }
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    double pose_x = odom_x_;
    double pose_y = odom_y_;
    double pose_yaw = odom_yaw_;
    std::string frame = "odom";
    bool map_ok = false;
    bool odom_ok = false;
    try {
      const auto transform = tf_buffer_.lookup_transform("map", "base_footprint",
                                                         current - 0.05);
      if (transform.header.frame_id == "map") {
        pose_x = transform.transform.translation.x;
        pose_y = transform.transform.translation.y;
        pose_yaw = yaw_of(transform.transform.rotation);
        frame = "map";
        map_ok = true;
      }
    } catch (const std::exception&) {
    }
    if (!map_ok) {
      try {
        const auto transform = tf_buffer_.lookup_transform("odom", "base_footprint",
                                                           current - 0.05);
        pose_x = transform.transform.translation.x;
        pose_y = transform.transform.translation.y;
        pose_yaw = yaw_of(transform.transform.rotation);
        frame = "odom";
        odom_ok = true;
      } catch (const std::exception&) {
      }
    }

    double camera_x = 0.0, camera_y = 0.0, camera_z = 0.0;
    double tcp_x = 0.0, tcp_y = 0.0, tcp_z = 0.0;
    bool camera_tf = false, tcp_tf = false;
    try {
      const auto transform = tf_buffer_.lookup_transform(
          "base_link", "camera_color_optical_frame", current - 0.05);
      camera_x = transform.transform.translation.x;
      camera_y = transform.transform.translation.y;
      camera_z = transform.transform.translation.z;
      camera_tf = true;
    } catch (const std::exception&) {
    }
    try {
      const auto transform = tf_buffer_.lookup_transform(
          "base_link", "end_effector_link", current - 0.05);
      tcp_x = transform.transform.translation.x;
      tcp_y = transform.transform.translation.y;
      tcp_z = transform.transform.translation.z;
      tcp_tf = true;
    } catch (const std::exception&) {
    }

    srf::Json& pose = out["pose"];
    pose["frame"] = frame;
    pose["x"] = rounded(pose_x);
    pose["y"] = rounded(pose_y);
    pose["yaw"] = rounded(pose_yaw);
    out["velocity"]["linear"] = rounded(odom_linear_);
    out["velocity"]["angular"] = rounded(odom_angular_);
    srf::Json& robot = out["robot"];
    robot["footprint"] = rounded_list(std::array<double, 2>{geometry_.footprint[0], geometry_.footprint[1]}, 3);
    robot["height"] = rounded(geometry_.footprint[2]);
    robot["arm_base"] = rounded_list(geometry_.arm_base, 3);
    robot["arm_reach"] = rounded(geometry_.arm_reach);
    robot["from_urdf"] = geometry_.from_urdf;
    srf::Json& tf = out["tf"];
    tf["map_base"] = map_ok;
    tf["odom_base"] = odom_ok;
    tf["camera_link"] = camera_tf;
    tf["tcp_link"] = tcp_tf;
    tf["camera"] = rounded_list(std::array<double, 3>{camera_x, camera_y, camera_z}, 3);
    tf["tcp"] = rounded_list(std::array<double, 3>{tcp_x, tcp_y, tcp_z}, 3);
    srf::Json& lidar = out["lidar"];
    lidar["ok"] = scan_seen_;
    lidar["age"] = rounded(scan_stamp_ > 0.0 ? current - scan_stamp_ : 999.0, 2);
    lidar["front"] = rounded(scan_front_);
    lidar["left"] = rounded(scan_left_);
    lidar["right"] = rounded(scan_right_);
    lidar["rear"] = rounded(scan_rear_);
    srf::Json& camera = out["camera"];
    camera["color_ok"] = color_seen_;
    camera["color"] = std::to_string(color_width_) + "x" + std::to_string(color_height_);
    camera["color_age"] = rounded(color_stamp_ > 0.0 ? current - color_stamp_ : 999.0, 2);
    camera["depth_ok"] = depth_seen_;
    camera["depth"] = std::to_string(depth_width_) + "x" + std::to_string(depth_height_);
    camera["depth_age"] = rounded(depth_stamp_ > 0.0 ? current - depth_stamp_ : 999.0, 2);
    camera["depth_min"] = rounded(depth_min_);
    camera["depth_median"] = rounded(depth_median_);
    double arm_max_temperature = 0.0;
    for (const double value : arm_temperature_) {
      if (std::isfinite(value)) arm_max_temperature = std::max(arm_max_temperature, value);
    }
    srf::Json& arm = out["arm"];
    arm["ok"] = joints_seen_;
    arm["joints"] = rounded_list(arm_joints_, 3);
    arm["gripper"] = rounded(gripper_);
    arm["present"] = arm_present_;
    arm["status_age"] = rounded(arm_status_stamp_ > 0.0 ? current - arm_status_stamp_ : 999.0, 1);
    arm["max_temperature"] = rounded(arm_max_temperature, 1);
    arm["temperature"] = rounded_list(arm_temperature_, 1);
    arm["current"] = rounded_list(arm_current_, 2);
    arm["error"] = srf::Json::array();
    for (const auto code : arm_error_) arm["error"].push(static_cast<std::int64_t>(code));
    srf::Json& wheels = out["wheels"];
    wheels["ok"] = wheel_seen_;
    wheels["left_pos"] = rounded(wheel_left_pos_);
    wheels["right_pos"] = rounded(wheel_right_pos_);
    wheels["left_vel"] = rounded(wheel_left_vel_);
    wheels["right_vel"] = rounded(wheel_right_vel_);
    wheels["left_temperature"] = rounded(wheel_left_temperature_, 1);
    wheels["right_temperature"] = rounded(wheel_right_temperature_, 1);
    wheels["left_current"] = rounded(wheel_left_current_, 2);
    wheels["right_current"] = rounded(wheel_right_current_, 2);
    out["battery"]["voltage"] = rounded(battery_voltage_, 2);
    out["battery"]["percent"] = rounded(battery_percent_, 1);
    out["battery"]["opencr"] = opencr_message_;
    {
      std::lock_guard<std::mutex> health_lock(health_mutex_);
      const auto health_json = [&](const AiServerHealth& health) {
        srf::Json entry = srf::Json::object();
        entry["enabled"] = health.enabled;
        entry["ok"] = health.ok;
        entry["age"] = rounded(health.checked_at > 0.0 ? current - health.checked_at : 999.0, 1);
        entry["detail"] = health.detail;
        return entry;
      };
      out["servers"]["llm"] = health_json(llm_health_);
      out["servers"]["vlm"] = health_json(vlm_health_);
      out["servers"]["vla"] = health_json(vla_health_);
      out["servers"]["detect"] = health_json(detect_health_);
    }
    // 지도
    if (map_seen_) {
      srf::Json& map = out["map"];
      map["name"] = map_name_;
      map["slam"] = slam_mode_;
      map["resolution"] = map_info_.resolution;
      map["width_m"] = rounded(map_info_.width * map_info_.resolution, 1);
      map["height_m"] = rounded(map_info_.height * map_info_.resolution, 1);
      map["origin"] = rounded_list(std::array<double, 2>{map_info_.origin.position.x, map_info_.origin.position.y}, 2);
    }
    // 아는 장소 (지도 마커 전부) · 구역
    out["markers"] = srf::Json::array();
    for (const auto& m : markers_.markers) {
      srf::Json marker = srf::Json::object();
      marker["name"] = m.name;
      marker["kind"] = m.kind;
      marker["xy"] = rounded_list(std::array<double, 2>{m.pose.position.x, m.pose.position.y}, 2);
      marker["yaw"] = rounded(yaw_of(m.pose.orientation));
      marker["properties"] = srf::Json::object();
      for (const auto& kv : m.properties) marker["properties"][kv.key] = kv.value;
      out["markers"].push(std::move(marker));
    }
    out["zones"] = srf::Json::array();
    for (const auto& z : markers_.zones) {
      srf::Json zone = srf::Json::object();
      zone["name"] = z.name;
      zone["kind"] = z.kind;
      zone["properties"] = srf::Json::object();
      for (const auto& kv : z.properties) zone["properties"][kv.key] = kv.value;
      out["zones"].push(std::move(zone));
    }
    // VLM 이 본 물체 (몇 초 전인지 같이)
    if (objects_.is_object()) {
      out["objects"]["age"] = rounded(current - objects_stamp_, 1);
      out["objects"]["items"] = objects_["objects"];
    }
    if (task_.is_object()) out["job"] = task_;
    out["jobs"] = running_.is_array() ? running_ : srf::Json::array();
    // 스케줄: 이름·cron·할 일·다음 실행·마지막 결과 (LLM 이 "그 스케줄"을 이름으로 찾게)
    out["schedules"] = srf::Json::array();
    for (const auto& job : schedules_["jobs"].as_array()) {
      srf::Json j = srf::Json::object();
      for (const char* key : {"name", "cron", "goal", "enabled", "next_run", "last_state", "running"}) j[key] = job[key];
      out["schedules"].push(std::move(j));
    }
  }
  {
    std::string frames;  // child<-parent
    for (const auto& frame : tf_buffer_.all_frames()) {
      if (const auto parent = tf_buffer_.parent_of(frame)) frames += (frames.empty() ? "" : ", ") + frame + "<-" + *parent;
    }
    out["tf"]["frames"] = frames;
  }
  publish<srf::msgs::String>("robot_context", srf::msgs::String{out.dump()}, srf::QOS_DEFAULT);
}

}  // namespace srf_recycling_ws
