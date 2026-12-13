#include "nodes/vla/vla_pilot.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <limits>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <set>

#include "hardwares/realsense/align_depth.hpp"
#include "nodes/detect/perception.hpp"
#include "nodes/mission/mission_policy.hpp"
#include "srf/tf/math.hpp"
#include "nodes/model_config.hpp"
#include "nodes/server_health.hpp"
#include "srf/util/env.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGripMin = -0.010, kGripMax = 0.0175;  // 열림 17.5 mm 가 끝 — 넘기면 끝에 걸려 과부하 (사용자 2026-12-11)
constexpr double kMaxV = 0.15, kMaxW = 1.0;  // 학습 데이터 (조교 0.08 m/s · 0.5 rad/s) 의 두 배 안

srf::Json image_info(const srf::msgs::Image& image) {
  srf::Json info = srf::Json::object();
  info["encoding"] = image.encoding;
  info["width"] = static_cast<std::int64_t>(image.width);
  info["height"] = static_cast<std::int64_t>(image.height);
  return info;
}

}  // namespace

VlaRequest vla_request(const std::string& task, const std::vector<double>& state, const srf::msgs::Image& realsense,
                       const srf::msgs::Image& depth) {
  srf::Json info = srf::Json::object();
  info["task"] = task;
  auto s = srf::Json::array();
  for (const double v : state) s.push(v);
  info["state"] = s;
  info["realsense"] = image_info(realsense);
  info["depth"] = image_info(depth);
  const std::string boundary = "srfvla5e1b77";
  VlaRequest request;
  request.content_type = "multipart/form-data; boundary=" + boundary;
  const auto part = [&](const std::string& name, const std::string& type) {
    request.body += "--" + boundary + "\r\nContent-Disposition: form-data; name=\"" + name + "\"\r\nContent-Type: " + type + "\r\n\r\n";
  };
  part("info", "application/json");
  request.body += info.dump() + "\r\n";
  for (const auto& [name, image] : {std::pair<const char*, const srf::msgs::Image*>{"realsense", &realsense}, {"depth", &depth}}) {
    part(name, "application/octet-stream");
    request.body.append(reinterpret_cast<const char*>(image->data.data()), image->data.size());
    request.body += "\r\n";
  }
  request.body += "--" + boundary + "--\r\n";
  return request;
}

srf::msgs::Image align_depth_for_vla(const srf::msgs::Image& color, const srf::msgs::Image& depth, const srf::msgs::Transform& color_from_depth) {
  const detector::CameraModel model;  // 컬러 69° · 깊이 87° (시뮬 D435 · 검출기와 같다)
  const auto pinhole = [](int w, int h, double hfov_deg) {
    CameraIntrinsics k;
    k.width = w, k.height = h;
    k.fx = k.fy = (w / 2.0) / std::tan(hfov_deg * 3.14159265358979323846 / 360.0);
    k.cx = w / 2.0, k.cy = h / 2.0;
    return k;
  };
  const auto ck = pinhole(static_cast<int>(color.width), static_cast<int>(color.height), model.color_hfov_deg);
  const auto dk = pinhole(static_cast<int>(depth.width), static_cast<int>(depth.height), model.depth_hfov_deg);
  CameraExtrinsics e;
  const auto o = srf::tfmath::apply(color_from_depth, srf::msgs::Vector3{0, 0, 0});
  for (int col = 0; col < 3; ++col) {  // 회전 행렬 열 = 축 단위 벡터를 옮긴 것 − 원점
    const auto v = srf::tfmath::apply(color_from_depth, srf::msgs::Vector3{col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    e.r[0 * 3 + col] = v.x - o.x, e.r[1 * 3 + col] = v.y - o.y, e.r[2 * 3 + col] = v.z - o.z;
  }
  e.t[0] = o.x, e.t[1] = o.y, e.t[2] = o.z;
  const std::size_t step = depth.step > 0 ? depth.step : depth.width * 2;
  std::vector<std::uint16_t> mm(static_cast<std::size_t>(depth.width) * depth.height);
  for (std::uint32_t y = 0; y < depth.height; ++y)
    for (std::uint32_t x = 0; x < depth.width; ++x) {
      const std::size_t at = y * step + x * 2;
      mm[static_cast<std::size_t>(y) * depth.width + x] = static_cast<std::uint16_t>(depth.data[at] | (depth.data[at + 1] << 8));
    }
  const auto aligned = align_depth_to_color(mm, dk, ck, e);
  srf::msgs::Image out;
  out.header = color.header;
  out.width = color.width, out.height = color.height, out.encoding = "16UC1", out.step = color.width * 2;
  out.data.resize(aligned.size() * 2);
  std::memcpy(out.data.data(), aligned.data(), out.data.size());
  return out;
}

std::optional<std::vector<VlaAction>> parse_vla_reply(const std::string& body, std::string& error) {
  const auto json = srf::Json::parse(body);
  if (!json || !json->is_object()) return error = "답이 JSON 이 아니다", std::nullopt;
  if ((*json)["error"].is_string()) return error = (*json)["error"].as_string(), std::nullopt;
  const auto& rows = (*json)["actions"];
  if (!rows.is_array() || rows.as_array().empty()) return error = "actions 가 없다", std::nullopt;
  std::vector<VlaAction> out;
  for (const auto& row : rows.as_array()) {
    if (!row.is_array() || row.as_array().size() != 8) return error = "행동은 8 개씩이어야 한다", std::nullopt;
    VlaAction a{};
    for (std::size_t i = 0; i < 8; ++i) {
      if (!row.as_array()[i].is_number()) return error = "행동 값이 숫자가 아니다", std::nullopt;
      a[i] = row.as_array()[i].as_double();
    }
    out.push_back(a);
  }
  return out;
}

double vla_front_m(const srf::msgs::LaserScan& scan) {
  double best = 3.0;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = std::remainder(scan.angle_min + static_cast<double>(i) * scan.angle_increment, 2.0 * kPi);
    const double r = scan.ranges[i];
    if (std::abs(angle) <= 20.0 * kPi / 180.0 && std::isfinite(r) && r > 0.0) best = std::min(best, r);
  }
  return best;
}

VlaPilot::VlaPilot(srf::Context& context, std::string offset_path) : Node(context, "vla_pilot"), offset_path_(std::move(offset_path)) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  const auto keep = [this](std::shared_ptr<const srf::msgs::Image>& slot) {
    return [this, &slot](const srf::msgs::Image& m) {
      auto copy = std::make_shared<const srf::msgs::Image>(m);
      std::lock_guard<std::mutex> lock(mutex_);
      slot = std::move(copy);
    };
  };
  color_subscription_ = subscribe<srf::msgs::Image>("camera/color/image_raw", keep(color_), srf::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf::msgs::Image>("camera/depth/image_rect_raw", keep(depth_), srf::QOS_SENSOR_DATA);
  joint_subscription_ = subscribe<srf::msgs::JointState>("joint_states", [this](const srf::msgs::JointState& m) {
    static const std::array<const char*, 5> names{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    std::array<double, 10> q{};
    for (std::size_t k = 0; k < names.size(); ++k) {
      const auto at = std::find(m.name.begin(), m.name.end(), names[k]);
      const auto i = static_cast<std::size_t>(at - m.name.begin());
      if (at == m.name.end() || i >= m.position.size()) return;
      q[k] = m.position[i];
      q[5 + k] = i < m.effort.size() && std::isfinite(m.effort[i]) ? m.effort[i] : 0.0;  // 모터 전류 (A)
    }
    std::lock_guard<std::mutex> lock(mutex_);
    joints_ = q;
  });
  odom_subscription_ = subscribe<srf::msgs::Odometry>("odom", [this](const srf::msgs::Odometry& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    odom_v_ = m.twist.twist.linear.x;
    odom_w_ = m.twist.twist.angular.z;
  });
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    const double front = vla_front_m(m);
    std::lock_guard<std::mutex> lock(mutex_);
    front_m_ = front;
  }, srf::QOS_SENSOR_DATA);
  requester_ = std::thread([this] {
    std::unique_lock<std::mutex> lock(mutex_);
    for (;;) {
      cv_.wait(lock, [this] { return closing_ || pending_.has_value(); });
      if (closing_) return;
      Pending p = std::move(*pending_);
      pending_.reset();
      busy_ = true;
      lock.unlock();
      Reply reply;
      reply.obs_time = p.obs_time;
      const auto t0 = std::chrono::steady_clock::now();
      const double at_ms = std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
      const auto response = srf::http::post(p.url, p.request.content_type, p.request.body, 5.0);
      reply.ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      if (!response.ok && response.body.empty()) reply.error = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
      else reply.actions = parse_vla_reply(response.body, reply.error);
      lock.lock();
      busy_ = false;
      req_at_ms_ = at_ms, req_ms_ = std::round(reply.ms);
      ++requests_;
      res_body_ = !response.body.empty() ? response.body.substr(0, 8192) : "(응답 없음) " + reply.error;
      if (reply.actions) ++responses_, response_ms_ += reply.ms;
      reply_ = std::move(reply);
    }
  });
  server_ = std::make_unique<Server>(context, "vla_pick", [this](Handle& handle) { return run(handle); });
  // 모델 바꾸기: {"url": 그 정책의 서버, "name": "<run>/<step>"} → model.json 에 적고 서버에 POST /load/<name> (서버가 뒤에서 미리 올린다)
  create_service<srf::msgs::String, srf::msgs::String>("vla_pilot/model", [this](const srf::msgs::String& r) {
    const auto req = srf::Json::parse(r.data).value_or(srf::Json::object());
    std::string error;
    if (req["pick_mode"].is_string()) {  // 집기 방식 ({"pick_mode": "script"|"vla"|"claude"|""}) — model.json planner.mode, "" = 정책대로 (사용자 2026-12-11)
      const std::string m = req["pick_mode"].as_string();
      srf::Json out = srf::Json::object();
      if (m != "" && m != "script" && m != "vla" && m != "claude") {
        out["ok"] = false;
        out["error"] = "pick_mode 는 script · vla · claude · \"\"";
      } else {
        out["ok"] = set_configured_value("planner", "mode", m, error);
        if (!error.empty()) out["error"] = error;
      }
      return srf::msgs::String{out.dump()};
    }
    if (req["planner_url"].is_string()) {  // Claude 쥘 곳 서버 · 모델 ({"planner_url": ".../<provider>/<model>/vla"}) — model.json planner.url, 줍기 (Claude) 가 쓴다 (사용자 2026-12-11)
      srf::Json out = srf::Json::object();
      out["ok"] = set_configured_value("planner", "url", req["planner_url"].as_string(), error);
      if (!error.empty()) out["error"] = error;
      return srf::msgs::String{out.dump()};
    }
    if (req["name"].as_string().empty()) {  // 서버만 고른다 ({"url"}) — 다시 켜도 이 서버 (model.json vla.url), 집기도 이 서버로 (사용자 2026-12-11)
      srf::Json out = srf::Json::object();
      out["ok"] = set_configured_value("vla", "url", req["url"].as_string(), error);
      if (!error.empty()) out["error"] = error;
      return srf::msgs::String{out.dump()};
    }
    const auto response = srf::http::post_json(server_base(req["url"].as_string()) + "/load/" + req["name"].as_string(), "{}", 10.0);
    if (response.ok && srf::Json::parse(response.body).value_or(srf::Json::object())["ok"].as_bool()) {
      // 다시 켜도 이 모델 · 이 서버 (model.json)
      if (!set_configured_model("vla", req["name"].as_string(), error) || !set_configured_value("vla", "url", req["url"].as_string(), error))
        logger().warn("VlaPilot: model.json: %s", error.c_str());
    }
    if (!response.body.empty()) return srf::msgs::String{response.body};
    srf::Json out = srf::Json::object();
    out["ok"] = false;
    out["error"] = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
    return srf::msgs::String{out.dump()};
  });
  progress("idle", "", "", 0, 0, 0.0);
  health_ = std::thread([this] {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!closing_) {
      std::set<std::string> urls;  // 정책 파일들의 VLA 서버 + 지금 쓰는 것
      if (progress_["url"].is_string() && !progress_["url"].as_string().empty()) urls.insert(progress_["url"].as_string());
      lock.unlock();
      if (const auto chosen = configured_value("vla", "url"); !chosen.empty()) urls.insert(chosen);  // viz 에서 고른 서버
      const std::string dir = srf::env::get("SRF_RECYCLING_WS_POLICY_DIR", SRF_RECYCLING_WS_POLICY_DIR);
      std::error_code ec;
      std::set<std::string> planner_urls;  // Claude 쥘 곳 서버: 정책 파일들의 pick.planner.url + model.json 에 고른 것
      if (const auto chosen = configured_value("planner", "url"); !chosen.empty()) planner_urls.insert(chosen);
      std::string planner_default;
      for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.path().extension() != ".yaml" || entry.path().stem() == "schema") continue;
        try {
          const auto policy = load_mission_policy(dir, entry.path().stem().string()).policy;
          urls.insert(policy.pick.vla.url);
          planner_urls.insert(policy.pick.planner.url);
          if (entry.path().stem() == srf::env::get("SRF_MISSION_POLICY", "default")) planner_default = policy.pick.planner.url;
        } catch (const std::exception&) {
        }
      }
      srf::Json planners = srf::Json::object();
      for (const auto& url : planner_urls) {
        auto h = server_health(url);
        planners[h["url"].as_string()] = std::move(h);
      }
      srf::Json servers = srf::Json::object();
      const std::string want = configured_model("vla");
      for (const auto& url : urls) {
        auto h = server_health(url);
        const std::string base = h["url"].as_string();
        // model.json 의 모델이 서버에 안 올라와 있으면 미리 올리라고 한 번 보낸다 (서버 · 모델마다 한 번 — 첫 집기 요청이 불러오기를 기다리지 않게)
        bool loaded = false;
        for (const auto& m : h["loaded"].as_array()) loaded = loaded || m["name"].as_string() == want;
        if (h["ok"].as_bool() && !want.empty() && !loaded && applied_.insert(base + "|" + want).second) {
          const auto r = srf::http::post_json(base + "/load/" + want, "{}", 10.0);
          logger().info("VlaPilot: %s 에 %s 를 올린다 (model.json): %s", base.c_str(), want.c_str(), r.ok ? "보냄" : r.error.c_str());
        }
        servers[base] = std::move(h);
      }
      lock.lock();
      servers_ = servers.dump();
      planner_servers_ = planners.dump();
      planner_default_ = planner_default;
      lock.unlock();
      publish_status();
      lock.lock();
      cv_.wait_for(lock, std::chrono::seconds(3), [this] { return closing_; });
    }
  });
  logger().info("VlaPilot: ready (action=vla_pick)");
}

VlaPilot::~VlaPilot() {
  server_.reset();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    closing_ = true;
  }
  cv_.notify_all();
  if (requester_.joinable()) requester_.join();
  if (health_.joinable()) health_.join();
}

bool VlaPilot::ask(const std::string& url, const std::string& task, const std::array<double, 3>& target, std::string& error) {
  std::shared_ptr<const srf::msgs::Image> color, depth;
  std::vector<double> state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    color = color_, depth = depth_;
    if (!joints_) return error = "joint_states 가 없다", false;
    // pick 모델 state 9 (ml/vla/to_lerobot.py FORMATS pick): 관절 4 · 그리퍼 위치 · 그리퍼 전류 · 대상 xyz (base_link)
    state.assign(joints_->begin(), joints_->begin() + 5);
    for (std::size_t i = 0; i < 4; ++i) state[i] -= joint_offset_[i];  // VLA 는 학습한 팔 기준으로 본다
    state.push_back((*joints_)[9]);
    state.insert(state.end(), target.begin(), target.end());
  }
  if (!color || !depth) return error = std::string("카메라 영상이 없다:") + (color ? "" : " realsense") + (depth ? "" : " depth"), false;
  // 깊이는 컬러에 맞춰 보낸다 — pick 학습 데이터 (depth_aligned) 와 같게. 원본 (깊이 카메라 87° · 다른 자리) 을 보내 모델이 첫 묶음에 바로 done 을 냈다 (사용자 2026-12-14)
  srf::msgs::Image aligned;
  try {
    aligned = align_depth_for_vla(*color, *depth, tf_buffer_.lookup_transform("camera_color_optical_frame", "camera_depth_optical_frame").transform);
  } catch (const std::exception& e) {
    return error = std::string("깊이 → 컬러 정렬 TF 가 없다: ") + e.what(), false;
  }
  // 모델은 주소 경로로 (tools/vla_server.py — detect_server 와 같은 꼴): <서버>/act/<run>/<step>, 모델은 model.json 의 vla
  const std::string model = configured_model("vla");
  Pending p{model.empty() ? url : server_base(url) + "/act/" + model, vla_request(task, state, *color, aligned), now()};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = std::move(p);
  }
  cv_.notify_all();
  return true;
}

void VlaPilot::send(const VlaAction& a) {
  srf::msgs::Twist twist;
  twist.linear.x = std::clamp(a[0], -kMaxV, kMaxV);
  twist.angular.z = std::clamp(a[1], -kMaxW, kMaxW);
  publish<srf::msgs::Twist>("cmd_vel_recycle", twist, srf::QOS_COMMAND);
  srf::msgs::JointState arm;
  arm.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  arm.position.resize(5);
  for (std::size_t i = 0; i < 4; ++i) arm.position[i] = std::clamp(a[2 + i] + joint_offset_[i], kArmLower[i] + 1e-4, kArmUpper[i] - 1e-4);  // 서버 값이 조금 넘어도 한계 안으로
  arm.position[4] = std::clamp(a[6], kGripMin, kGripMax);
  publish<srf::msgs::JointState>("arm_joint_command_mission", arm);
}

void VlaPilot::progress(const std::string& state, const std::string& task, const std::string& url, int steps, int requests, double mean_ms) {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    progress_["state"] = state;
    progress_["task"] = task;
    progress_["url"] = url;
    progress_["steps"] = steps;
    progress_["requests"] = requests;
    progress_["mean_ms"] = mean_ms;
  }
  publish_status();
}

void VlaPilot::publish_status() {
  srf::Json out;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    out = progress_;
    out["last"] = srf::Json::parse(last_).value_or(srf::Json());
    out["servers"] = srf::Json::parse(servers_).value_or(srf::Json::object());
    out["model"] = configured_model("vla");  // 로봇이 쓸 모델 (model.json) — 서버의 name 은 그 서버가 마지막에 올린 것이라 다를 수 있다
    out["chosen"] = configured_value("vla", "url");  // viz 에서 고른 서버 (model.json) — 없으면 "" (정책 파일의 서버)
    srf::Json planner = srf::Json::object();  // Claude 쥘 곳: 서버마다 /health · 집기가 쓸 주소 (model.json planner.url, 없으면 정책)
    planner["servers"] = srf::Json::parse(planner_servers_).value_or(srf::Json::object());
    const auto planner_chosen = configured_value("planner", "url");
    planner["chosen"] = planner_chosen.empty() ? planner_default_ : planner_chosen;
    planner["mode"] = configured_value("planner", "mode");  // 집기 방식 (model.json) — "" 이면 정책대로
    out["planner"] = planner;
    out["req_at"] = req_at_ms_;
    out["req_ms"] = req_ms_;
    out["res_body"] = res_body_;
    srf::Json stats = srf::Json::object();
    stats["requests"] = static_cast<std::int64_t>(requests_);
    stats["responses"] = static_cast<std::int64_t>(responses_);
    stats["mean_ms"] = responses_ ? std::round(response_ms_ / static_cast<double>(responses_)) : 0.0;
    out["stats"] = stats;
  }
  publish<srf::msgs::String>("vla_pilot/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

void VlaPilot::stop_base() { publish<srf::msgs::Twist>("cmd_vel_recycle", srf::msgs::Twist{}, srf::QOS_COMMAND); }

srf::msgs::String VlaPilot::run(Handle& handle) {
  const auto goal = srf::Json::parse(handle.goal().data).value_or(srf::Json::object());
  const std::string task = goal["task"].as_string("pick up the can");
  const std::string url = goal["url"].as_string("http://pa200.local:8766/act");
  const int execute_steps = std::max<int>(1, static_cast<int>(goal["execute_steps"].as_int(5)));
  const double timeout_s = goal["timeout_s"].as_double(40.0);
  const double hz = std::clamp(goal["hz"].as_double(10.0), 1.0, 50.0);
  const double period = 1.0 / hz;
  // 대상 자리 (base_link xyz) — pick 모델 state 의 target_x · y · z (학습: 물체 가운데, vla_demos target_xyz). 몸은 서 있어 한 번 받은 값 그대로
  const auto& tj = goal["target"].as_array();
  const std::array<double, 3> target{tj.size() > 0 ? tj[0].as_double() : 0.0, tj.size() > 1 ? tj[1].as_double() : 0.0, tj.size() > 2 ? tj[2].as_double() : 0.0};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reply_.reset();
    pending_.reset();
  }
  srf::Json result = srf::Json::object();
  int steps = 0, requests = 0, failures = 0;
  double total_ms = 0.0;
  const auto finish = [&](bool ok, const std::string& reason, const std::string& detail = "") {
    stop_base();
    result["ok"] = ok;
    result["reason"] = reason;
    if (!detail.empty()) result["detail"] = detail;
    result["steps"] = steps;
    result["requests"] = requests;
    result["mean_ms"] = requests > 0 ? total_ms / requests : 0.0;
    result["task"] = task;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      last_ = result.dump();
    }
    progress("idle", task, url, steps, requests, requests > 0 ? total_ms / requests : 0.0);
    logger().info("VlaPilot: \"%s\" 끝 — %s %s (행동 %d 칸, 요청 %d 번, 평균 %.0f ms)", task.c_str(), reason.c_str(), detail.c_str(), steps, requests,
                  requests > 0 ? total_ms / requests : 0.0);
    return srf::msgs::String{result.dump()};
  };
  {  // 관절 offset — 파일만 고치면 다음 집기부터 (없으면 0)
    std::array<double, 4> offset{};
    std::ifstream in(offset_path_);
    std::stringstream text;
    text << in.rdbuf();
    if (const auto json = in ? srf::Json::parse(text.str()) : std::nullopt; json && (*json)["vla_joint_offset_rad"].is_array())
      for (std::size_t i = 0; i < 4 && i < (*json)["vla_joint_offset_rad"].as_array().size(); ++i) offset[i] = (*json)["vla_joint_offset_rad"].as_array()[i].as_double();
    std::lock_guard<std::mutex> lock(mutex_);
    joint_offset_ = offset;
  }
  logger().info("VlaPilot: \"%s\" 시작 (%s, %d 칸마다 다시 묻는다, %.0f Hz, %.0f s, 관절 offset %.2f %.2f %.2f %.2f)", task.c_str(), url.c_str(), execute_steps, hz, timeout_s,
                joint_offset_[0], joint_offset_[1], joint_offset_[2], joint_offset_[3]);
  std::vector<VlaAction> chunk;
  double chunk_t0 = 0.0;
  int used = execute_steps;  // 첫 바퀴에 바로 묻는다
  std::string error;
  const double t_start = now();
  double t_status = -1.0;
  for (double tick = now();; tick += period) {
    if (now() - t_status >= 1.0) {  // 1 초마다 진행
      t_status = now();
      progress("running", task, url, steps, requests, requests > 0 ? total_ms / requests : 0.0);
    }
    if (handle.is_cancel_requested()) return finish(false, "cancel");
    const double t = now();
    if (t - t_start > timeout_s) return finish(false, "timeout");
    std::optional<Reply> reply;
    bool idle = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      reply.swap(reply_);
      idle = !busy_ && !pending_;
    }
    if (reply) {
      ++requests;
      total_ms += reply->ms;
      if (!reply->actions) {
        logger().warn("VlaPilot: 서버 (%s): %s", url.c_str(), reply->error.c_str());
        if (++failures >= 3) return finish(false, "server", reply->error);
      } else {
        failures = 0;
        chunk = std::move(*reply->actions);
        chunk_t0 = reply->obs_time;
        used = 0;
      }
    }
    if (idle && !reply && used >= execute_steps) {
      if (!ask(url, task, target, error)) {
        if (t - t_start > 3.0) return finish(false, "camera", error);  // 켜진 직후는 첫 영상을 기다린다
      } else {
        idle = false;
      }
    }
    const auto index = static_cast<std::size_t>(std::max(0.0, std::floor((t - chunk_t0) / period + 1e-6)));  // 관측 뒤 지난 칸
    if (!chunk.empty() && index < chunk.size()) {
      const auto& a = chunk[index];
      send(a);
      ++steps;
      ++used;
      if (a[7] > 0.5) return finish(true, "done");
    } else {
      stop_base();  // 묶음을 다 썼는데 새 것이 아직 — 바퀴만 세우고 팔은 마지막 명령에 둔다
      if (!chunk.empty()) used = execute_steps;
    }
    while (now() < tick + period) std::this_thread::sleep_for(std::chrono::milliseconds(2));  // 로봇 시간 (시뮬 배속)
    if (now() > tick + 3.0 * period) tick = now() - period;  // 많이 밀렸으면 따라잡지 않는다
  }
}

}  // namespace srf_recycling_ws
