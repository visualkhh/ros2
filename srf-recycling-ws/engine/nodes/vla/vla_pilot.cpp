#include "nodes/vla/vla_pilot.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <set>

#include "nodes/mission/mission_policy.hpp"
#include "hardwares/realsense/align_depth.hpp"
#include "nodes/model_config.hpp"
#include "nodes/server_health.hpp"
#include "srf/util/env.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

namespace {

constexpr double kPi = 3.14159265358979323846;
// 관절 한계 (mission_manager arm() 과 같다) — 서버 값이 조금 넘어도 그 안으로
constexpr std::array<double, 4> kLower{-2.827433388230814, -1.790707812546182, -0.9424777960769379, -1.790707812546182};
constexpr std::array<double, 4> kUpper{2.827433388230814, 1.5707963267948966, 1.382300767579509, 2.0420352248333655};
constexpr double kGripMin = -0.010, kGripMax = 0.019;
constexpr double kMaxV = 0.15, kMaxW = 1.0;  // 학습 데이터 (조교 0.08 m/s · 0.5 rad/s) 의 두 배 안

srf::Json image_info(const srf::msgs::Image& image) {
  srf::Json info = srf::Json::object();
  info["encoding"] = image.encoding;
  info["width"] = static_cast<std::int64_t>(image.width);
  info["height"] = static_cast<std::int64_t>(image.height);
  return info;
}

}  // namespace

VlaRequest vla_request(const std::string& task, const std::vector<double>& state, const srf::msgs::Image& realsense, const srf::msgs::Image* pi,
                       const srf::msgs::Image& depth) {
  srf::Json info = srf::Json::object();
  info["task"] = task;
  auto s = srf::Json::array();
  for (const double v : state) s.push(v);
  info["state"] = s;
  info["realsense"] = image_info(realsense);
  if (pi != nullptr) info["pi"] = image_info(*pi);
  info["depth"] = image_info(depth);
  const std::string boundary = "srfvla5e1b77";
  VlaRequest request;
  request.content_type = "multipart/form-data; boundary=" + boundary;
  const auto part = [&](const std::string& name, const std::string& type) {
    request.body += "--" + boundary + "\r\nContent-Disposition: form-data; name=\"" + name + "\"\r\nContent-Type: " + type + "\r\n\r\n";
  };
  part("info", "application/json");
  request.body += info.dump() + "\r\n";
  for (const auto& [name, image] : {std::pair<const char*, const srf::msgs::Image*>{"realsense", &realsense}, {"pi", pi}, {"depth", &depth}}) {
    if (image == nullptr) continue;
    part(name, "application/octet-stream");
    request.body.append(reinterpret_cast<const char*>(image->data.data()), image->data.size());
    request.body += "\r\n";
  }
  request.body += "--" + boundary + "--\r\n";
  return request;
}

std::optional<std::vector<VlaAction>> parse_vla_reply(const std::string& body, std::string& error) {
  const auto json = srf::Json::parse(body);
  if (!json || !json->is_object()) return error = "답이 JSON 이 아니다", std::nullopt;
  if ((*json)["error"].is_string()) return error = (*json)["error"].as_string(), std::nullopt;
  const auto& rows = (*json)["actions"];
  if (!rows.is_array() || rows.as_array().empty()) return error = "actions 가 없다", std::nullopt;
  std::vector<VlaAction> out;
  for (const auto& row : rows.as_array()) {
    const std::size_t n = row.is_array() ? row.as_array().size() : 0;
    if (n != 8 && n != 6) return error = "행동은 8 개 (v10) 또는 6 개 (pick) 씩이어야 한다", std::nullopt;
    VlaAction a{};
    for (std::size_t i = 0; i < n; ++i) {
      if (!row.as_array()[i].is_number()) return error = "행동 값이 숫자가 아니다", std::nullopt;
      a[i + 8 - n] = row.as_array()[i].as_double();  // pick 6 개는 v · w (0) 뒤로
    }
    out.push_back(a);
  }
  return out;
}

std::vector<double> vla_pick_state(const std::array<double, 10>& joints, const std::array<double, 4>& offset, const std::array<double, 3>& target) {
  std::vector<double> s(joints.begin(), joints.begin() + 5);
  for (std::size_t i = 0; i < 4; ++i) s[i] -= offset[i];  // VLA 는 학습한 팔 기준으로 본다
  s.push_back(joints[9]);  // 그리퍼 전류
  s.insert(s.end(), target.begin(), target.end());
  return s;
}

std::optional<srf::msgs::Image> vla_aligned_depth(const detector::Frame& frame) {
  const auto d = detector::detect_depth(frame);
  if (!d) return std::nullopt;
  const auto& dc = d->depth_camera;
  const std::size_t step = frame.depth.step > 0 ? frame.depth.step : static_cast<std::size_t>(dc.width) * 2;
  std::vector<std::uint16_t> mm(static_cast<std::size_t>(dc.width) * static_cast<std::size_t>(dc.height));
  for (int y = 0; y < dc.height; ++y)
    for (int x = 0; x < dc.width; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * step + static_cast<std::size_t>(x) * 2;
      mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(dc.width) + static_cast<std::size_t>(x)] =
          static_cast<std::uint16_t>(frame.depth.data[at] | (frame.depth.data[at + 1] << 8));
    }
  CameraExtrinsics e;  // 사원수 → 회전 행렬 (행 우선)
  const auto& q = d->color_from_depth.rotation;
  const double r[9] = {1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w),
                       2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w),
                       2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)};
  std::copy(r, r + 9, e.r);
  e.t[0] = d->color_from_depth.translation.x, e.t[1] = d->color_from_depth.translation.y, e.t[2] = d->color_from_depth.translation.z;
  const auto& cc = d->color;
  const auto aligned = align_depth_to_color(mm, {dc.width, dc.height, dc.fx, dc.fy, dc.cx, dc.cy}, {cc.width, cc.height, cc.fx, cc.fy, cc.cx, cc.cy}, e);
  srf::msgs::Image out;
  out.header = frame.color.header;
  out.encoding = "16UC1";
  out.width = static_cast<std::uint32_t>(cc.width);
  out.height = static_cast<std::uint32_t>(cc.height);
  out.step = out.width * 2;
  out.data.resize(aligned.size() * 2);
  for (std::size_t i = 0; i < aligned.size(); ++i) out.data[2 * i] = aligned[i] & 0xff, out.data[2 * i + 1] = aligned[i] >> 8;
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

VlaPilot::VlaPilot(srf::Context& context, std::string offset_path, detector::CameraModel camera, std::string color_frame, std::string depth_frame)
    : Node(context, "vla_pilot"), offset_path_(std::move(offset_path)), camera_(camera), color_frame_(std::move(color_frame)), depth_frame_(std::move(depth_frame)) {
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
  pi_subscription_ = subscribe<srf::msgs::Image>("pi_camera/image_raw", keep(pi_), srf::QOS_SENSOR_DATA);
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
  // 모델 바꾸기: {"url": 그 정책의 서버, "name": "<run>/<step>"} → 서버에 POST /model (서버가 뒤에서 불러온다)
  create_service<srf::msgs::String, srf::msgs::String>("vla_pilot/model", [this](const srf::msgs::String& r) {
    const auto req = srf::Json::parse(r.data).value_or(srf::Json::object());
    srf::Json body = srf::Json::object();
    body["name"] = req["name"].as_string();
    const auto response = srf::http::post_json(server_base(req["url"].as_string()) + "/model", body.dump(), 10.0);
    if (response.ok && srf::Json::parse(response.body).value_or(srf::Json::object())["ok"].as_bool()) {
      std::string error;  // 다시 켜도 이 모델 (model.json)
      if (!set_configured_model("vla", req["name"].as_string(), error)) logger().warn("VlaPilot: model.json: %s", error.c_str());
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
      const std::string dir = srf::env::get("SRF_RECYCLING_WS_POLICY_DIR", SRF_RECYCLING_WS_POLICY_DIR);
      std::error_code ec;
      for (const auto& entry : std::filesystem::directory_iterator(dir, ec)) {
        if (entry.path().extension() != ".yaml" || entry.path().stem() == "schema") continue;
        try {
          urls.insert(load_mission_policy(dir, entry.path().stem().string()).policy.pick.vla.url);
        } catch (const std::exception&) {
        }
      }
      srf::Json servers = srf::Json::object();
      const std::string want = configured_model("vla");
      for (const auto& url : urls) {
        auto h = server_health(url);
        const std::string base = h["url"].as_string();
        // model.json 의 모델이 아니면 서버에 한 번 바꾸라고 보낸다 (서버마다 한 번 — 사람이 서버에서 바꿨으면 그대로 둔다)
        if (h["ok"].as_bool() && !want.empty() && h["name"].as_string() != want && applied_.insert(base).second) {
          srf::Json body = srf::Json::object();
          body["name"] = want;
          const auto r = srf::http::post_json(base + "/model", body.dump(), 10.0);
          logger().info("VlaPilot: %s 모델 → %s (model.json): %s", base.c_str(), want.c_str(), r.ok ? "보냄" : r.error.c_str());
        }
        servers[base] = std::move(h);
      }
      lock.lock();
      servers_ = servers.dump();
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

bool VlaPilot::ask(const std::string& url, const std::string& task, const std::optional<std::array<double, 3>>& target, std::string& error) {
  std::shared_ptr<const srf::msgs::Image> color, depth, pi;
  std::vector<double> state;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    color = color_, depth = depth_, pi = pi_;
    if (!joints_) return error = "joint_states 가 없다", false;
    if (target) {
      state = vla_pick_state(*joints_, joint_offset_, *target);
    } else {
      state.assign(joints_->begin(), joints_->end());
      for (std::size_t i = 0; i < 4; ++i) state[i] -= joint_offset_[i];  // VLA 는 학습한 팔 기준으로 본다
      state.insert(state.end(), {odom_v_, odom_w_, front_m_});
    }
  }
  if (!color || !depth || (!target && !pi))
    return error = std::string("카메라 영상이 없다:") + (color ? "" : " realsense") + (depth ? "" : " depth") + (target || pi ? "" : " pi"), false;
  std::optional<srf::msgs::Image> aligned;
  if (target) {  // pick: color 에 맞춘 depth (시범 depth_aligned 와 같게)
    detector::Frame frame;
    frame.color = *color, frame.depth = *depth, frame.model = camera_;
    try {
      frame.base_from_camera = tf_buffer_.lookup_transform("base_link", color_frame_).transform;
      frame.base_from_depth = tf_buffer_.lookup_transform("base_link", depth_frame_).transform;
    } catch (const std::exception& e) {
      return error = std::string("카메라 TF 없음: ") + e.what(), false;
    }
    if (!(aligned = vla_aligned_depth(frame))) return error = "depth 가 16UC1 이 아니다: " + depth->encoding, false;
  }
  Pending p{url, target ? vla_request(task, state, *color, nullptr, *aligned) : vla_request(task, state, *color, pi.get(), *depth), now()};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pending_ = std::move(p);
  }
  cv_.notify_all();
  return true;
}

void VlaPilot::send(const VlaAction& a, bool wheels) {
  if (wheels) {
    srf::msgs::Twist twist;
    twist.linear.x = std::clamp(a[0], -kMaxV, kMaxV);
    twist.angular.z = std::clamp(a[1], -kMaxW, kMaxW);
    publish<srf::msgs::Twist>("cmd_vel_recycle", twist, srf::QOS_COMMAND);
  }
  srf::msgs::JointState arm;
  arm.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  arm.position.resize(5);
  for (std::size_t i = 0; i < 4; ++i) arm.position[i] = std::clamp(a[2 + i] + joint_offset_[i], kLower[i] + 1e-4, kUpper[i] - 1e-4);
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
  // 모델 꼴: 서버 /health 의 format (pick = 집기만 — 바퀴를 안 쓴다). 못 읽으면 옛 v10 꼴
  const auto health = server_health(url);
  const bool pick = health["format"].as_string() == "pick";
  std::optional<std::array<double, 3>> target;
  if (const auto& xyz = goal["target_xyz"]; pick && xyz.is_array() && xyz.as_array().size() == 3)
    target = std::array<double, 3>{xyz.as_array()[0].as_double(), xyz.as_array()[1].as_double(), xyz.as_array()[2].as_double()};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reply_.reset();
    pending_.reset();
  }
  srf::Json result = srf::Json::object();
  int steps = 0, requests = 0, failures = 0;
  double total_ms = 0.0;
  const auto finish = [&](bool ok, const std::string& reason, const std::string& detail = "") {
    if (!pick) stop_base();
    result["ok"] = ok;
    result["format"] = pick ? "pick" : "v10";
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
  logger().info("VlaPilot: \"%s\" 시작 (%s, %s 꼴, %d 칸마다 다시 묻는다, %.0f Hz, %.0f s, 관절 offset %.2f %.2f %.2f %.2f)", task.c_str(), url.c_str(),
                pick ? "pick" : "v10", execute_steps, hz, timeout_s, joint_offset_[0], joint_offset_[1], joint_offset_[2], joint_offset_[3]);
  if (pick && !target) return finish(false, "target", "pick 모델은 goal target_xyz (base_link) 가 있어야 한다");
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
      send(a, !pick);
      ++steps;
      ++used;
      if (a[7] > 0.5) return finish(true, "done");
    } else {
      if (!pick) stop_base();  // 묶음을 다 썼는데 새 것이 아직 — 바퀴만 세우고 팔은 마지막 명령에 둔다
      if (!chunk.empty()) used = execute_steps;
    }
    while (now() < tick + period) std::this_thread::sleep_for(std::chrono::milliseconds(2));  // 로봇 시간 (시뮬 배속)
    if (now() > tick + 3.0 * period) tick = now() - period;  // 많이 밀렸으면 따라잡지 않는다
  }
}

}  // namespace srf_recycling_ws
