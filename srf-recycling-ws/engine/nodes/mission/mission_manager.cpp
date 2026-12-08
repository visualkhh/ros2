#include "mission_manager.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <thread>

#include "srf/qos.hpp"

#include "srf/tf/math.hpp"
#include <filesystem>

#include "srf/util/env.hpp"
#include "srf/util/json.hpp"

#ifndef SRF_RECYCLING_WS_POLICY_DIR
#define SRF_RECYCLING_WS_POLICY_DIR "artifacts/policy/mission"
#endif

namespace srf_recycling_ws {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  // "중지하고 처음위치로" · "처음위치로" · "원위치" · "복귀" → 하던 것을 멈추고 출발 자리로
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류는 나누지 않는다: 보이는 것을 다 집어 종류대로 회수통에 넣는다
  if (has("분리수거") || has("recycle")) return "recycle";
  return std::nullopt;
}

std::vector<srf::msgs::Pose2D> search_route(const srf::msgs::MapMarkers& markers) {
  std::vector<std::pair<int, srf::msgs::Pose2D>> found;
  for (const auto& m : markers.markers) {
    if (m.kind != "search" || m.name.rfind("search_", 0) != 0) continue;
    try {
      found.push_back({std::stoi(m.name.substr(7)), {m.pose.position.x, m.pose.position.y, srf::tfmath::yaw_of(m.pose.orientation)}});
    } catch (const std::exception&) {  // search_ 뒤가 번호가 아니다
    }
  }
  std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<srf::msgs::Pose2D> route;
  for (const auto& [n, pose] : found) route.push_back(pose);
  return route;
}

namespace {

constexpr double kPi = 3.14159265358979323846;
// 판단 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기는 정책 파일 (pol_, artifacts/policy/mission/) — 여기는 로봇 사양만
// 손목 카메라 화면 세로 가운데에 r (base_link) 앞 바닥 물체가 오는 고개 (joint4, 보는 자세 joint2·3) — 시뮬 눈 검출 1,800 장의 가운데값 (2026-12-07)
double head_tilt_for(double r, const Table& k) {  // k = 정책 head.tilt_table [[거리, joint4], …] (거리 오름차순)
  if (k.empty()) return 0.9;
  if (r <= k.front()[0]) return k.front()[1];
  for (std::size_t i = 1; i < k.size(); ++i)
    if (r <= k[i][0]) return k[i - 1][1] + (k[i][1] - k[i - 1][1]) * (r - k[i - 1][0]) / (k[i][0] - k[i - 1][0]);
  return k.back()[1];
}
constexpr double kArmYawX = 0.08;    // joint1 축이 base_link 뒤 0.08 m

template <class M>  // MapMarker · MapZone
std::string prop(const M& m, const std::string& key) {
  for (const auto& kv : m.properties) {
    if (kv.key == key) return kv.value;
  }
  return {};
}

// OpenMANIPULATOR-X 기하 (v1 arm_reaches, simulator/robot/arm_ik.hpp 와 같다): 손끝 (base_link) 을 그 pitch (rad, 아래로 +) 로 둘 수 있나
bool arm_reaches(const srf::msgs::Point& tcp, double pitch, double footprint_z) {
  const double X = std::hypot(tcp.y, tcp.x + 0.080), Z = tcp.z - footprint_z - 0.1775;
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  const double wx = X - c * std::cos(pitch), wz = Z + c * std::sin(pitch);
  const double cosine = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b);
  if (std::abs(cosine) > 1.0) return false;
  const double gamma = std::acos(cosine);
  const double alpha = std::atan2(wz, wx) + std::atan2(b * std::sin(gamma), a + b * std::cos(gamma));
  const double q2 = e0 - alpha, q3 = gamma - e0, q4 = pitch - q2 - q3;
  return q2 >= -kPi * 0.57 && q2 <= kPi * 0.5 && q3 >= -kPi * 0.3 && q3 <= kPi * 0.44 && q4 >= -kPi * 0.57 && q4 <= kPi * 0.65;
}

}  // namespace

std::optional<srf::msgs::Point> front_point(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& base_from_scan, double half_width) {
  std::optional<srf::msgs::Point> best;
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r <= scan.range_min) continue;
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const auto p = srf::tfmath::apply(base_from_scan, srf::msgs::Point{r * std::cos(angle), r * std::sin(angle), 0.0});
    if (p.x <= 0.07 || std::abs(p.y) >= half_width) continue;  // 몸 앞 끝 (0.069) 뒤 — 몸 옆·위 점이다
    if (!best || p.x < best->x) best = p;
  }
  return best;
}

std::optional<std::pair<double, double>> front_extent(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& base_from_scan,
                                                     const srf::msgs::Point& front) {
  std::vector<double> ys;  // 앞 점 깊이 둘레 (앞 3 cm ~ 뒤 15 cm) 의 라이다 점들 옆 (y)
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double r = scan.ranges[i];
    if (!std::isfinite(r) || r <= scan.range_min) continue;
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const auto p = srf::tfmath::apply(base_from_scan, srf::msgs::Point{r * std::cos(angle), r * std::sin(angle), 0.0});
    if (p.x > 0.07 && p.x >= front.x - 0.03 && p.x <= front.x + 0.15 && std::abs(p.y) < 0.5) ys.push_back(p.y);
  }
  if (ys.empty()) return std::nullopt;
  std::sort(ys.begin(), ys.end());
  std::size_t at = 0;
  for (std::size_t k = 1; k < ys.size(); ++k)
    if (std::abs(ys[k] - front.y) < std::abs(ys[at] - front.y)) at = k;
  if (std::abs(ys[at] - front.y) > 0.03) return std::nullopt;
  std::size_t lo = at, hi = at;  // 앞 점에서 양옆으로: 점 사이가 4 cm 넘게 벌어지면 (깊이가 멀리 튄다) 그 물체 끝
  while (lo > 0 && ys[lo] - ys[lo - 1] < 0.04) --lo;
  while (hi + 1 < ys.size() && ys[hi + 1] - ys[hi] < 0.04) ++hi;
  return std::make_pair(ys[lo], ys[hi]);
}

std::vector<SeenObject> parse_seen(const srf::Json& seen, bool with_boxes) {
  std::vector<SeenObject> out;
  if (!seen["objects"].is_array()) return out;
  for (const auto& o : seen["objects"].as_array()) {
    const auto& base = o["base"];
    const auto& box = o["bbox"];
    const bool has_base = base.is_array() && base.as_array().size() >= 3;
    if (!has_base && !with_boxes) continue;
    SeenObject s;
    s.category = o["category"].as_string();
    s.has_base = has_base;
    if (has_base) s.base = {base.as_array()[0].as_double(), base.as_array()[1].as_double(), base.as_array()[2].as_double()};
    if (o["axis_yaw"].is_number()) s.axis_yaw = o["axis_yaw"].as_double() * kPi / 180.0, s.elongation = o["elongation"].as_double();
    if (o["angle"].is_number()) s.image_angle = o["angle"].as_double(), s.image_angle_confidence = o["angle_confidence"].as_double(1.0);
    if (box.is_array() && box.as_array().size() >= 4) {
      s.cx = 0.5 * (box.as_array()[0].as_double() + box.as_array()[2].as_double());
      s.cy = 0.5 * (box.as_array()[1].as_double() + box.as_array()[3].as_double());
    } else if (with_boxes) {
      continue;
    }
    out.push_back(s);
  }
  return out;
}

const srf::msgs::MapMarker* pick_target(const srf::msgs::MapMarkers& markers, const std::set<std::string>& wanted,
                                        const std::map<std::string, int>& skipped, double x, double y, double range) {
  const srf::msgs::MapMarker* best = nullptr;
  double best_d = range;
  for (const auto& m : markers.markers) {
    if (m.owner != "object_detector" || !wanted.count(prop(m, "category"))) continue;
    int seen = 0;
    try {
      seen = std::stoi(prop(m, "seen"));
    } catch (const std::exception&) {
    }
    if (const auto s = skipped.find(m.name); s != skipped.end() && seen < s->second + 5) continue;  // 넘긴 것은 5번 더 보이면 다시 (그새 자리가 바뀌었을 수 있다)
    // 한 번 본 마커도 고른다 (사용자 2026-12-08: 검출하고도 lock on 을 안 한다 — 실기 검출은 깜빡여 본1 에 머문 마커를 194번 "고른 것 없음" 으로 지나쳤다)
    //   헛것이면 lock on 에서 서서 봐도 안 보여 마커가 지워진다
    const double d = std::hypot(m.pose.position.x - x, m.pose.position.y - y);
    if (d < best_d) best = &m, best_d = d;
  }
  return best;
}

const srf::msgs::MapMarker* object_at(const srf::msgs::MapMarkers& markers, double x, double y, double margin) {
  const srf::msgs::MapMarker* best = nullptr;
  double best_d = 0.0;
  for (const auto& m : markers.markers) {
    if (m.owner != "object_detector" || prop(m, "category") == "bin") continue;
    double radius = 0.10;
    try {
      radius = std::stod(prop(m, "radius"));
    } catch (const std::exception&) {
    }
    const double d = std::hypot(m.pose.position.x - x, m.pose.position.y - y);
    if (d < radius + margin && (!best || d < best_d)) best = &m, best_d = d;
  }
  return best;
}

MissionManager::MissionManager(srf::Context& context) : Node(context, "mission_manager") {
  register_recycle_action_codec();
  publish_status("idle", "", "");
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  through_ = std::make_unique<ThroughClient>(context, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION);
  move_ = std::make_unique<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION);
  vla_ = std::make_unique<VlaClient>(context, "vla_pick");
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
  }, srf::QOS_SENSOR_DATA);
  joint_subscription_ = subscribe<srf::msgs::JointState>("joint_states", [this](const srf::msgs::JointState& m) {
    static const std::array<const char*, 5> names{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    std::array<double, 5> q{};
    double current = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t k = 0; k < names.size(); ++k) {
      const auto at = std::find(m.name.begin(), m.name.end(), names[k]);
      const auto i = static_cast<std::size_t>(at - m.name.begin());
      if (at == m.name.end() || i >= m.position.size()) return;
      q[k] = m.position[i];
      if (k == 4 && i < m.effort.size()) current = m.effort[i];  // 그리퍼 모터 전류 (A) — 물체를 누르고 있으면 높다 (v1)
    }
    std::lock_guard<std::mutex> lock(mutex_);
    joints_ = q;
    grip_current_ = current;
  });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  seen_subscription_ = subscribe<srf::msgs::String>("object_detector/seen", [this](const srf::msgs::String& m) {
    const auto json = srf::Json::parse(m.data);
    if (!json || (*json)["camera"].as_string() != "realsense") return;  // 깊이 (3D) 는 RealSense 영상만
    auto objects = parse_seen(*json);
    auto view = parse_seen(*json, true);
    std::optional<std::array<double, 2>> gripper;
    if (const auto& g = (*json)["gripper"]; g.is_array() && g.as_array().size() >= 2) gripper = std::array<double, 2>{g.as_array()[0].as_double(), g.as_array()[1].as_double()};
    std::lock_guard<std::mutex> lock(mutex_);
    seen_ = std::move(objects);
    seen_view_ = std::move(view);
    seen_gripper_ = gripper;
    ++seen_seq_;
  });
  server_ = std::make_unique<Server>(
      context, "recycle", [this](Handle& handle) { return run(handle); },
      [this](const srf::msgs::String& goal) {
        // 한 번에 하나. 단 "처음위치로" 는 하던 미션을 멈추게 하고 받는다 (run 이 generation 을 올린다)
        return parse_command(goal.data) == "home" || active_.load() == 0;
      });
  // 정책 파일 목록 (viz 분리수거 탭의 선택 상자): {"default": 시작 정책, "policies": [{name, vla, url, fallback, warnings}]}
  create_service<srf::msgs::String, srf::msgs::String>("recycle/policies", [](const srf::msgs::String&) {
    const std::string dir = srf::env::get("SRF_RECYCLING_WS_POLICY_DIR", SRF_RECYCLING_WS_POLICY_DIR);
    std::vector<std::string> names;
    std::error_code ec;
    for (const auto& entry : std::filesystem::directory_iterator(dir, ec))
      if (entry.path().extension() == ".yaml" && entry.path().stem() != "schema") names.push_back(entry.path().stem().string());
    std::sort(names.begin(), names.end());
    srf::Json out = srf::Json::object();
    out["default"] = srf::env::get("SRF_MISSION_POLICY", "default");
    auto list = srf::Json::array();
    for (const auto& name : names) {
      srf::Json p = srf::Json::object();
      p["name"] = name;
      try {
        const auto loaded = load_mission_policy(dir, name);
        p["vla"] = loaded.policy.pick.vla.enabled;
        p["url"] = loaded.policy.pick.vla.url;
        p["fallback"] = loaded.policy.pick.vla.fallback;
        p["warnings"] = static_cast<std::int64_t>(loaded.warnings.size());
      } catch (const std::exception& e) {
        p["error"] = std::string(e.what());
      }
      list.push(p);
    }
    out["policies"] = list;
    return srf::msgs::String{out.dump()};
  });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("recycle/stop", [this](const srf::msgs::TriggerRequest&) {
    if (active_.load() == 0) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    ++generation_;
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  // 켜지면 팔을 접는다 (stow) — move_group 이 뜨고 관절 값이 올 때까지 기다렸다가 한 번
  boot_ = std::thread([this] {
    for (int k = 0; k < 600 && !closing_; ++k) {
      bool joints = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        joints = joints_.has_value();
      }
      if (joints) {
        try {
          srf::msgs::moveit::MoveGroupGoal stow;
          stow.preset = "stow";
          stow.speed = pol_.pick.arm_fast;
          stow.cartesian = false;
          auto h = move_->send_goal(stow);
          while (!closing_ && h->result(0.1).status == srf::GoalStatus::Accepted) {
          }
          logger().info("MissionManager: 켜짐 → 팔 stow");
          return;
        } catch (const std::exception&) {
        }
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  logger().info("MissionManager: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

MissionManager::~MissionManager() {
  closing_ = true;
  if (boot_.joinable()) boot_.join();
}

bool MissionManager::arm_pose(Handle& handle, int generation, const std::array<double, 4>& q, const std::string& preset, std::string& error) {
  srf::msgs::moveit::MoveGroupGoal goal;
  if (preset.empty()) goal.joint_goal = {q[0], q[1], q[2], q[3]};
  else goal.preset = preset;
  goal.speed = pol_.pick.arm_fast;
  goal.cartesian = false;
  return arm(handle, generation, goal, error);
}

srf::msgs::String MissionManager::run(Handle& handle) {
  const std::string text = handle.goal().data;
  const auto command = parse_command(text);
  srf::Json result = srf::Json::object();
  result["command"] = command.value_or("");
  const auto finish = [&](const std::string& state, const std::string& detail) {
    set_phase("");
    if (command && *command == "recycle") beep(state == "done" ? "mission_done" : "mission_fail");
    publish_status(state, command.value_or(""), detail);
    result["ok"] = state == "done";
    result[state == "done" ? "detail" : "error"] = detail;
    return srf::msgs::String{result.dump()};
  };
  if (!command) return finish("failed", "모르는 명령: \"" + text + "\" (분리수거해 · 중지하고 처음위치로, 중지는 recycle/stop)");
  const int generation = ++generation_;  // 하던 run 은 이걸 보고 멈춘다
  ++active_;
  struct Leave {
    std::atomic<int>& n;
    ~Leave() { --n; }
  } leave{active_};
  logger().info("MissionManager: 명령 %s (\"%s\")", command->c_str(), text.c_str());
  {
    // 정책: 명령마다 다시 읽는다 — "분리수거해 policy=이름" 이 SRF_MISSION_POLICY (기본 default) 보다 앞. 못 읽으면 코드 기본값으로 계속
    //   "fallback=on|off" 는 그 정책의 pick.vla.fallback 을 덮어쓴다 (viz 분리수거 탭의 "VLA 실패 시")
    const auto arg = [&](const std::string& key) -> std::optional<std::string> {
      const auto at = text.find(key + "=");
      if (at == std::string::npos) return std::nullopt;
      const auto from = at + key.size() + 1, end = text.find(' ', from);
      return text.substr(from, end == std::string::npos ? std::string::npos : end - from);
    };
    const std::string name = arg("policy").value_or(srf::env::get("SRF_MISSION_POLICY", "default"));
    const std::string dir = srf::env::get("SRF_RECYCLING_WS_POLICY_DIR", SRF_RECYCLING_WS_POLICY_DIR);
    try {
      auto loaded = load_mission_policy(dir, name);
      for (const auto& w : loaded.warnings) logger().warn("MissionManager: [정책] %s", w.c_str());
      std::string chain, changed;
      for (const auto& c : loaded.chain) chain += (chain.empty() ? "" : " → ") + c;
      for (const auto& c : loaded.changed) changed += (changed.empty() ? "" : " · ") + c;
      logger().info("MissionManager: [정책] %s (%s) 기본값과 다른 값: %s", loaded.policy.name.c_str(), chain.c_str(), changed.empty() ? "없음" : changed.c_str());
      pol_ = std::move(loaded.policy);
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [정책] %s/%s.yaml 을 못 읽었다 (%s) — 코드 기본값으로", dir.c_str(), name.c_str(), e.what());
      pol_ = MissionPolicy{};
    }
    if (const auto fallback = arg("fallback"); fallback && (*fallback == "on" || *fallback == "off")) {
      pol_.pick.vla.fallback = *fallback == "on";
      logger().info("MissionManager: [정책] 명령이 pick.vla.fallback=%s 로 덮어씀", *fallback == "on" ? "true" : "false");
    }
    result["policy"] = pol_.name;
  }
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::string error;
  const auto ended = [&](Drive d, const std::string& what) {
    return finish(d == Drive::Stopped ? "stopped" : "failed", what + (d == Drive::Stopped ? ": 중지" : ": " + error));
  };

  if (*command == "home") {
    set_watch(false);
    const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) {
      return m.name == "robot_home" ||
             std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "role" && kv.value == "start"; });
    });
    if (home == markers.markers.end()) return finish("failed", "처음 위치 (robot_home) 마커가 없다");
    publish_status("running", *command, "처음 위치로");
    const srf::msgs::Pose2D goal{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)};
    const auto d = drive(handle, generation, {goal}, false, error);
    if (d != Drive::Arrived) return ended(d, "처음 위치로");
    std::string ignore;
    (void)arm_pose(handle, generation, {}, "stow", ignore);  // 처음 자리에서는 접어 둔다
    return finish("done", "처음 위치에 왔다");
  }

  // 분리수거해 — 켜진 직후면 지도 마커 (탐색 점) 가 아직 안 왔을 수 있다: 20 s 까지 기다린다
  auto route = search_route(markers);
  for (int k = 0; k < 200 && route.empty() && alive(handle, generation); ++k) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
    route = search_route(markers);
  }
  if (route.empty()) return finish("failed", "탐색 경로가 없다 — 미션-마커 [+ 탐색 점]");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    wanted_ = {"can", "pet", "paper"};  // 넣을 때마다 그 종류를 뺀다 — 다 빠지면 끝
    skipped_.clear();
    ghosts_.clear();
    tries_.clear();
    paused_.clear();
  }
  beep("mission_start");
  set_watch(true);  // 처음부터 켠다 — 가는 길의 물체도 마커가 돼야 길을 막으면 팔로 치운다 (1번까지는 찾아도 안 멈춘다: look=false)
  std::this_thread::sleep_for(std::chrono::duration<double>(pol_.search.first_detect_wait_s));  // shortcut: 첫 검출 (왕복 ~0.6 s) 이 마커를 올릴 시간 — 검출기는 벽시계로 돈다 (배속과 무관)
  publish_status("running", *command, "탐색 경로 1번으로");
  if (!arm_pose(handle, generation, pol_.head.look_pose, "", error)) return finish(alive(handle, generation) ? "failed" : "stopped", "팔을 보는 자세로: " + error);  // 다니는 동안은 높이 보는 자세 (v1 kSearchPose)
  // 탐색 점마다: 가서 (가는 동안도 본다) → 둘러본다. 찾으면 집어 회수통에 넣고 → 그 탐색 점으로 돌아와 다시 둘러본다
  int collected = 0, failed_in_row = 0, pass = 0, detours = 0;  // detours: 잇달아 "가는 길 몸 앞에" 로 미룬 횟수
  bool here = false;  // route[i] 에 와 있다
  bool first = true;  // 탐색 1번으로 처음 가는 길은 찾지 않는다 (막은 것만 치운다)
  for (std::size_t i = 0; i < route.size();) {
    const std::string n = std::to_string(i + 1) + "/" + std::to_string(route.size());
    auto d = Drive::Arrived;
    {
      // 이미 마커로 찍힌 찾는 종류가 있으면 (멀어도) 탐색 점 · 둘러보기보다 그것부터 — 집기 (pick) 가 cell 경로로 그 앞까지 간다
      std::optional<Target> known;
      try {
        const auto at = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
        std::lock_guard<std::mutex> lock(mutex_);
        skip_ghosts();
        if (const auto* m = pick_target(markers_, wanted_, skipped_, at.x, at.y, 100.0))
          known = Target{m->name, prop(*m, "category"), m->pose.position, srf::tfmath::yaw_of(m->pose.orientation), m->scale};
      } catch (const std::exception&) {
      }
      if (known) {
        set_phase("대상", known->name);
        logger().info("MissionManager: 탐색 %s 가기 전에 찍혀 있는 %s (%.2f, %.2f) 부터 간다", n.c_str(), known->name.c_str(), known->map.x, known->map.y);
        std::lock_guard<std::mutex> lock(mutex_);
        found_ = known;
        d = Drive::Found;
      } else if (!here) {
        set_phase("탐색");
        publish_status("running", *command, "탐색 중: " + n + "번으로");
        d = drive(handle, generation, {route[i]}, !first, error);
        first = false;
      }
    }
    here = true;
    if (d == Drive::Arrived) {
      set_phase("탐색");
      publish_status("running", *command, "탐색 중: " + n + "번에서 둘러본다");
      d = look_around(handle, generation, error);
    }
    if (d == Drive::Found) {
      Target t;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        t = *found_;
      }
      std::string why;
      if (collect(handle, generation, t, why)) {
        beep("mission_dropped");
        ++collected;
        detours = 0;
        bool all_done = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          tries_.erase(t.category);
          tries_.erase(delivered_category_);
          wanted_.erase(delivered_category_);  // 넣은 종류는 더 찾지 않는다 (종류마다 하나)
          all_done = wanted_.empty() && paused_.empty();  // 쉬는 종류 (paused_) 도 남은 것이다 — 빼먹어 1 개만 넣고 "다 넣었다" 로 끝났다 (seed 42, 검출기 v11)
        }
        if (all_done) {
          logger().info("MissionManager: %s 를 넣었다 — 세 종류를 다 넣었다 → 처음 자리로", t.name.c_str());
          set_watch(false);
          set_phase("귀환");
          publish_status("running", *command, "다 넣었다 → 처음 자리로");
          if (const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) { return m.name == "robot_home"; });
              home != markers.markers.end()) {
            std::string ignore;
            (void)drive(handle, generation, {{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)}}, false, ignore);
            (void)arm_pose(handle, generation, {}, "stow", ignore);
          }
          return finish("done", std::to_string(collected) + "개 다 넣었다 (캔·페트·종이)");
        }
        logger().info("MissionManager: %s 를 넣었다 (%d개째) → 탐색 %s번으로 돌아가 이어 본다", t.name.c_str(), collected, n.c_str());
      } else {
        if (!alive(handle, generation)) return ended(Drive::Stopped, t.name);
        // 실패가 아니다 — 넘기지도 세지도 않고 가까운 그것부터 (세면 그 종류를 일찍 쉬었다, seed 39). 두 번 넘게 잇달면 (앞 것을 못 고른다) 실패로 센다
        if (why.rfind("가는 길 몸 앞에", 0) == 0 && ++detours <= 2) {
          logger().info("MissionManager: %s 는 잠시 두고: %s", t.name.c_str(), why.c_str());
          here = false;
          continue;
        }
        detours = 0;
        logger().warn("MissionManager: %s 는 넘긴다: %s", t.name.c_str(), why.c_str());
        beep(why.find("마커가 지워졌다") != std::string::npos ? "mission_forget" : "mission_skip");
        std::lock_guard<std::mutex> lock(mutex_);
        int seen_now = 0;
        for (const auto& k : markers_.markers)
          if (k.name == t.name) try {
              seen_now = std::stoi(prop(k, "seen"));
            } catch (const std::exception&) {
            }
        skipped_[t.name] = seen_now;
        if (why.find("한 번도 못 봤다") != std::string::npos) {
          auto g = std::find_if(ghosts_.begin(), ghosts_.end(), [&](const Ghost& o) { return o.category == t.category && std::hypot(o.x - t.map.x, o.y - t.map.y) < pol_.search.ghost_match_m; });
          if (g == ghosts_.end()) g = ghosts_.insert(ghosts_.end(), Ghost{t.category, t.map.x, t.map.y, 0});
          if (++g->count == 3) logger().warn("MissionManager: (%.2f, %.2f) 의 %s 는 세 번 다 눈에 안 보였다 → 헛것으로 보고 그 둘레 마커는 넘긴다", g->x, g->y, t.category.c_str());
        }
        // 마커가 지워진 것 (거기 없었다) 은 못 집은 횟수로 세지 않는다
        if (why.find("마커가 지워졌다") == std::string::npos && ++tries_[t.category] >= pol_.search.max_tries && wanted_.erase(t.category) > 0) {  // 여기서는 그만: 다음 탐색 점에서 다시 찾는다
          paused_.insert(t.category);
          logger().warn("MissionManager: %s 종류를 %d번 못 집었다 → 이 탐색 점에서는 쉬고 다음 탐색 점에서 다시 찾는다", t.category.c_str(), pol_.search.max_tries);
        }
      }
      here = false;  // 마지막 탐색 점으로 돌아가 거기서 다시 둘러본다
      continue;
    }
    // 그 탐색 점으로 못 갔다: 미션을 끝내지 않고 다음 탐색 점으로 (탐색 점 전부를 잇달아 못 갔을 때만 끝 — 3 번이면 한 자리에 막혀 일찍 끝났다, seed 15·16·17)
    if (d == Drive::Failed && ++failed_in_row < static_cast<int>(route.size())) {
      logger().warn("MissionManager: 탐색 %s 실패 (%s) → 다음 탐색 점으로", n.c_str(), error.c_str());
      error.clear();
      ++i;
      here = false;
      continue;
    }
    if (d != Drive::Arrived) return ended(d, "탐색 " + n);
    failed_in_row = 0;
    ++i;
    here = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& c : paused_) wanted_.insert(c), tries_[c] = 0;  // 다음 탐색 점: 쉬던 종류를 다시 찾는다 (처음 방법부터)
      paused_.clear();
      if (i == route.size() && !wanted_.empty() && ++pass < 2) {
        logger().warn("MissionManager: 탐색 경로를 다 돌았는데 아직 남았다 (%zu 종류) → 처음 탐색 점부터 한 번 더", wanted_.size());
        i = 0;
      }
    }
  }
  set_watch(false);
  return finish("done", "탐색 경로 끝 — " + std::to_string(collected) + "개 넣었다");
}

MissionManager::Drive MissionManager::drive(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look,
                                      std::string& error, const srf::msgs::Point* aim) {
  for (int attempt = 0;; ++attempt) {
    const Drive d = drive_once(handle, generation, goals, look, error, aim);
    // 구석에서 앞이 막혀 (충돌 감시가 세움) 제자리였다: 뒤로 조금 빼서 돌 자리를 내고 길을 다시 낸다
    if (d != Drive::Failed || attempt >= pol_.drive.stuck_retries || error.find("움직이지 못했다") == std::string::npos) return d;
    double rear = 10.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_ && scan_->angle_increment != 0.0) {
        for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
          const double a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
          const double r = scan_->ranges[i];
          // 몸 폭 통로 (|y| < 0.15) 의 뒤만 — ±40° 부채꼴은 회수통 칸 옆벽을 뒤로 보고 바로 섰다 (seed 7: 칸 안에 남아 돌다 벽에 1048 번)
          const double x = r * std::cos(a), y = r * std::sin(a);
          if (x < 0.0 && std::abs(y) < pol_.drive.corridor_halfwidth_m && std::isfinite(r) && r > scan_->range_min) rear = std::min(rear, -x);  // 뒤 ±40°
        }
      }
    }
    // back_out 은 뒤 0.26 m 에서 스스로 선다 — 0.34 m 문턱은 벽 앞 7 cm 에 붙어 뒤 0.31 m 일 때 한 치도 안 물러나 탐색 13점을 다 날렸다 (seed 50 G)
    logger().warn("MissionManager: [주행] 갇혔다 (%s) → 뒤 %.2f m, 되는 만큼 (최대 12 cm) 물러나 다시 (%d번째)", error.c_str(), rear, attempt + 1);
    back_out(handle, generation, pol_.drive.stuck_backoff_m);
    error.clear();
  }
}

MissionManager::Drive MissionManager::drive_once(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look,
                                           std::string& error, const srf::msgs::Point* aim) {
  srf::msgs::Pose2D start;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
    start = {t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
  } catch (const std::exception& e) {
    error = std::string("로봇 위치 (map←base_link) 가 없다: ") + e.what();
    return Drive::Failed;
  }
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
    found_.reset();
    pushed_at_.clear();
  }
  const auto plan = plan_route(markers, start, goals, error);
  if (!plan) return Drive::Failed;
  const auto nav = through_->send_goal(through_poses_goal(*plan, srf::msgs::Header{now(), "map"}));
  if (!nav->accepted()) {
    error = "bt_navigator 가 거부";
    return Drive::Failed;
  }
  // 제자리 감시: 로봇 시간 40 s 동안 5 cm 도 못 옮겼으면 그만 (seed 7: 회수통 칸 안에서 Nav2 가 제자리 돌기만 7 분 — 실패로 끝내지도 않았다)
  srf::msgs::Point stall_at{start.x, start.y, 0.0};
  double stall_since = now();
  bool stall_swept = false;  // 마커 없는 것에 막혀 선 것을 한 번은 박스로 보고 쓸어 본다
  // 제자리 돌기 감시: 30 cm 안에서 몸이 한 바퀴 (360°) 넘게 돌았으면 그 목표는 그만 — 실기 (2026-12-08) gate 둘레에서 Nav2 가 3.4 분 동안
  //   26 바퀴를 돌았다 (위치 보정이 튀어 5 cm 제자리 감시는 계속 새로 시작했다). 회전은 localization 을 깨고, 깨진 위치가 다시 회전을 부른다
  srf::msgs::Point spin_at{start.x, start.y, 0.0};
  double spin_yaw = std::numeric_limits<double>::quiet_NaN(), spun = 0.0;
  const auto head_t0 = std::chrono::steady_clock::now();
  while (true) {
    if (!alive(handle, generation)) {
      (void)nav->cancel();
      return Drive::Stopped;
    }
    // 고개 (사용자 2026-12-08): 대상에 가는 동안은 그 마커 쪽을 보고, 탐색 중에는 멀리 (수평) ~ 발밑 (1.0 rad 아래) 을 8 s 에 한 번 천천히 훑는다
    //   (보는 자세 그대로면 수평만 봐서 몸 앞 바닥의 물품을 못 봤다)
    if (look || aim) {
      std::array<double, 4> q{0.0, pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
      if (aim) {
        try {
          const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), *aim);
          if (pol_.head.aim_marker_while_driving && std::hypot(e.x, e.y) < pol_.head.aim_range_m) {
            q[0] = std::clamp(std::atan2(e.y, e.x + kArmYawX), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
            q[3] = std::clamp(head_tilt_for(std::hypot(e.x, e.y), pol_.head.tilt_table), pol_.head.tilt_min, pol_.head.tilt_max);
          }
        } catch (const std::exception&) {
        }
      } else {
        const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - head_t0).count();
        q[3] = !pol_.head.search_tilt_sweep ? pol_.head.look_pose[3] : 0.5 * (pol_.head.search_tilt_low + pol_.head.search_tilt_high) - 0.5 * (pol_.head.search_tilt_high - pol_.head.search_tilt_low) * std::cos(2.0 * kPi * s / pol_.head.search_sweep_period_s);  // 0.7 (수평) → 1.7 (발밑) → 0.7
      }
      srf::msgs::JointState head;
      head.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
      head.position = {q[0], q[1], q[2], q[3], pol_.pick.grip_open};
      publish<srf::msgs::JointState>("arm_joint_command_mission", head);  // joint_state_mux (50) — MoveIt (10) 보다 앞
      head_held_ = true;
    }
    try {
      const auto p = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      if (std::hypot(p.x - stall_at.x, p.y - stall_at.y) > pol_.drive.stall_move_m) stall_at = {p.x, p.y, 0.0}, stall_since = now();
    } catch (const std::exception&) {
    }
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      const double yaw = srf::tfmath::yaw_of(tf.rotation);
      if (std::hypot(tf.translation.x - spin_at.x, tf.translation.y - spin_at.y) > pol_.drive.spin_radius_m) {
        spin_at = {tf.translation.x, tf.translation.y, 0.0}, spun = 0.0;
      } else if (!std::isnan(spin_yaw)) {
        spun += std::abs(std::remainder(yaw - spin_yaw, 2.0 * kPi));
      }
      spin_yaw = yaw;
      if (spun > pol_.drive.spin_limit_deg * kPi / 180.0) {
        logger().warn("MissionManager: [주행] %.0f cm 안에서 몸이 %.0f° 돌았다 (제자리 돌기) → 이 목표는 그만", pol_.drive.spin_radius_m * 100.0, spun * 180.0 / kPi);
        (void)nav->cancel();
        base(0.0);
        error = "제자리에서 한 바퀴 넘게 돌았다";
        return Drive::Failed;
      }
    } catch (const std::exception&) {
    }
    if (now() - stall_since > pol_.drive.stall_s && !stall_swept && carrying_) {
      // 들고 가다 앞 (박스) 에 붙어 충돌 감시가 세웠다 — 팔로 못 쓴다: 25 cm 물러나 Nav2 가 둘러 가게 (seed 38: 박스 0.22 m 앞에서 40 s 씩 9번)
      stall_swept = true;
      if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
        logger().warn("MissionManager: [주행] 들고 가다 앞 %.2f m 에 막혀 섰다 → 25 cm 물러나 둘러 간다", f->x);
        back_out(handle, generation, pol_.drive.carry_blocked_backoff_m);  // Nav2 목표는 그대로 — 물러난 자리에서 다시 길을 찾는다 (40 s 규칙은 그대로 남는다)
        stall_since = now();
        continue;
      }
    }
    if (now() - stall_since > pol_.drive.stall_s && !stall_swept && !carrying_) {
      // 충돌 감시가 세웠는데 앞 물체에 마커가 없다 (아직 못 봤다 — seed 15·16·17: 상자 앞에 서서 그대로 끝났다) → 박스로 보고 한 번 쓴다
      stall_swept = true;
      if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
        srf::msgs::Point at = *f;
        double yaw = 0.0;
        try {
          const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
          at = srf::tfmath::apply(tf, *f);
          yaw = srf::tfmath::yaw_of(tf.rotation);
        } catch (const std::exception&) {
        }
        // 앞 점이 cell 가장자리 8 cm 안 (또는 밖) 이면 벽이다 — 벽을 박스로 보고 팔로 쓸어 벽에 수십 번 부딪혔다 (seed 26·30)
        bool inside = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (const auto& z : markers_.zones) {
            if (z.kind != "cell") continue;
            const double zy = srf::tfmath::yaw_of(z.pose.orientation), dx = at.x - z.pose.position.x, dy = at.y - z.pose.position.y;
            const double u = std::cos(zy) * dx + std::sin(zy) * dy, v = -std::sin(zy) * dx + std::cos(zy) * dy;
            inside = inside || (std::abs(u) <= z.size.x / 2.0 - pol_.drive.cell_edge_margin_m && std::abs(v) <= z.size.y / 2.0 - pol_.drive.cell_edge_margin_m);
          }
        }
        if (!inside) {
          logger().warn("MissionManager: [주행] 앞 %.2f m 를 막은 것은 벽이다 (cell 가장자리) — 쓸지 않고 물러나 돌 자리를 낸다", f->x);
          back_out(handle, generation, pol_.drive.wall_backoff_m);
          stall_since = now();
          continue;
        }
        logger().warn("MissionManager: [주행] 마커 없는 것이 앞 %.2f m 를 막고 섰다 → 박스로 보고 쓴다", f->x);
        if (clear_aside(handle, generation, Blocker{"앞을 막은 것", "obstacle", *f, *f, at, yaw, {0.2, 0.2, pol_.clear.box_height_m}}, error)) {
          stall_since = now();
          continue;
        }
        if (!alive(handle, generation)) {
          (void)nav->cancel();
          return Drive::Stopped;
        }
        error.clear();
      } else {
        // 라이다에 안 걸리는 낮은 것 (쓰러진 박스 3~5 cm — seed 14~19) 에 몸이 걸려 섰다 → 물러나 손목 카메라로 앞 바닥을 보게 한다
        //   (검출기가 마커를 찍으면 길이 그것을 돌아간다)
        logger().warn("MissionManager: [주행] 라이다에 안 걸리는 낮은 것에 걸려 섰다 → 20 cm 물러나 앞을 본다");
        back_out(handle, generation, pol_.drive.low_obstacle_backoff_m);
        std::string ignore;
        (void)arm_pose(handle, generation, pol_.head.look_pose, "", ignore);
        for (int k = 0; k < 10 && alive(handle, generation); ++k) {
          base(0.0);
          sim_sleep(0.1);
        }
        stall_since = now();
        continue;
      }
    }
    // 20 s (전에는 40 s): 실기 (2026-12-08) 낮은 것에 걸려 물러난 뒤 Nav2 가 0 만 내며 35 s 서 있었다
    if (now() - stall_since > pol_.drive.stall_s) {
      (void)nav->cancel();
      base(0.0);
      error = "20 초 동안 5 cm 도 못 움직였다";
      return Drive::Failed;
    }
    if (look) {
      if (auto t = visible_target()) {
        std::lock_guard<std::mutex> lock(mutex_);
        found_ = std::move(t);
        (void)nav->cancel();
        return Drive::Found;
      }
    }
    const auto done = nav->result(0.1);  // Nav2 가 먼저 끝났으면 (도착·실패) 치우지 않는다
    if (done.status != srf::GoalStatus::Accepted) {
      // bt_navigator 는 길을 못 내도 Succeeded 로 끝내고 결과의 error_code 에 담는다 — 그것도 실패다
      const auto* r = std::any_cast<srf::msgs::nav2::NavigateThroughPosesResult>(&done.result);
      if (done.status == srf::GoalStatus::Succeeded && r && r->error_code == srf::msgs::nav2::NavigateThroughPosesResult::NONE) return Drive::Arrived;
      error = r && !r->error_msg.empty() ? r->error_msg : "bt_navigator 가 멈췄다 (code " + std::to_string(r ? r->error_code : -1) + ")";
      return Drive::Failed;
    }
    // 앞을 검출한 물체가 막았다: 경로는 그대로 두고 (취소하지 않는다) 바닥은 twist_mux 우선순위로 잠깐 가져와 (cmd_vel_recycle 50 > Nav2 10)
    //   붙어서 팔로 치운다 → 다시 Nav2 에 맡기면 같은 경로를 이어 간다. 그동안 Nav2 진행 감시가 끊지 않게 engine 이 movement_time_allowance 를 넉넉히 준다
    if (carrying_) {  // 들고 가는 중: 걸음마다 아직 쥐고 있나 (v1 still_holding)
      std::string why;
      if (const auto held = holding(why); held && !*held) {
        (void)nav->cancel();
        error = "들고 가다 떨어뜨렸다 (" + why + ")";
        logger().warn("MissionManager: %s → 차체 위를 쳐내고 하던 탐색 점으로 돌아가 다시 찾는다", error.c_str());
        base(0.0);
        clear_deck(handle, generation);
        return Drive::Failed;
      }
    }
    bool near_goal = false;  // 마지막 자리 둘레에서는 제자리에서 방향만 맞춘다 — 그때 앞에 든 물체는 길을 막은 것이 아니다
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      near_goal = std::hypot(goals.back().x - t.x, goals.back().y - t.y) < pol_.drive.near_goal_m;
    } catch (const std::exception&) {
    }
    // 낮게 누운 물품은 라이다 (바닥 위 13 cm) 에 안 걸려 그대로 밀고 갔다 (seed 9·10: 벽 · 구석 · 통 앞으로 밀어 넣어 못 집었다)
    //   → 몸 바로 앞 (0.15 ~ 0.40 m, 몸 폭) 에 찾는 종류 마커가 있으면 서서 그것부터 집는다
    if (!near_goal && !carrying_) {
      try {
        const auto base_from_map = srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform);
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& m : markers_.markers) {
          const auto category = prop(m, "category");
          if (m.kind != "dynamic" || category == "obstacle" || !wanted_.count(category)) continue;
          // 넘긴 것 (lock on 에서 눈에 안 보였다) 은 길을 막은 것으로 안 본다 — 실기 (2026-12-08): 몸 앞 0.22 m 에 넘긴 pet 마커가 붙어 있어
          //   다른 대상으로 돌다 서고 다시 돌기를 되풀이했다 (사용자: "회전을 왜 자꾸 하냐")
          if (skipped_.count(m.name)) continue;
          const auto e = srf::tfmath::apply(base_from_map, m.pose.position);
          if (e.x < 0.15 || e.x > 0.40 || std::abs(e.y) > 0.17) continue;
          logger().info("MissionManager: [주행] 몸 앞 (%.2f, %.2f) 에 %s — 밀고 가지 않게 서서 집는다", e.x, e.y, m.name.c_str());
          found_ = Target{m.name, category, m.pose.position, srf::tfmath::yaw_of(m.pose.orientation), m.scale};
          (void)nav->cancel();
          base(0.0);
          return Drive::Found;
        }
      } catch (const std::exception&) {
      }
    }
    if (const auto blocked = near_goal || carrying_ ? std::nullopt : blocker(pol_.drive.stop_x_m)) {  // 들고 있으면 팔로 못 쓴다 (쓸다가 떨어뜨렸다) — Nav2 에 맡긴다
      if (blocked->category != "obstacle") {
        std::lock_guard<std::mutex> lock(mutex_);
        // 막은 것이 찾는 종류면 (탐색 중이든 집으러 가는 길이든 · 넘긴 것이어도) 쓸지 않고 집는다 — 종류마다 하나뿐이라 그게 찾는 물체다
        //   (seed 4: 집으러 가던 캔을 길막이로 보고 쓸어 회수통 쪽 작업 구역 밖으로 밀어냈다 → 0/3)
        if (wanted_.count(blocked->category)) {
          found_ = Target{blocked->name, blocked->category, blocked->map, blocked->yaw, blocked->size};
          (void)nav->cancel();
          return Drive::Found;
        }
      }
      if (!clear_aside(handle, generation, *blocked, error)) {
        (void)nav->cancel();
        base(0.0);
        return alive(handle, generation) ? Drive::Failed : Drive::Stopped;
      }
      stall_since = now();  // 치우는 동안은 제자리여도 된다
    }
  }
}

MissionManager::Drive MissionManager::look_around(Handle& handle, int generation, std::string& error) {
  const auto seen = [&] {
    auto t = visible_target();
    std::lock_guard<std::mutex> lock(mutex_);
    found_ = std::move(t);
    return found_.has_value();
  };
  // 몸은 되도록 안 돌린다 (사용자 지시 2026-12-07: 실기에서 너무 많이 돌았다 — 탐색은 매니퓰레이터로, 몸은 느리게):
  //   joint1 을 ±kLookPan (150°) 까지 돌려 세 높이로 거의 한 바퀴를 팔로 본다. 못 간 자세가 있으면 그때만 몸을 천천히 반 바퀴 돌려 한 번 더
  const auto t0 = std::chrono::steady_clock::now();
  const double kLookPan = pol_.search.look_pan_rad;  // joint1 한계 2.83 안
  bool missed = false;
  for (int quarter = 0; quarter < 2; ++quarter) {
    {
      // 팔 높이 세 단 (사용자 지시 2026-12-07: 손목만 까딱이지 말고 joint2·3 으로): high 왼→오, middle 오→왼, low 왼→오
      // 셋 다 팔꿈치를 들고 어깨를 세워 카메라를 높인다 (사용자 지시 2026-12-07: 낮게 숙이면 차체에 걸렸다). 아래로 보는 각 = joint2+3+4
      const auto& kHeights = pol_.search.look_heights;  // {{-0.8, -0.3, 1.1},   // high: 수평 (멀리)
                                                                     //  {-0.5, -0.3, 1.3},   // middle: 0.5 rad 아래
                                                                     //  {-0.2, -0.3, 1.5}}  // low: 1.0 rad 아래 (몸 가까운 바닥)
      const std::array<double, 6> kPans{kLookPan, -kLookPan, -kLookPan, kLookPan, kLookPan, -kLookPan};
      for (std::size_t step = 0; step < kPans.size() && step / 2 < kHeights.size(); ++step) {
        const auto& h = kHeights[step / 2];
        // 같은 끝에서 높이만 바꾸는 걸음은 한 번에, 끝에서 끝으로 훑는 걸음은 다섯으로 나눠 걸음마다 확인한다
        //   (한 번에 끝까지 훑으면 그동안 본 것을 다 훑고 나서야 확인했다)
        const double from = step == 0 ? kPans[0] : kPans[step - 1], to = kPans[step];
        const int parts = from == to ? 1 : std::max(1, pol_.search.look_steps);  // 0.52 rad 씩 — 손목 카메라 화각 안에서 겹치게
        for (int k = 1; k <= parts; ++k) {
          srf::msgs::moveit::MoveGroupGoal goal;
          goal.joint_goal = {from + (to - from) * k / parts, h[0], h[1], h[2]};
          goal.grip = pol_.pick.grip_open;
          goal.speed = pol_.search.look_speed;
          goal.cartesian = false;
          if (!arm(handle, generation, goal, error)) {
            if (!alive(handle, generation)) return Drive::Stopped;
            logger().info("MissionManager: [둘러보기] 자세 (%.2f, %.2f, %.2f, %.2f) 는 못 간다 (%s) — 건너뛴다", goal.joint_goal[0], h[0], h[1], h[2], error.c_str());
            error.clear();
            missed = true;
            continue;
          }
          std::this_thread::sleep_for(std::chrono::duration<double>(pol_.search.look_pause_s));  // 검출 왕복 ~0.2 s (벽시계 — 검출기는 배속을 모른다)
          if (seen()) return Drive::Found;
        }
      }
      if (quarter == 1 || !missed || !pol_.search.body_half_turn) break;  // 팔로 다 봤으면 몸은 안 돈다
      logger().info("MissionManager: [둘러보기] 팔로 못 본 쪽이 있다 → 몸을 천천히 반 바퀴");
      if (!turn(handle, generation, kPi, pol_.search.body_turn_speed)) {
        if (!alive(handle, generation)) return Drive::Stopped;
        logger().info("MissionManager: 여기서는 몸을 돌릴 수 없다 — 고개로만 본다");
      }
      if (seen()) return Drive::Found;
    }
  }
  logger().info("MissionManager: [둘러보기] 한 바퀴 다 봤다 (%.1f s 벽시계) — 고른 것 없음",
                std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  srf::msgs::moveit::MoveGroupGoal back;
  back.joint_goal = {pol_.head.look_pose[0], pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
  back.speed = pol_.pick.arm_fast;
  back.cartesian = false;
  if (!arm(handle, generation, back, error)) return alive(handle, generation) ? Drive::Failed : Drive::Stopped;
  return Drive::Arrived;
}

bool MissionManager::turn(Handle& handle, int generation, double radians, double speed) {
  double last = 0.0, turned = 0.0;
  try {
    last = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
  } catch (const std::exception&) {
    return false;
  }
  const double started = now();  // 로봇 시간 (시뮬레이터 배속을 올려도 같은 뜻)
  bool ok = false;
  while (alive(handle, generation) && now() - started < 10.0) {
    double yaw = last;
    try {
      yaw = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    turned += std::remainder(yaw - last, 2.0 * kPi);
    last = yaw;
    if (std::abs(turned) >= std::abs(radians) - 0.05) {
      ok = true;
      break;
    }
    srf::msgs::Twist twist;
    twist.angular.z = radians > 0.0 ? speed : -speed;  // 기본 1.6 빠르게 (사용자 지시 2026-12-07) — 로봇 최대 1.82
    publish<srf::msgs::Twist>("cmd_vel_nav", twist, srf::QOS_COMMAND);
    sim_sleep(0.05);
  }
  publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{}, srf::QOS_COMMAND);
  const double took = now() - started;
  logger().info("MissionManager: [회전] %.0f° 중 %.0f° 돌았다, %.1f s (평균 %.2f rad/s)%s", radians * 180.0 / kPi, turned * 180.0 / kPi, took,
                took > 0.0 ? std::abs(turned) / took : 0.0, ok ? "" : " — 못 다 돌았다");
  return ok;
}

std::optional<MissionManager::Target> MissionManager::visible_target() {
  srf::msgs::Point at;
  srf::msgs::Transform base_tf;
  try {
    base_tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    at = {base_tf.translation.x, base_tf.translation.y, 0.0};
  } catch (const std::exception&) {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  skip_ghosts();
  const auto* m = pick_target(markers_, wanted_, skipped_, at.x, at.y, pol_.search.see_range_m);
  if (!m) {  // 지금 프레임에 찾는 종류가 보인다: 마커가 두 번 쌓이길 기다리지 않고 그 자리 마커로 바로 (눈으로 본 것 = lock on 시작)
    double best_d = pol_.search.candidate_match_m;
    for (const auto& o : seen_) {
      if (!wanted_.count(o.category) || std::hypot(o.base.x, o.base.y) >= pol_.search.see_range_m) continue;
      const auto w = srf::tfmath::apply(base_tf, o.base);
      for (const auto& k : markers_.markers) {
        if (k.owner != "object_detector" || prop(k, "category") != o.category || skipped_.count(k.name)) continue;
        const double d = std::hypot(k.pose.position.x - w.x, k.pose.position.y - w.y);
        if (d < best_d) best_d = d, m = &k;
      }
    }
    if (m) logger().info("MissionManager: [후보] 지금 프레임에 %s 가 보인다 → 마커 %s 로 바로 (본 %s)", prop(*m, "category").c_str(), m->name.c_str(), prop(*m, "seen").c_str());
  }
  {  // 진단: 후보가 바뀔 때만 — 찾는 종류 마커마다 거리 · 본 횟수 · 넘긴 것
    std::string list;
    for (const auto& k : markers_.markers) {
      if (k.owner != "object_detector" || !wanted_.count(prop(k, "category"))) continue;
      const double d = std::hypot(k.pose.position.x - at.x, k.pose.position.y - at.y);
      list += " " + k.name + "(" + std::to_string(d).substr(0, 4) + "m,본" + prop(k, "seen") + (skipped_.count(k.name) ? ",넘김@" + std::to_string(skipped_.at(k.name)) : "") + (d >= pol_.search.see_range_m ? ",멂" : "") + ")";
    }
    if (list != last_candidates_) {
      last_candidates_ = list;
      logger().info("MissionManager: [후보] %s → %s", list.empty() ? "없음" : list.c_str(), m ? m->name.c_str() : "고른 것 없음");
    }
  }
  if (!m) return std::nullopt;
  return Target{m->name, prop(*m, "category"), m->pose.position, srf::tfmath::yaw_of(m->pose.orientation), m->scale};
}

std::optional<MissionManager::Target> MissionManager::refresh(const Target& t, double radius) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    if (m.name == t.name) return Target{m.name, t.category, m.pose.position, srf::tfmath::yaw_of(m.pose.orientation), m.scale};
  }
  // 이름이 바뀌었다 (검출기가 마커를 합치거나 다수결로 종류 이름을 고친다): 그 자리 15 cm 안의 같은 종류 마커로 이어 간다
  const srf::msgs::MapMarker* best = nullptr;
  double best_d = radius;
  for (const auto& m : markers_.markers) {
    if (m.owner != "object_detector" || prop(m, "category") != t.category) continue;
    const double d = std::hypot(m.pose.position.x - t.map.x, m.pose.position.y - t.map.y);
    if (d < best_d) best = &m, best_d = d;
  }
  if (!best) return std::nullopt;
  return Target{best->name, t.category, best->pose.position, srf::tfmath::yaw_of(best->pose.orientation), best->scale};
}

std::optional<bool> MissionManager::holding(std::string& why) {
  double grip = 0.0, current = std::numeric_limits<double>::quiet_NaN();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_) return std::nullopt;
    grip = (*joints_)[4];
    current = grip_current_;
  }
  why = "그리퍼 " + std::to_string(grip * 1000.0).substr(0, 5) + " mm · 전류 " + (std::isnan(current) ? std::string("?") : std::to_string(current).substr(0, 5)) + " A";
  // 전류가 있으면 전류로 (얇은 것을 쥐면 끝까지 닫혀도 누르고 있다), 없으면 끝까지 닫혔나로
  if (!std::isnan(current)) return current >= pol_.pick.hold_current_a;
  if (grip < pol_.pick.empty_grip) return std::nullopt;  // 끝까지 닫혔다 — 얇은 것을 쥐었을 수도 (눈으로 본다)
  return true;
}

bool MissionManager::still_on_floor(const std::string& category, const srf::msgs::Point& spot) {
  // 집은 자리 (map) 를 새 RealSense 영상 두 장으로 다시 본다: 그 종류가 아직 그 자리 (6 cm 안) 에 있으면 못 집은 것
  int seq = -1, frames = 0, hits = 0;
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(pol_.pick.floor_check_s));
  while (frames < 2 && std::chrono::steady_clock::now() < give_up) {
    std::vector<SeenObject> objects;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (seen_seq_ == seq) objects.clear();
      else {
        if (seq >= 0) ++frames;
        seq = seen_seq_;
        objects = seen_;
      }
    }
    if (frames == 0 || objects.empty()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }
    try {
      const auto at = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), spot);
      for (const auto& o : objects)
        if (o.category == category && std::hypot(o.base.x - at.x, o.base.y - at.y) < pol_.pick.floor_match_m) ++hits;
    } catch (const std::exception&) {
    }
  }
  return hits > 0;
}

void MissionManager::skip_ghosts() {
  for (const auto& m : markers_.markers) {
    if (m.owner != "object_detector" || skipped_.count(m.name)) continue;
    const auto category = prop(m, "category");
    // 세 번: 두 번이면 진짜 페트 (투명 — 가까이서 잘 안 잡힌다) 를 헛것으로 봤다 (seed 30)
    const bool ghost = std::any_of(ghosts_.begin(), ghosts_.end(), [&](const Ghost& g) {
      return g.count >= pol_.search.ghost_min_count && g.category == category && std::hypot(g.x - m.pose.position.x, g.y - m.pose.position.y) < pol_.search.ghost_match_m;
    });
    if (!ghost) continue;
    int seen = 0;
    try {
      seen = std::stoi(prop(m, "seen"));
    } catch (const std::exception&) {
    }
    skipped_[m.name] = seen;  // 5번 더 보이면 다시 고른다 (진짜 물체면) — 헛것은 이름이 바뀌어 거의 다시 안 온다
  }
}

bool MissionManager::collect(Handle& handle, int generation, const Target& t, std::string& error) {
  set_phase("대상", t.name);  // 마커로 고른 것 — 마커 자리로 간다 (눈에 안 보여도 실패가 아니다)
  publish_status("running", "recycle", "찾았다: " + t.name + " → 집으러 간다");
  eyed_category_.clear();
  if (!pick(handle, generation, t, error)) {
    std::string ignore;
    (void)release(handle, generation, ignore);  // 쥐다 만 것을 놓고 팔을 든다
    return false;
  }
  beep("mission_grab");
  // 벽·통 앞에서 집었으면 앞이 붙어 있다 — 그대로 Nav2 에 맡기면 제자리에서 돌지도 못하고 충돌 감시에 섰다 (rE: "들고 가다 앞 0.07~0.12 m" 121번)
  if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
    logger().info("MissionManager: [넣기] 집은 자리 앞 %.2f m 가 붙었다 → 25 cm 물러나서 간다", f->x);
    back_out(handle, generation, 0.25);
  }
  std::string category = t.category;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!eyed_category_.empty() && eyed_category_ != t.category && wanted_.count(eyed_category_)) category = eyed_category_;
  }
  if (category != t.category) logger().warn("MissionManager: [넣기] %s 는 마커로는 %s 지만 눈으로 본 %s 통에 넣는다", t.name.c_str(), t.category.c_str(), category.c_str());
  delivered_category_ = category;
  set_phase("넣기", t.name);
  publish_status("running", "recycle", t.name + " 를 쥐었다 → " + category + " 회수통으로");
  bool ok = deliver(handle, generation, category, error);
  // 통 앞까지 와서 못 넣었다 (칸에 비스듬히 들어가 칸막이에 걸려 통 앞면까지 못 붙었다 · seed 5) → 물러나 한 번 더
  if (!ok && alive(handle, generation) && error.find("떨어뜨렸다") == std::string::npos) {
    logger().warn("MissionManager: [넣기] %s 못 넣었다 (%s) → 30 cm 물러나 한 번 더", t.name.c_str(), error.c_str());
    error.clear();
    back_out(handle, generation, 0.30);
    ok = deliver(handle, generation, category, error);
  }
  if (!ok) {
    std::string ignore;
    // 그 자리 공중에서 놓으면 떨어져 굴러갔다 (seed 5: 0.2 m 에서 놓은 캔이 통 앞 작업 구역 밖으로) — 바닥까지 내려 놓는다
    double floor_z = 0.0;
    try {
      floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception&) {
    }
    if (alive(handle, generation)) (void)arm_to(handle, generation, {0.24, 0.0, floor_z + 0.05}, -1.0, pol_.pick.arm_fast, ignore);
    (void)release(handle, generation, ignore);  // shortcut: 못 넣으면 그 자리 바닥에 놓는다 — 다음 탐색이 다시 찾는다
    return false;
  }
  return true;
}

bool MissionManager::pick(Handle& handle, int generation, const Target& t, std::string& error) {
  // 1) 설 자리: 누운 긴 것은 긴 축 뒤 (그리퍼가 폭을 가로질러 쥔다 — 손가락은 6.5 cm 까지), 서 있거나 둥근 것은 지금 쪽에서 pol_.approach.standoff_m 앞
  srf::msgs::Pose2D robot;
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
  } catch (const std::exception& e) {
    error = std::string("로봇 위치가 없다: ") + e.what();
    return false;
  }
  const double length = std::max(t.size.x, t.size.y), width = std::min(t.size.x, t.size.y);
  const bool lying = t.size.z < pol_.pick.lying_height_m && width > 0.0 && length / width >= pol_.pick.lying_elongation;
  logger().info("MissionManager: [집기] %s 크기 (depth) %.3f x %.3f x 높이 %.3f, 긴 축 %.0f° → %s", t.name.c_str(), t.size.x, t.size.y, t.size.z, t.yaw * 180.0 / kPi,
                lying ? "누움 (긴 축 뒤로 가서 폭을 쥔다)" : "서 있거나 둥긂 (지금 쪽에서)");
  int attempt = 0;  // 이 종류를 몇 번 못 집었나 — 실패할 때마다 다른 쪽에서 다가간다 (같은 짓을 되풀이하지 않게)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    attempt = tries_[t.category];
  }
  // 1-1) 설 자리로 간다 (lie: 누운 긴 것 — 긴 축 뒤). 눈으로 붙은 뒤 누운 것으로 밝혀지면 한 번 더 부른다
  // axis (map, rad): 누운 것의 긴 축을 눈으로 쟀으면 그것 (아니면 마커 크기 · 방향)
  const auto approach = [&](bool lie, const srf::msgs::Point& at, double axis_seen = std::numeric_limits<double>::quiet_NaN()) -> bool {
    try {  // 두 번째 부를 때는 그새 움직였다 — 지금 자리에서 고른다
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
    } catch (const std::exception&) {
    }
    double heading = std::atan2(at.y - robot.y, at.x - robot.x);
    if (lie) {  // 긴 축 두 방향 중 로봇 쪽에서 가까운 것 (실패했으면 반대 끝)
      const double axis = !std::isnan(axis_seen) ? axis_seen : t.size.x >= t.size.y ? t.yaw : t.yaw + kPi / 2.0;
      const auto standoff = [&](double a) { return std::hypot(at.x - pol_.approach.standoff_m * std::cos(a) - robot.x, at.y - pol_.approach.standoff_m * std::sin(a) - robot.y); };
      heading = standoff(axis) <= standoff(axis + kPi) ? axis : axis + kPi;  // 늘 가까운 끝 — 반대 끝으로 돌아가면 물체를 빙 돌았다 (실기 2026-12-08)
    } else {
      // 쥐는 각도가 겹치지 않게 (180° 는 같은 각도로 쥐어 헛수고였다): 0 · 90 · ±45° — 긴 축을 모르는 누운 것도 넷 중 하나는 맞는다
      //   실기 (2026-12-08): 90° · 135° · 200° 쪽으로 돌아가며 다가가 물체 둘레를 빙빙 돌았다 (사용자: "왜 이렇게 회전하냐") → 지금 쪽에서 ±20° 만
      const auto& kTurn = pol_.approach.turns_rad;
      if (!kTurn.empty()) heading += kTurn[static_cast<std::size_t>(attempt) % kTurn.size()];
    }
    if (attempt > 0) {  // 같은 자리 · 같은 방향을 되풀이하지 않게 ±25° 흔든다 (난수 씨앗은 고정 — 같은 실행은 같은 순서로 재현된다)
      std::lock_guard<std::mutex> lock(mutex_);
      heading += std::uniform_real_distribution<double>(-pol_.approach.jitter_rad, pol_.approach.jitter_rad)(rng_);
    }
    if (attempt > 0) logger().info("MissionManager: [집기] %s 종류 %d번 못 집었다 → 이번엔 %.0f° 쪽에서 다가간다", t.category.c_str(), attempt, heading * 180.0 / kPi);
    // 설 자리가 셀 밖 (벽 너머) 이면 길이 안 나온다 → 방향을 돌려 가며 갈 수 있는 자리를 찾는다
    for (const double turn : {0.0, kPi / 4.0, -kPi / 4.0, kPi / 2.0, -kPi / 2.0, kPi}) {
      const double h = heading + turn;
      const srf::msgs::Pose2D spot{at.x - pol_.approach.standoff_m * std::cos(h), at.y - pol_.approach.standoff_m * std::sin(h), h};
      if (std::hypot(spot.x - robot.x, spot.y - robot.y) <= pol_.approach.arrived_m) break;
      publish_status("running", "recycle", t.name + (lie ? " (누움) 긴 축 뒤로 간다" : " 앞으로 간다"));
      error.clear();
      const auto d = drive(handle, generation, {spot}, false, error, &t.map);
      if (d == Drive::Arrived) break;
      if (d == Drive::Found) {  // 가는 길 바로 앞에 찾는 종류가 막았다 — 거기서 눈으로 붙는다
        error.clear();
        std::lock_guard<std::mutex> lock(mutex_);
        // 다른 물체면 그 자리에서 t 를 lock on 하면 뒤에 둔 t 를 찾아 헤매다 놓쳤다 (seed 17: pet_1 가는 길 몸 앞 can_3) → 실패로 돌려 가까운 그것부터
        if (found_ && found_->name != t.name) return error = "가는 길 몸 앞에 " + found_->name + " — 그것부터", false;
        break;
      }
      if (!alive(handle, generation) || error.find("셀 밖") == std::string::npos) {
        if (error.empty()) error = "집을 자리로 못 갔다";
        return false;
      }
      logger().info("MissionManager: [집기] %s 설 자리 (%.2f, %.2f, %.0f°) 가 셀 밖이다 → 다른 방향", t.name.c_str(), spot.x, spot.y, h * 180.0 / kPi);
      if (turn == kPi) return false;
    }
    return true;
  };
  // 지금 눈 (RealSense) 에 보이는 것은 Nav2 로 설 자리까지 돌아가지 않고 그 자리에서 바로 lock on (사용자 2026-12-08: "탐색 중에 보이면 바로 lock on")
  //   — 첫 시도만. 못 집었으면 (attempt > 0) 다른 쪽에서 다가간다. 누운 것은 lock on 뒤 긴 축 쪽으로 다시 붙는다 (아래 2-1)
  bool in_eye = false;
  if (attempt == 0) {
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& o : seen_) {
        const auto w = srf::tfmath::apply(tf, o.base);
        in_eye = in_eye || (o.category == t.category && std::hypot(o.base.x, o.base.y) < pol_.search.see_range_m && std::hypot(w.x - t.map.x, w.y - t.map.y) < pol_.approach.in_eye_match_m);
      }
    } catch (const std::exception&) {
    }
  }
  // 몸 가까이 (설 거리 + 20 cm 안) 있는 것은 Nav2 로 가지 않는다 — 실기 (2026-12-08) 발밑 18 cm 캔에 "40 cm 앞에 설 자리" 가 몸 뒤라
  //   Nav2 가 빙 돌아가는 길을 냈고, 바로 lock on 하면 너무 가까워 손목 카메라 화면 아래로 빠져 5번 못 봤다 (사용자: "발밑인데 왜 못 찾냐 · 플래닝 왜 이따구")
  //   → 그쪽으로 조금만 돌고 (몸은 덜 돌린다) 똑바로 물러나 물체가 화면에 들어오게 한 뒤 lock on
  double close_d = 1e9, close_bearing = 0.0;
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf), t.map);
    close_d = std::hypot(e.x, e.y), close_bearing = std::atan2(e.y, e.x);
  } catch (const std::exception&) {
  }
  if (pol_.approach.close_backup && !lying && close_d < pol_.approach.standoff_m + pol_.approach.close_margin_m) {
    logger().info("MissionManager: [집기] %s 몸 가까이 (%.2f m, %.0f°) — 길을 내지 않고 %s물러나 본다", t.name.c_str(), close_d, close_bearing * 180.0 / kPi,
                  std::abs(close_bearing) > pol_.approach.close_turn_rad ? "그쪽으로 돌고 " : "");
    if (std::abs(close_bearing) > pol_.approach.close_turn_rad) (void)turn(handle, generation, close_bearing, pol_.approach.turn_speed);  // 고개 (joint1 ±1.4) 로 볼 수 없는 옆 · 뒤만
    if (close_d < pol_.approach.standoff_m - 0.05) back_out(handle, generation, pol_.approach.standoff_m - close_d);
    if (!alive(handle, generation)) return error = "중지", false;
  } else if (pol_.approach.direct_if_in_eye && in_eye) {
    logger().info("MissionManager: [집기] %s 지금 눈에 보인다 → 설 자리로 돌지 않고 바로 lock on", t.name.c_str());
  } else if (!approach(lying, t.map)) {
    return false;
  }
  // 1-2) VLA 집기 (정책 pick.vla.enabled): 시범 데이터처럼 물체가 0.45~0.85 m 앞에 보이는 자리에서 넘긴다. 못 집으면 fallback 이면 아래 lock on 부터
  if (pol_.pick.vla.enabled) {
    set_phase("집기", t.name);
    if (vla_pick(handle, generation, t, error)) return true;
    if (!alive(handle, generation)) return error = "중지", false;
    if (!pol_.pick.vla.fallback) return false;
    logger().warn("MissionManager: [VLA] %s 못 집었다 (%s) → 스크립트 집기", t.name.c_str(), error.c_str());
    std::string ignore;
    (void)release(handle, generation, ignore);
    error.clear();
  }
  // 2) 눈 lock on: 마커로 고른 물체를 영상마다 다시 찾아 붙들고 (고개 joint1 · 몸) 한 걸음씩 다가가 몸 정면 pol_.lockon.pick_x_m 에 세운다
  srf::msgs::Point p;
  if (!lock_on(handle, generation, t, p, error)) return false;
  set_phase("집기", t.name);
  // 2-1) 벽에 붙은 낮은 것 (누운 것): 손가락이 벽 쪽으로 못 들어간다 → 팔을 길게 뻗어 (joint2·3, IK) 물체 너머에 손끝을 내리고
  //   몸 쪽으로 끌어온 뒤 다시 lock on (사용자 제안 2026-12-07). 서 있는 것은 위에서 내려 쥐므로 그대로
  // 깊이로 잰 윗면이 그 종류 가장 큰 것 (캔 13 cm · PET 17 cm) 보다 높으면 뒤의 벽이 섞인 값이다
  //   (seed 15·16 v11: 벽 옆 누운 캔을 윗면 0.16 으로 재 11~14 cm 위에서 빈손 8번) → 누운 것 (가운데 3 cm) 으로 보고 벽 긁기로 간다
  //   캔·종이: 선 것은 0.086~0.116 으로 쟀고 0.14 넘는 것은 모두 누운 것이었다 (rD 묶음 진실값)
  if (const double max_top = t.category == "pet" ? pol_.pick.max_top_pet_m : pol_.pick.max_top_m; 2.0 * p.z > max_top) {
    logger().warn("MissionManager: [집기] %s 윗면 %.3f 는 %s 로는 너무 높다 (벽이 섞였다) → 누운 것으로 본다", t.name.c_str(), 2.0 * p.z, t.category.c_str());
    p.z = 0.03;
  }
  if (const double top0 = 2.0 * std::max(p.z, 0.0); pol_.pick.wall_scrape && top0 < pol_.pick.lying_height_m) {
    double wall = 10.0;  // 물체 방향 ±10° 라이다 (라이다는 바닥 위 13 cm — 낮은 물체는 안 걸리고 벽만 걸린다)
    const double lx = p.x + 0.024, ly = p.y, bearing = std::atan2(ly, lx), item_d = std::hypot(lx, ly);
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_ && scan_->angle_increment != 0.0) {
        for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
          const double a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
          const double r = scan_->ranges[i];
          if (std::abs(std::atan2(std::sin(a - bearing), std::cos(a - bearing))) < 0.175 && std::isfinite(r) && r > scan_->range_min) wall = std::min(wall, r);
        }
      }
    }
    const double gap = wall - item_d;  // 물체 가운데 → 벽
    if (gap < pol_.pick.wall_gap_m) {  // 12 cm: 벽을 따라 누운 캔 (벽까지 8 cm) 은 긴 축 쪽으로 설 자리가 벽 속이라 못 쥐었다 (seed 12) — 끌어온다
      const double radius = std::max(top0 / 2.0, 0.02);
      const double far = std::min(item_d + radius + 0.01, wall - 0.025) - 0.024;  // base_link 기준 물체 방향 거리
      const double hook_z = std::max(0.012, top0 * 0.5);
      const double ux = std::cos(bearing), uy = std::sin(bearing);
      logger().info("MissionManager: [벽 긁기] %s 가운데 → 벽 %.3f m (윗면 %.3f) → 팔을 뻗어 %.3f m 에 손끝을 내리고 12 cm 끌어온다", t.name.c_str(), gap, top0, far + 0.024);
      std::string why;
      srf::msgs::Point a{far * ux, far * uy, hook_z};
      bool ok = fit_reach(handle, generation, a, {hook_z, hook_z + 0.06}, why) &&
                arm_to(handle, generation, {a.x, a.y, hook_z + 0.06}, pol_.pick.grip_closed, pol_.pick.arm_fast, why, 88.0) &&
                arm_to(handle, generation, a, -1.0, pol_.pick.arm_sweep, why, 88.0) &&
                arm_to(handle, generation, {a.x - pol_.pick.scrape_pull_m * ux, a.y - pol_.pick.scrape_pull_m * uy, hook_z}, -1.0, 1.0, why, 88.0) &&
                arm_to(handle, generation, {a.x - pol_.pick.scrape_pull_m * ux, a.y - pol_.pick.scrape_pull_m * uy, hook_z + 0.08}, -1.0, pol_.pick.arm_fast, why, 88.0);
      if (!ok) logger().warn("MissionManager: [벽 긁기] 다 못 했다 (%s) — 그대로 집어 본다", why.c_str());
      (void)arm_pose(handle, generation, pol_.head.look_pose, "", why);
      if (!alive(handle, generation)) return error = "중지", false;
      if (!lock_on(handle, generation, t, p, error)) return false;
    }
  }
  // 2-2) (벽에서 끌어온 뒤) 마커 높이 (depth) 가 틀려 선 것으로 보고 지금 쪽에서 왔는데 눈으로 보니 누운 긴 것이다 (seed 2 눌린 종이팩: 손가락이 폭 6 cm 위에 얹혀 빈손 5번)
  //   → 긴 축과 30° 넘게 어긋났으면 긴 축 뒤로 다시 가서 붙는다
  //   실기 (2026-12-08, 사용자: "가로로 누운 코코몽 종이팩을 못 집는다 · 각도 값도 줬잖아"): 마커 크기 (depth) 가 0 으로 와 이 검사를 건너뛰었다
  //   → 지금 눈에 보이는 그 물체의 긴 축을 직접 잰다: 깊이 덩어리 (길쭉함 1.6 이상) → 아니면 검출 모델의 화면 각도를 바닥에 투영
  //   팔은 손목 회전이 없어 (4 축) 손가락은 늘 몸 옆 방향으로 닫힌다 → 긴 축이 몸 앞 방향과 20° 넘게 어긋나면 긴 축 끝으로 다시 가서 붙는다
  for (int realign = 0; pol_.pick.lying_realign && realign < pol_.pick.realign_max && 2.0 * std::max(p.z, 0.0) < pol_.pick.lying_height_m; ++realign) {
    double axis_base = std::numeric_limits<double>::quiet_NaN();
    const char* how = "";
    try {
      const auto cam = tf_buffer_.lookup_transform("base_link", "camera_color_optical_frame").transform;
      std::lock_guard<std::mutex> lock(mutex_);
      const SeenObject* o = nullptr;
      for (const auto& s : seen_)
        if (s.category == t.category && std::hypot(s.base.x - p.x, s.base.y - p.y) < 0.08 && (!o || std::hypot(s.base.x - p.x, s.base.y - p.y) < std::hypot(o->base.x - p.x, o->base.y - p.y))) o = &s;
      if (o && o->elongation >= pol_.pick.lying_elongation && !std::isnan(o->axis_yaw)) {
        axis_base = o->axis_yaw, how = "깊이";
      } else if (o && !std::isnan(o->image_angle) && o->image_angle_confidence >= pol_.pick.angle_confidence_min) {
        // 화면 각도 → 바닥: 상자 가운데와 그 축으로 30 화소 (640x360 기준) 옮긴 점을 각각 카메라에서 물체 높이 바닥면으로 쏘아 잇는다
        static constexpr double kTanH = 0.6873, kTanV = kTanH * 9.0 / 16.0;
        const auto floor_at = [&](double u, double v) -> std::optional<srf::msgs::Point> {
          const auto o0 = srf::tfmath::apply(cam, srf::msgs::Point{0.0, 0.0, 0.0});
          const auto d = srf::tfmath::apply(cam, srf::msgs::Point{(u - 500.0) / 500.0 * kTanH, (v - 500.0) / 500.0 * kTanV, 1.0});
          const double dz = d.z - o0.z;
          if (dz > -1e-3) return std::nullopt;
          const double s = (p.z - o0.z) / dz;
          return srf::msgs::Point{o0.x + s * (d.x - o0.x), o0.y + s * (d.y - o0.y), p.z};
        };
        const double a = o->image_angle * kPi / 180.0;
        const auto f0 = floor_at(o->cx, o->cy), f1 = floor_at(o->cx + 30.0 * std::cos(a) * 1000.0 / 640.0, o->cy + 30.0 * std::sin(a) * 1000.0 / 360.0);
        if (f0 && f1) axis_base = std::atan2(f1->y - f0->y, f1->x - f0->x), how = "화면 각도";
      }
    } catch (const std::exception&) {
    }
    if (std::isnan(axis_base)) {
      logger().info("MissionManager: [집기] %s 낮다 (윗면 %.3f) 그런데 긴 축을 못 쟀다 — 지금 쪽에서 쥔다", t.name.c_str(), 2.0 * p.z);
      break;
    }
    const double off = std::abs(std::remainder(axis_base, kPi));  // 몸 앞 방향 (base_link x) 과 긴 축 사이
    logger().info("MissionManager: [집기] %s 누움 (윗면 %.3f) — 긴 축 (%s) 몸 앞과 %.0f°", t.name.c_str(), 2.0 * p.z, how, off * 180.0 / kPi);
    if (off <= pol_.pick.realign_off_rad) break;  // 20°: 지름 5.3 cm 캔을 30° 비스듬히 쥐면 손가락 사이가 6 cm 넘어 손가락이 캔 위에 얹혔다 (seed 6)
    Target again = t;
    double axis_map = axis_base;
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      again.map = srf::tfmath::apply(tf, p);
      axis_map = axis_base + srf::tfmath::yaw_of(tf.rotation);
    } catch (const std::exception&) {
    }
    logger().info("MissionManager: [집기] %s 가로로 누웠다 → 긴 축 끝 (%.0f° map) 으로 돌아가 다시 붙는다", t.name.c_str(), axis_map * 180.0 / kPi);
    if (!approach(true, again.map, axis_map) || !lock_on(handle, generation, again, p, error)) return false;
  }
  // 3) 쥔다: 위로 열고 들어가 → 내려가 → 닫고 → 든다. 높이는 depth 로 잰 물체 높이 (누운 것 가운데 · 선 것은 윗면 4 cm 아래)
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  // 높이 (v1 방식): 깊이로 잰 가운데 높이 (lock on 의 p.z, base_link) 의 두 배가 윗면. 윗면 8 cm 넘고 길쭉하지 않으면 서 있다
  //   서 있는 것은 윗면 4 cm 아래 (12 cm 까지) 를 위에서 (손목 88°), 누운 것은 가운데 + 5 mm (3 cm 아래로는 안 간다 — 1.6 cm 로 내려가 손가락이 바닥에 걸려 빈손이었다) 를 60° 로
  (void)floor_z;
  bool re_aimed = false;  // 손가락이 물체 위에 얹혀 옆으로 비켜 본 적이 있다
  const double top = 2.0 * std::max(p.z, 0.0);
  const bool long_shape = width > 0.0 && length / width >= pol_.pick.lying_elongation;
  const bool standing = top > pol_.pick.standing_top_m && !(long_shape && top <= pol_.pick.standing_max_z_m);
  // 얇게 눌린 것 (윗면 3 cm 아래): 3 cm 높이로는 손가락이 위로 미끄러져 빈손 (seed 7 종이팩 6번) → 두 번째부터 1.6 cm 로
  // 누운 것은 깊게 (사용자 지시 2026-12-07: 바닥 것을 못 집는다): 가운데보다 5 mm 아래 (base_link 0.8~3 cm = 바닥 위 1.8~4 cm),
  //   못 집었으면 다음엔 8 mm 위로 (엇갈아 본다)
  const double lie_z = std::clamp(std::min(p.z, top / 2.0) - 0.005, pol_.pick.lie_z_min_m, pol_.pick.lie_z_max_m) + (attempt % 2 == 1 ? 0.008 : 0.0);
  const double z = standing ? std::min(pol_.pick.standing_max_z_m, std::max(p.z, top - pol_.pick.standing_grip_below_m)) : lie_z;
  const double prefer = standing ? pol_.pick.wrist_standing_deg : pol_.pick.wrist_lying_deg;
  logger().info("MissionManager: [집기] %s 가운데 높이 %.3f → 윗면 %.3f, %s → %.3f 높이를 손목 %.0f° 로", t.name.c_str(), p.z, top, standing ? "서 있다" : "누웠다", z, prefer);
  publish_status("running", "recycle", t.name + " 를 집는다");
  logger().info("MissionManager: %s 집기 — 손끝 (%.2f, %.2f, %.2f)%s", t.name.c_str(), p.x, p.y, z, lying ? ", 누움" : "");
  if (!fit_reach(handle, generation, p, {z, z + pol_.pick.pre_grasp_m}, error)) return false;  // IK 가 안 나오면 몸을 앞뒤로 옮겨 닿게
  if (!arm_to(handle, generation, {p.x, p.y, z + pol_.pick.pre_grasp_m}, pol_.pick.grip_open, pol_.pick.arm_fast, error, prefer)) return false;
  if (pol_.pick.align.enabled) align_between_fingers(handle, generation, t, p, z + pol_.pick.pre_grasp_m, prefer);
  if (!arm_to(handle, generation, {p.x, p.y, z}, -1.0, pol_.pick.arm_sweep, error, prefer)) {  // IK 가 안 나왔다: 4 cm 물러나 한 번 더
    if (!alive(handle, generation)) return false;
    logger().info("MissionManager: [집기] 내려가는 손끝 IK 실패 (%s) → 4 cm 물러나 다시", error.c_str());
    error.clear();
    back_out(handle, generation, 0.04);
    p.x += 0.04;
    if (!arm_to(handle, generation, {p.x, p.y, z + pol_.pick.pre_grasp_m}, pol_.pick.grip_open, pol_.pick.arm_fast, error, prefer) ||
        !arm_to(handle, generation, {p.x, p.y, z}, -1.0, pol_.pick.arm_sweep, error, prefer))
      return false;
  }
  try {  // 진단: 내려간 손끝 (TF) — 바란 자리와 차이
    const auto tip_now = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
    logger().info("MissionManager: [집기] 내려간 손끝 (%.3f, %.3f, %.3f) — 바란 (%.3f, %.3f, %.3f), 바닥 %.3f", tip_now.x, tip_now.y, tip_now.z, p.x, p.y, z, floor_z);
    const auto tip_map = tf_buffer_.lookup_transform("map", "end_effector_link").transform.translation;
    const auto saw_map = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, p);
    logger().info("MissionManager: [집기] map: 손끝 (%.3f, %.3f, %.3f) · 눈으로 잰 물체 (%.3f, %.3f, %.3f) — 진실값과 맞춰 본다", tip_map.x, tip_map.y, tip_map.z, saw_map.x,
                  saw_map.y, saw_map.z);
  } catch (const std::exception&) {
  }
  // 누운 것인데 손끝이 바란 높이보다 1 cm 넘게 위에서 멈췄다 = 열린 손가락이 물체 위에 얹혔다 (누운 것 1~1.5 cm 높게 멈춘 7번 모두 빈손 — rD 묶음)
  //   → 쥐는 방향 (base y) 으로 1.5 · 3 cm 비켜 다시 내려 본다. 90° 돌아 다시 붙기는 1/7 (우유팩은 돌면 긴 쪽 12 cm 를 가로질렀다)
  if (!standing && !re_aimed) {
    const auto tip_height = [&]() {
      try {
        return tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation.z;
      } catch (const std::exception&) {
        return z;
      }
    };
    if (const double high = tip_height() - z; high > pol_.pick.finger_stuck_m) {
      re_aimed = true;
      logger().warn("MissionManager: [집기] %s 손끝이 %.1f cm 높게 멈췄다 — 손가락이 물체 위에 얹혔다 → 손목을 세우고 옆으로 비켜 다시 내려 본다", t.name.c_str(), high * 100.0);
      std::string why;
      bool fit = false;
      // 먼저 그 자리에서 손목을 세워 (88°) 위에서 내려 본다: 60° 로 비스듬히 오면 손바닥이 누운 캔 윗면 (5 cm) 에 닿아 손끝이 4~4.5 cm 에서 멈췄다 (seed 33)
      for (const double dy : pol_.pick.side_steps_m) {
        if (!arm_to(handle, generation, {p.x, p.y + dy, z + 0.04}, -1.0, pol_.pick.arm_fast, why, 88.0) ||
            !arm_to(handle, generation, {p.x, p.y + dy, z}, -1.0, pol_.pick.arm_sweep, why, 88.0))
          continue;
        if (tip_height() - z <= pol_.pick.finger_stuck_m) {
          p.y += dy;
          fit = true;
          logger().info("MissionManager: [집기] %s 손목을 세워 옆으로 %+.1f cm 에서 내려갔다", t.name.c_str(), dy * 100.0);
          break;
        }
      }
      if (!alive(handle, generation)) return error = "중지", false;
      if (!fit) {
        logger().warn("MissionManager: [집기] %s 비켜도 안 내려간다 — 처음 자리에서 그대로 쥐어 본다", t.name.c_str());
        (void)arm_to(handle, generation, {p.x, p.y, z + 0.04}, -1.0, pol_.pick.arm_fast, why, prefer);
        (void)arm_to(handle, generation, {p.x, p.y, z}, -1.0, pol_.pick.arm_sweep, why, prefer);
      }
    }
  }
  srf::msgs::Point pick_spot = t.map;  // 집는 자리 (map) — 든 뒤 다시 볼 곳
  try {
    pick_spot = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, srf::msgs::Point{p.x, p.y, 0.0});
  } catch (const std::exception&) {
  }
  std::optional<std::array<double, 5>> q;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
  }
  if (!q) {
    error = "팔 관절 (joint_states) 을 모른다";
    return false;
  }
  srf::msgs::moveit::MoveGroupGoal close;
  close.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
  close.grip = pol_.pick.grip_closed;
  close.speed = pol_.pick.arm_fast;
  close.cartesian = false;
  if (!arm(handle, generation, close, error)) return false;
  if (!arm_to(handle, generation, {p.x, p.y, z + pol_.pick.pre_grasp_m}, -1.0, pol_.pick.arm_sweep, error)) return false;
  srf::msgs::moveit::MoveGroupGoal carry;
  carry.joint_goal = {pol_.head.look_pose[0], pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
  carry.speed = pol_.pick.arm_sweep;  // 쥔 채로는 덜 빠르게 (빠지지 않게)
  carry.cartesian = false;
  if (!arm(handle, generation, carry, error)) return false;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
  }
  logger().info("MissionManager: [집기] 닫은 뒤 그리퍼 %.4f (빈손 기준 < %.4f)", q ? (*q)[4] : 0.0, pol_.pick.empty_grip);
  // 그리퍼가 끝까지 닫혀도 얇은 것 (찌그러진 캔·페트) 은 쥐고 있다 — 그 값만으로 놓으면 쥔 것을 버렸다 (진실값 releases=2).
  //   그때는 집은 자리를 다시 본다: 아직 바닥에 있으면 빈손
  std::string grip_why;
  const auto held = holding(grip_why);
  logger().info("MissionManager: [집기] 든 뒤 %s → %s", grip_why.c_str(), held ? (*held ? "쥐었다" : "빈손") : "모른다 (눈으로 본다)");
  bool empty = held ? !*held : true;
  if (!held) {
    const bool there = still_on_floor(t.category, pick_spot);
    logger().info("MissionManager: [집기] 그리퍼는 끝까지 닫혔다 → 집은 자리를 다시 봤다: %s", there ? "아직 있다 (빈손)" : "없다 (얇은 것을 쥐었다)");
    empty = there;
  }
  if (empty) {
    error = t.name + " 를 못 쥐었다 (그리퍼가 끝까지 닫혔다)";
    return false;
  }
  return true;
}

// 떨어뜨린 물체가 차체 위에 얹혔을 수 있다: 라이다 (x -0.024) 뒤 차체 윗면 (base_link z 0.094) 을 가운데 → 바깥으로 좌우 두 줄씩 그어 바닥으로 쳐낸다
void MissionManager::clear_deck(Handle& handle, int generation) {
  constexpr double kDeckZ = 0.094 + 0.035;
  int done = 0;
  for (const double x : {-0.10, -0.16}) {
    for (const double side : {1.0, -1.0}) {
      std::string why;
      if (!alive(handle, generation)) return;
      if (!arm_to(handle, generation, {x, side * 0.03, kDeckZ + 0.05}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0) ||
          !arm_to(handle, generation, {x, side * 0.03, kDeckZ}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0) ||
          !arm_to(handle, generation, {x, side * 0.20, kDeckZ}, pol_.pick.grip_open, pol_.pick.arm_sweep, why, 60.0)) {
        logger().info("MissionManager: [차체 쳐내기] (%.2f, %s) 줄은 못 갔다: %s", x, side > 0 ? "왼" : "오른", why.c_str());
        continue;
      }
      ++done;
    }
  }
  logger().info("MissionManager: [차체 쳐내기] 4줄 중 %d줄 그었다", done);
  std::string why;
  (void)arm_pose(handle, generation, pol_.head.look_pose, "", why);
}

// 회수통 칸에서 나올 때도 직각으로: 칸 앞 빈 자리 (kSquareBack) 만큼 똑바로 뒤로 (9 cm 만 물러나 칸 안에서 돌다가 칸막이에 걸려 바퀴가 헛돌고 방향 추정이 43° 틀어졌다)
void MissionManager::back_out(Handle& handle, int generation, double meters) {
  for (int k = 0; alive(handle, generation) && k < static_cast<int>(meters / 0.006); ++k) {  // 0.06 m/s × 0.1 s
    double rear = 10.0;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (scan_ && scan_->angle_increment != 0.0) {
        for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
          const double a = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
          const double r = scan_->ranges[i];
          // 몸 폭 통로 (|y| < 0.15) 의 뒤만 — ±40° 부채꼴은 회수통 칸 옆벽을 뒤로 보고 바로 섰다 (seed 7: 칸 안에 남아 돌다 벽에 1048 번)
          const double x = r * std::cos(a), y = r * std::sin(a);
          if (x < 0.0 && std::abs(y) < 0.15 && std::isfinite(r) && r > scan_->range_min) rear = std::min(rear, -x);
        }
      }
    }
    if (rear < 0.26) break;  // 몸 뒤 끝 0.197 + 여유
    base(-0.06);
    sim_sleep(0.1);
  }
  base(0.0);
}

bool MissionManager::square_in(Handle& handle, int generation, const srf::msgs::Pose2D& goal, std::string& error) {
  const auto pose = [&]() -> std::optional<srf::msgs::Pose2D> {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
      return srf::msgs::Pose2D{t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  };
  const auto wrap = [](double a) { return std::atan2(std::sin(a), std::cos(a)); };
  auto p = pose();
  if (!p) return error = "로봇 위치가 없다", false;
  const double turn_by = wrap(goal.theta - p->theta);
  if (std::abs(turn_by) > 0.05 && !turn(handle, generation, turn_by)) {
    if (!alive(handle, generation)) return error = "중지", false;
    logger().warn("MissionManager: [넣기] 칸과 직각으로 못 돌았다 — 그대로 들어간다");
  }
  const double c = std::cos(goal.theta), s = std::sin(goal.theta);
  double along = 0.0, lateral = 0.0;
  for (int k = 0; k < 200 && alive(handle, generation); ++k) {  // 0.06 m/s, 선 위로 (옆 오차 · 방향 오차를 같이 줄인다)
    p = pose();
    if (!p) break;
    along = (p->x - goal.x) * c + (p->y - goal.y) * s;    // 0 이면 approach, 음수면 아직 앞
    lateral = -(p->x - goal.x) * s + (p->y - goal.y) * c;  // 왼쪽 +
    if (along >= -0.01) break;
    if (const auto f = front(); f && f->x <= pol_.deliver.bin_stop_m) break;  // 통 앞면에 벌써 닿았다
    const double heading = wrap(p->theta - goal.theta);
    base(0.06, std::clamp(-3.0 * lateral - 2.0 * heading, -0.6, 0.6));
    sim_sleep(0.05);
  }
  base(0.0);
  if (p) logger().info("MissionManager: [넣기] 칸과 직각으로 들어왔다 — 남은 %.3f m, 옆 오차 %.3f m, 방향 오차 %.1f°", -along, lateral,
                       wrap(p->theta - goal.theta) * 180.0 / kPi);
  if (!alive(handle, generation)) return error = "중지", false;
  if (-along > 0.05) return error = "앞이 막혀 " + std::to_string(-along).substr(0, 5) + " m 남기고 섰다", false;
  return true;
}

bool MissionManager::deliver(Handle& handle, int generation, const std::string& category, std::string& error) {
  // 1) 그 종류 회수통 approach 마커 (role=bin_approach, category) 로 셀 이동 — 가는 길에 막은 물체는 쓸어 치운다
  std::optional<srf::msgs::Pose2D> approach;
  std::optional<srf::msgs::MapZone> bin;  // 회수통 자리는 마커 (zone kind=bin) 가 안다 — 놓을 자리도 거기서
  double bin_height = pol_.deliver.default_bin_height_m;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers) {
      if (prop(m, "role") == "bin_approach" && prop(m, "category") == category)
        approach = srf::msgs::Pose2D{m.pose.position.x, m.pose.position.y, srf::tfmath::yaw_of(m.pose.orientation)};
    }
    for (const auto& z : markers_.zones) {
      if (z.kind == "bin" && prop(z, "category") == category && z.size.z > 0.0) {
        bin_height = z.size.z;
        bin = z;
      }
    }
  }
  if (!approach) {
    error = category + " 회수통 approach 마커가 없다 (미션-마커)";
    return false;
  }
  publish_status("running", "recycle", category + " 회수통 앞으로");
  carrying_ = true;
  struct Carry {
    std::atomic<bool>& flag;
    ~Carry() { flag = false; }
  } carry{carrying_};
  // 회수통은 벽에 파인 칸이라 비스듬히 들어가면 칸막이에 낀다 (2026-12-07 사용자): 칸 앞 0.30 m 빈 자리로 먼저 가서
  //   칸과 직각으로 몸을 맞추고, 그 선을 따라 approach 까지 똑바로 들어간다
  const double kSquareBack = pol_.deliver.square_back_m;
  const srf::msgs::Pose2D pre{approach->x - kSquareBack * std::cos(approach->theta), approach->y - kSquareBack * std::sin(approach->theta), approach->theta};
  auto d = drive(handle, generation, {pre}, false, error);
  if (d == Drive::Failed && alive(handle, generation) && error.find("떨어뜨렸다") == std::string::npos) {  // 칸 앞이 막혔으면 approach 로 바로
    logger().warn("MissionManager: [넣기] 칸 앞 (%.2f, %.2f) 에 못 갔다 (%s) → approach 로 바로", pre.x, pre.y, error.c_str());
    error.clear();
    d = drive(handle, generation, {*approach}, false, error);
  } else if (d == Drive::Arrived) {
    if (!square_in(handle, generation, *approach, error)) {
      if (!alive(handle, generation)) return false;
      logger().warn("MissionManager: [넣기] 직각으로 다 못 들어갔다 (%s) → Nav2 로 approach 까지", error.c_str());
      error.clear();
      d = drive(handle, generation, {*approach}, false, error);
    }
  }
  if (d != Drive::Arrived) {
    if (error.empty()) error = category + " 회수통 앞으로 못 갔다";
    return false;
  }
  // 2) 통 앞면이 pol_.deliver.bin_stop_m 이 될 때까지 붙는다 (회수통은 치울 물체가 아니다 — 라이다 앞 점 그대로)
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } hold{holding_base_};
  for (int k = 0; k < 100 && alive(handle, generation); ++k) {
    const auto f = front();
    if (!f || f->x <= pol_.deliver.bin_stop_m) break;
    base(0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  if (!alive(handle, generation)) {
    error = "중지";
    return false;
  }
  const auto f = front();
  if (!f || f->x > pol_.deliver.bin_stop_m + 0.08) {
    error = category + " 회수통 앞면을 라이다로 못 찾았다";
    return false;
  }
  // 3) 통 위로 (앞 턱 6 cm 안쪽, 통 높이 + 6 cm) → 놓는다 → 팔을 든다 → 조금 물러난다
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  {
    std::string why;
    if (const auto held = holding(why); held && !*held) {
      error = "넣기 전에 보니 쥔 것이 없다 (" + why + ")";
      return false;
    }
  }
  publish_status("running", "recycle", category + " 회수통에 넣는다");
  srf::msgs::Point over{f->x + pol_.deliver.over_margin_m, 0.0, floor_z + bin_height + pol_.deliver.over_margin_m};
  if (bin) {  // 마커의 통 가운데를 몸 기준으로 (라이다 앞면은 확인만)
    try {
      const auto t = tf_buffer_.lookup_transform("base_link", "map").transform;
      const double yaw = srf::tfmath::yaw_of(t.rotation);
      const double mx = bin->pose.position.x, my = bin->pose.position.y;
      over.x = t.translation.x + std::cos(yaw) * mx - std::sin(yaw) * my;
      over.y = t.translation.y + std::sin(yaw) * mx + std::cos(yaw) * my;
      logger().info("MissionManager: [넣기] %s 통 가운데 (마커) = 몸 앞 (%.3f, %.3f), 라이다 앞면 %.3f", bin->name.c_str(), over.x, over.y, f->x);
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [넣기] 통 마커를 몸 기준으로 못 바꿨다 (%s) — 라이다 앞면으로", e.what());
    }
  }
  if (!fit_reach(handle, generation, over, {over.z}, error)) return false;
  if (!arm_to(handle, generation, over, -1.0, pol_.pick.arm_sweep, error)) return false;
  std::optional<srf::msgs::Point> dropped_at;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "end_effector_link").transform.translation;
    dropped_at = srf::msgs::Point{t.x, t.y, t.z};
  } catch (const std::exception&) {
  }
  if (!release(handle, generation, error)) return false;
  if (bin && dropped_at) {  // 놓은 손끝이 통 마커 상자 안이었나 (아니면 바닥에 떨군 것 — 그 종류는 계속 찾는다)
    const double yaw = srf::tfmath::yaw_of(bin->pose.orientation);
    const double dx = dropped_at->x - bin->pose.position.x, dy = dropped_at->y - bin->pose.position.y;
    const double u = std::cos(yaw) * dx + std::sin(yaw) * dy, v = -std::sin(yaw) * dx + std::cos(yaw) * dy;
    const bool inside = std::abs(u) <= bin->size.x / 2.0 + pol_.deliver.inside_margin_m && std::abs(v) <= bin->size.y / 2.0 + pol_.deliver.inside_margin_m;
    logger().info("MissionManager: [넣기] 놓은 손끝 map (%.3f, %.3f, %.3f) — %s 가운데에서 (%.3f, %.3f) → %s", dropped_at->x, dropped_at->y,
                  dropped_at->z, bin->name.c_str(), u, v, inside ? "통 안" : "통 밖");
    if (!inside) {
      back_out(handle, generation, pol_.deliver.backoff_m);
      error = "통 밖에 놓았다 (" + bin->name + " 가운데에서 " + std::to_string(u).substr(0, 5) + ", " + std::to_string(v).substr(0, 5) + ")";
      return false;
    }
  }
  back_out(handle, generation, pol_.deliver.backoff_m);
  return true;
}

bool MissionManager::release(Handle& handle, int generation, std::string& error) {
  std::optional<std::array<double, 5>> q;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
  }
  srf::msgs::moveit::MoveGroupGoal open;
  if (q) open.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
  else open.preset = "home";
  open.grip = pol_.pick.grip_open;
  open.speed = pol_.pick.arm_fast;
  open.cartesian = false;
  if (!arm(handle, generation, open, error)) return false;
  srf::msgs::moveit::MoveGroupGoal up;
  up.joint_goal = {pol_.head.look_pose[0], pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
  up.grip = pol_.pick.grip_open;
  up.speed = pol_.pick.arm_fast;
  up.cartesian = false;
  return arm(handle, generation, up, error);
}

std::optional<srf::msgs::Point> MissionManager::front() {
  std::optional<srf::msgs::LaserScan> scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    scan = scan_;
  }
  if (!scan) return std::nullopt;
  try {
    return front_point(*scan, tf_buffer_.lookup_transform("base_link", scan->header.frame_id).transform, pol_.drive.corridor_halfwidth_m);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<MissionManager::Blocker> MissionManager::blocker(double stop_x) {
  const auto f = front();
  if (!f || f->x > stop_x) return std::nullopt;
  try {
    const auto map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto at = srf::tfmath::apply(map_from_base, *f);
    std::lock_guard<std::mutex> lock(mutex_);
    const auto* m = object_at(markers_, at.x, at.y, 0.05);
    if (!m) return std::nullopt;
    const auto center = srf::tfmath::apply(srf::tfmath::inverse(map_from_base), m->pose.position);
    return Blocker{m->name, prop(*m, "category"), *f, center, m->pose.position, srf::tfmath::yaw_of(m->pose.orientation), m->scale};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool MissionManager::clear_aside(Handle& handle, int generation, const Blocker& b, std::string& error) {
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } release{holding_base_};
  std::optional<std::array<double, 5>> before;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    before = joints_;
  }
  // 1) 막은 점이 pol_.clear.sweep_x_m 가 되게 붙거나 물러난다 (cmd_vel_recycle 3 cm/s — 충돌 감시가 대상 앞에서 세우지 않게). 물러나는 것은 15 cm 까지.
  //    거리는 라이다 앞 점으로 잰다 — 가까이 가면 라이다가 물체의 다른 면을 봐서 마커와 짝이 안 맞을 때가 있다 (그때 "비었다" 로 보고 3번 만에 실패했다)
  for (int k = 0; k < 100; ++k) {
    if (!alive(handle, generation)) {
      base(0.0);
      error = "중지";
      return false;
    }
    const auto f = front();
    if (!f || f->x > pol_.drive.stop_x_m + 0.10) break;  // 앞이 비었다 (밀렸다·옆면이었다)
    const double gap = f->x - pol_.clear.sweep_x_m;
    if (std::abs(gap) <= 0.015 || (gap < 0.0 && k >= 50)) break;
    base(gap > 0.0 ? 0.03 : -0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  const auto close_point = front();
  if (!close_point || close_point->x > pol_.clear.sweep_x_m + 0.10) {
    logger().info("MissionManager: %s — 붙고 보니 앞이 비었다, 그냥 간다", b.name.c_str());
    return true;  // 쓸지 않았으니 횟수로 세지 않는다
  }
  auto now_blocked = blocker(pol_.clear.sweep_x_m + 0.10);
  if (!now_blocked) {  // 마커와 짝이 안 맞아도 붙기 시작한 물체로 본다 (크기·방향은 처음 본 마커)
    now_blocked = b;
    now_blocked->front = *close_point;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto known = std::find_if(pushed_at_.begin(), pushed_at_.end(),
                              [&](const auto& p) { return std::hypot(p.first.x - now_blocked->map.x, p.first.y - now_blocked->map.y) < pol_.clear.push_spot_m; });
    if (known != pushed_at_.end() && known->second >= pol_.clear.max_same_spot) {
      error = now_blocked->name + " 를 " + std::to_string(known->second) + "번 쓸었는데 그대로 막는다";
      return false;
    }
    if (known == pushed_at_.end()) pushed_at_.emplace_back(now_blocked->map, 1);
    else ++known->second;
  }
  // 2) 쓸 자리: 위치는 라이다 (막은 점 — 마커 가운데는 몇 cm 어긋난다), 크기·방향·높이는 depth 로 잰 마커 (scale · yaw · z)
  //    → 몸에서 본 물체 폭 w 를 막은 점 둘레로 놓고, 그 옆 끝 바깥에서 들어가 물체가 몸 통로 (±pol_.drive.corridor_halfwidth_m) 밖으로 나갈 때까지 joint1 호로 쓴다
  const srf::msgs::Point front_at = now_blocked->front;
  double rel = 0.0, w = 0.10, h = 0.05;
  try {
    const double robot_yaw = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    rel = now_blocked->yaw - robot_yaw;
    w = std::abs(now_blocked->size.x * std::sin(rel)) + std::abs(now_blocked->size.y * std::cos(rel));  // 몸 옆 (y) 으로 본 폭
    h = now_blocked->size.z;
  } catch (const std::exception&) {
  }
  if (!(w > 0.02)) w = now_blocked->category == "obstacle" ? 0.30 : 0.08;
  if (!(h > 0.01)) h = now_blocked->category == "obstacle" ? pol_.clear.box_height_m : 0.05;
  // 물체 옆 끝은 라이다 (깊이) 로 잰다: 앞 점 둘레로 이어진 가까운 점들 — 깊이가 멀리 튀는 곳이 끝 (마커 크기는 박스 폭을 0.08 로 잘못 잰 적이 있다)
  double y_lo = front_at.y - w / 2.0, y_hi = front_at.y + w / 2.0;
  {
    std::optional<srf::msgs::LaserScan> scan;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      scan = scan_;
    }
    try {
      if (scan) {
        if (const auto e = front_extent(*scan, tf_buffer_.lookup_transform("base_link", scan->header.frame_id).transform, front_at)) {
          y_lo = e->first, y_hi = e->second;
          w = y_hi - y_lo;
        }
      }
    } catch (const std::exception&) {
    }
  }
  // 가까운 점이 많은 쪽 (물체 몸통이 있는 쪽) 으로 민다 — 덜 밀어도 통로가 빈다. 손은 반대쪽 끝 (깊이가 먼 쪽) 바깥에서 들어간다
  const double mid = (y_lo + y_hi) / 2.0;
  const double side = mid < -0.02 ? -1.0 : (mid > 0.02 ? 1.0 : (side_room(true) >= side_room(false) ? 1.0 : -1.0));
  double floor_z = 0.0;  // 바닥 높이 (base_link) — base_footprint
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  const double y_from = side > 0.0 ? y_lo - 0.04 : y_hi + 0.04;  // 미는 쪽 반대편 끝 바깥 (깊이가 먼 쪽)
  const double y_to = side * (pol_.drive.corridor_halfwidth_m + 0.03);                // 손끝이 여기까지 = 물체 안쪽 끝이 통로 밖
  // 손끝 거리 (joint1 축에서) · 높이: 앞면 3 cm 안쪽 · 물체 높이 가운데가 먼저, 팔이 못 닿으면 (바닥 가까이는 0.30 m 가 안 닿았다) 가깝게 · 조금 높게 줄여 간다
  double reach = std::clamp(front_at.x + kArmYawX + (now_blocked->category == "obstacle" ? 0.06 : 0.03), 0.22, 0.30);  // 박스는 깊게 (앞 모서리만 치면 돌기만 했다)
  double z = floor_z + std::clamp(h * 0.5, 0.015, 0.10);
  const auto angle = [&](double y) { return std::clamp(std::asin(std::clamp(y / reach, -0.99, 0.99)), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad); };
  const auto reachable = [&](double r, double height) {
    const auto ok = [&](double yaw) {
      const srf::msgs::Point p{r * std::cos(yaw) - kArmYawX, r * std::sin(yaw), height};
      for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0)
        if (arm_reaches(p, pitch * kPi / 180.0, floor_z)) return true;
      return false;
    };
    const double save = reach;
    reach = r;
    const bool both = ok(angle(y_from)) && ok(angle(y_to));
    reach = save;
    return both;
  };
  [&] {
    for (double dz = 0.0; dz <= 0.0301; dz += 0.01)
      for (double r = reach; r >= 0.199; r -= 0.02)
        if (reachable(r, z + dz)) {
          reach = r, z += dz;
          return;
        }
  }();
  const double from = angle(y_from), to = angle(y_to);
  const auto tip = [&](double yaw, double height) { return srf::msgs::Point{reach * std::cos(yaw) - kArmYawX, reach * std::sin(yaw), height}; };
  logger().info("MissionManager: %s (%s) 가 길을 막았다 (앞 %.2f m, 폭 %.2f · 높이 %.2f — depth) → 팔로 %s 으로 쓴다 (joint1 %.2f → %.2f rad, 손끝 거리 %.2f · 높이 %.2f)",
                b.name.c_str(), b.category.c_str(), front_at.x, w, h, side > 0 ? "왼쪽" : "오른쪽", from, to, reach, z);
  publish_status("running", "recycle", b.name + " 이 길을 막았다 → 팔로 " + (side > 0 ? "왼쪽" : "오른쪽") + "으로 쓴다");
  if (!arm_to(handle, generation, tip(from, z + 0.10), pol_.pick.grip_closed, pol_.pick.arm_fast, error)) return false;  // 위에서 들어간다 (몸 쪽으로 접히지 않게)
  if (!arm_to(handle, generation, tip(from, z), -1.0, pol_.pick.arm_fast, error)) return false;
  std::optional<std::array<double, 5>> low;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    low = joints_;
  }
  if (!low) {
    error = "팔 관절 (joint_states) 을 모른다";
    return false;
  }
  srf::msgs::moveit::MoveGroupGoal sweep;
  sweep.joint_goal = {to, (*low)[1], (*low)[2], (*low)[3]};
  sweep.speed = pol_.pick.arm_sweep;
  sweep.cartesian = false;
  if (!arm(handle, generation, sweep, error)) return false;
  sweep.joint_goal = {to, (*low)[1] - 0.4, (*low)[2], (*low)[3]};  // 든다 (어깨를 뒤로)
  sweep.speed = pol_.pick.arm_fast;
  if (!arm(handle, generation, sweep, error)) return false;
  // 3) 팔을 쓸기 전 자세로 (모르면 home)
  srf::msgs::moveit::MoveGroupGoal back;
  if (before) {
    back.joint_goal = {(*before)[0], (*before)[1], (*before)[2], (*before)[3]};
    back.grip = std::max((*before)[4], 0.0);
  } else {
    back.preset = "home";
    back.grip = pol_.pick.grip_open;
  }
  back.cartesian = false;
  back.speed = pol_.pick.arm_fast;
  if (!arm(handle, generation, back, error)) return false;
  publish_status("running", "recycle", b.name + " 을 치웠다 → 다시 간다");
  return true;
}

bool MissionManager::fit_reach(Handle& handle, int generation, srf::msgs::Point& tcp, const std::vector<double>& heights, std::string& error) {
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  const auto reaches = [&](double x) {
    for (const double h : heights) {
      bool any = false;
      for (double pitch = -60.0; pitch <= 90.0 && !any; pitch += 5.0) any = arm_reaches({x, tcp.y, h}, pitch * kPi / 180.0, floor_z);
      if (!any) return false;
    }
    return true;
  };
  double shift = 0.0;  // 로봇이 앞으로 갈 거리 (+) — 손끝은 그만큼 가까워진다
  bool found = false;
  for (int k = 0; k <= 15 && !found; ++k) {
    for (const double s : {0.01 * k, -0.01 * k}) {
      if (reaches(tcp.x - s)) {
        shift = s, found = true;
        break;
      }
    }
  }
  if (!found) {
    error = "팔이 (" + std::to_string(tcp.x).substr(0, 5) + ", " + std::to_string(tcp.y).substr(0, 5) + ") 둘레 어디에도 닿지 않는다 (앞뒤 15 cm 를 봤다)";
    return false;
  }
  if (std::abs(shift) < 0.005) return true;
  // 닿는 자리로 몸을 옮긴다 (cmd_vel_recycle 3 cm/s) — 옮긴 뒤 손끝 자리는 map 으로 다시 잰다
  logger().info("MissionManager: 팔이 안 닿는다 (IK) → 몸을 %s 으로 %.0f cm 옮긴다", shift > 0.0 ? "앞" : "뒤", std::abs(shift) * 100.0);
  srf::msgs::Point in_map;
  try {
    in_map = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, tcp);
  } catch (const std::exception& e) {
    error = std::string("로봇 위치가 없다: ") + e.what();
    return false;
  }
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } hold{holding_base_};
  for (int k = 0; k < static_cast<int>(std::ceil(std::abs(shift) / 0.003)) && alive(handle, generation); ++k) {  // 0.03 m/s × 0.1 s
    base(shift > 0.0 ? 0.03 : -0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  if (!alive(handle, generation)) {
    error = "중지";
    return false;
  }
  try {
    const double z = tcp.z;
    tcp = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), in_map);
    tcp.z = z;
  } catch (const std::exception&) {
    tcp.x -= shift;
  }
  return true;
}

bool MissionManager::lock_on(Handle& handle, int generation, const Target& t, srf::msgs::Point& where, std::string& error) {
  set_phase("lockon", t.name);
  publish_status("running", "recycle", t.name + " lock on — 마커 자리를 서서 본다");
  publish<srf::msgs::String>("object_detector/lock", srf::msgs::String{t.category});  // viz 화면에 LOCK
  holding_base_ = true;
  struct Release {
    MissionManager& self;
    ~Release() {
      self.base(0.0);
      self.holding_base_ = false;
      self.publish<srf::msgs::String>("object_detector/lock", srf::msgs::String{""});
    }
  } release{*this};
  std::array<double, 4> q{pol_.head.look_pose[0], pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joints_) q = {(*joints_)[0], (*joints_)[1], (*joints_)[2], (*joints_)[3]};
  }
  srf::msgs::Point remembered = t.map;  // 그 물체의 바닥 자리 (map) — 영상마다 고친다
  int seq = -1, lost = 0;
  // 놓친 시간 (벽시계): 장 수로 세면 검출이 3 장/s → 30 장/s 로 빨라지자 0.8 s 만 놓쳐도 25 장이 되어 바로 그만뒀다 (실기 2026-12-08,
  //   사용자: "보였던 건 보인 거잖아") — 예전 장 수 (5 장/s 기준) 를 시간으로: 3 장 0.6 s · 6 장 1.5 s · 25 장 6 s
  auto eye_at = std::chrono::steady_clock::now();
  const auto lost_s = [&] { return lost > 0 ? std::chrono::duration<double>(std::chrono::steady_clock::now() - eye_at).count() : 0.0; };
  bool eyed = false;  // 이번 lock on 에서 눈으로 본 적이 있다 — 그 뒤로는 놓쳐도 마커로 되돌리지 않는다
  // 시작: 고개를 마커 쪽으로 먼저 돌리고 조금 숙인다 (보는 자세 그대로면 0.4 m 앞 바닥이 화면 아래 끝이라 못 봤다)
  double marker_r = pol_.approach.standoff_m;  // 마커까지 거리 (base_link) — 처음 고개 위아래를 거기에 맞춘다
  try {
    const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), remembered);
    q[0] = std::clamp(std::atan2(e.y, e.x + kArmYawX), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
    marker_r = std::hypot(e.x, e.y);
  } catch (const std::exception&) {
  }
  // 손목 카메라 화면 세로 가운데에 물체가 오는 고개 (joint4) — 시뮬 눈 검출 1,800 장의 거리 (base_link) 별 가운데값 (2026-12-07)
  //   놓친 뒤 마지막 고개 (멀리서 본 0.6) 둘레만 훑으면 0.2~0.3 m 앞 물체는 화면 아래로 빠져 15~20% 만 보였다 (같은 거리 1.0 이면 79%)
  const auto tilt_for = [&](double r) { return head_tilt_for(r, pol_.head.tilt_table); };
  q[3] = tilt_for(marker_r);  // 마커 자리가 화면 세로 가운데에 오게 (전에는 1.1 로 숙여 0.4 m 앞 마커가 화면 위로 빠졌다)
  // 고개 위아래 = 거리에 맞는 고개 (tilt_for — 가까울수록 숙인다) + 화면 세로 가운데로 맞춘 보정 (tilt_bias)
  //   전에는 보일 때 화면 오차만 조금씩 따라가 다가갈수록 물체가 화면 아래로 빠졌다 (사용자 2026-12-08: "가까이 갈수록 joint4 가 내려가야")
  double tilt_bias = 0.0;
  const auto command_head = [&] {
    srf::msgs::JointState head;
    head.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
    head.position = {q[0], q[1], q[2], q[3], pol_.pick.grip_open};
    publish<srf::msgs::JointState>("arm_joint_command_mission", head);  // joint_state_mux (50) — MoveIt (10) 보다 앞
  };
  for (int k = 0; k < 8; ++k) {  // 0.8 s — 고개가 돌고 새 영상이 오게
    command_head();
    base(0.0);
    sim_sleep(0.1);
  }
  double run_vx = 0.0, run_wz = 0.0;  // 멀 때는 새 영상을 기다리는 동안에도 이 속도로 이어 간다 (서고 가고를 되풀이하면 버벅였다)
  // 벽시계 12 s 안에 못 붙으면 그만 (벽 앞 캔 하나에 40 s 맴돌았다) — 다음엔 다른 쪽에서 다가간다
  auto lock_deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(pol_.lockon.deadline_s));  // 서서 오래 보는 동안은 늘린다
  // 눈으로 보는데 3 s (벽시계) 동안 1 cm 도 안 가까워지면 몸이 벽·통에 걸린 것이다 (seed 21: 벽 앞 캔에 몸을 비비며 12 s × 4번)
  //   → 한 번은 10 cm 물러나 다시, 또 그러면 다른 쪽에서 오게 바로 그만
  std::map<std::string, int> near_votes;  // 집는 자리 20 cm 안에서 눈으로 본 종류
  double best_err = 1e9;
  auto best_at = std::chrono::steady_clock::now(), last_tick = best_at;
  bool unstuck = false;
  auto sweep_t0 = std::chrono::steady_clock::now();  // 놓쳐서 훑기 시작한 때 (천천히 위아래 — 사인파)
  int jumps = 0;  // 눈으로 본 뒤 8 cm 넘게 튄 검출이 잇달아 온 수
  bool blocked_close = false;
  const auto lock_started = std::chrono::steady_clock::now();
  srf::msgs::Vector3 moved_at{1e9, 1e9, 0.0};  // 마지막으로 2 cm 넘게 움직였다고 본 몸 자리 (map)  // 눈앞 12 cm 안까지 와서 몸이 더 못 간다 (CollisionMonitor 가 앞 0.30 에서 세운다) — 여기서 팔로 집는다
  for (int step = 0; step < 400; ++step) {
    if (std::chrono::steady_clock::now() > lock_deadline) {
      error = "lock on: " + std::to_string(static_cast<int>(pol_.lockon.deadline_s)) + " 초 안에 집는 자리에 못 붙었다";
      return false;
    }
    // 새 영상 (검출기 답) 을 기다린다 — 검출기는 벽시계로 돈다. 기다리는 동안도 고개는 기억한 자리 (map → TF lookup) 를 계속 본다
    std::vector<SeenObject> objects;
    const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    for (;;) {
      if (!alive(handle, generation)) {
        error = "중지";
        return false;
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (seen_seq_ != seq) {
          seq = seen_seq_;
          objects = seen_;
          break;
        }
      }
      if (std::chrono::steady_clock::now() > give_up) {
        error = "lock on: 검출기 답이 없다";
        return false;
      }
      try {
        const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), remembered);
        q[0] = std::clamp(std::atan2(e.y, e.x + kArmYawX), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
        if (lost_s() < pol_.lockon.lost_stare_s) q[3] = std::clamp(tilt_for(std::hypot(e.x, e.y)) + tilt_bias, pol_.head.tilt_min, pol_.head.tilt_max);  // 영상 사이에도 다가간 만큼 숙인다
        command_head();
        // 멀면 이어 가되, 그새 다가가 버렸으면 선다 (영상이 늦을 때 지나치지 않게)
        if (e.x - pol_.lockon.pick_x_m < 0.08) run_vx = std::min(run_vx, 0.0);
      } catch (const std::exception&) {
      }
      base(run_vx, run_wz);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    srf::msgs::Transform map_from_base;
    try {
      map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
    } catch (const std::exception&) {
      continue;
    }
    const auto expected = srf::tfmath::apply(srf::tfmath::inverse(map_from_base), remembered);
    const SeenObject* best = nullptr;
    // 종류는 따지지 않는다 (물품끼리만): 실기 검출은 같은 물체를 영상마다 can · paper 로 번갈아 불렀다 — 종류는 마커 표 (votes) 가 정한다
    //   같은 종류가 판정 거리 안에 있으면 그것을 먼저 (옆에 다른 물품이 있을 때 엉뚱한 것을 쥐지 않게)
    const auto off = [&](const SeenObject& o) { return std::hypot(o.base.x - expected.x, o.base.y - expected.y); };
    // 눈으로 한 번도 못 봤고 세 장 넘게 놓쳤으면 마커 자리가 틀린 것이다 (단안 거리 오차 — seed 22·23: 진짜 캔이 마커에서 17~30 cm)
    //   → 같은 종류는 0.45 m 까지 받는다 (그 자리에 같은 종류 다른 마커가 있으면 다른 물체라 안 받는다)
    const double gate = !eyed && lost_s() >= pol_.lockon.lost_stare_s ? pol_.lockon.gate_unseen_m : pol_.lockon.gate_m;
    for (int pass = 0; pass < 2 && !(best && off(*best) <= gate); ++pass) {
      best = nullptr;
      for (const auto& o : objects) {
        if (o.category == "obstacle" || (pass == 0 && o.category != t.category)) continue;
        if (pass == 0 && off(o) > pol_.lockon.gate_m) {
          const auto at = srf::tfmath::apply(map_from_base, o.base);
          std::lock_guard<std::mutex> lock(mutex_);
          if (const auto* m = object_at(markers_, at.x, at.y, pol_.lockon.other_marker_m); m && m->name != t.name && prop(*m, "category") == o.category) continue;
        }
        if (pass == 1) {  // 다른 종류로 보인 것: 그 자리에 그 종류 마커가 따로 있으면 다른 물체다 (seed 5: 페트를 쫓다 20 cm 옆 캔을 쥐었다)
          const auto at = srf::tfmath::apply(map_from_base, o.base);
          std::lock_guard<std::mutex> lock(mutex_);
          if (const auto* m = object_at(markers_, at.x, at.y, pol_.lockon.other_marker_m); m && prop(*m, "category") == o.category) continue;
        }
        if (!best || off(o) < off(*best)) best = &o;
      }
    }
    // 0.25 m: 실기는 깊이 없이 바닥 투영이라 같은 물체가 영상마다 10~20 cm 흔들렸다 (0.15 여도 눈앞 것을 놓침으로 셌다)
    bool eye = best && off(*best) <= gate;
    // 본 뒤에는 8 cm 넘게 튄 한 두 장은 놓침으로 본다 — 실기 (2026-12-08) 0.21 m 캔이 영상마다 0.33~0.41 m (뒤 물체) 로 튀어
    //   기억이 그리로 옮겨 앞뒤로 오가다 12 s 를 다 썼다 (5번). 세 장 잇달아 그 자리면 받아들인다
    if (eye && eyed && std::hypot(srf::tfmath::apply(map_from_base, best->base).x - remembered.x, srf::tfmath::apply(map_from_base, best->base).y - remembered.y) > pol_.lockon.jump_m) {
      if (++jumps < pol_.lockon.jump_frames) eye = false;
      else jumps = 0;
    } else if (eye) {
      jumps = 0;
    }
    // 재설계 (2026-12-08 실기 lock on 54번 중 15번 성공): 실패 39번 중 20번은 마커 자리에서 한 번도 못 봤는데 그동안 같은 종류가 화면에 보였다
    //   (paper_191: paper 가 57장 보였는데 "한 번도 못 봤다"). 마커는 "어디를 볼지" 만 — "그 물체" 로 묶지 않는다
    //   → 0.6 s 놓치면 지금 화면에 보이는 가장 가까운 물품 (찾는 종류, 1 m 안) 으로 갈아타 그것을 쫓는다. 종류는 쥔 뒤 눈 표로 정한다
    if (pol_.lockon.retarget && !eye && lost_s() >= pol_.lockon.lost_stare_s) {
      const SeenObject* near = nullptr;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& o : objects) {
          if (!wanted_.count(o.category) || std::hypot(o.base.x, o.base.y) > pol_.lockon.retarget_range_m) continue;
          // 기억한 자리에서 가장 가까운 것 (몸에서 가장 가까운 것이면 실기에서 깊이가 0.2 ↔ 0.44 m 로 튀는 같은 캔 · 옆 캔 사이를 22번 오갔다)
          if (!near || off(o) < off(*near)) near = &o;
        }
      }
      if (near) {
        logger().info("MissionManager: [lock] %s 기억한 자리 (%.2f, %.2f) 에 없다 — 지금 보이는 %s (%.2f, %.2f) 로 갈아탄다", t.name.c_str(), expected.x, expected.y,
                      near->category.c_str(), near->base.x, near->base.y);
        remembered = srf::tfmath::apply(map_from_base, near->base);
        best = near;
        eye = true;
        jumps = 0;
      }
    }
    if (!eye) {
      std::string list;  // 진단: 이번 영상에 보인 것과 기억한 자리 차이
      for (const auto& o : objects)
        list += " " + o.category + "(" + std::to_string(o.base.x).substr(0, 5) + "," + std::to_string(o.base.y).substr(0, 5) + ")";
      logger().info("MissionManager: [lock] %s 영상에서 놓침 %d — 기억 (%.2f, %.2f) 고개 %.2f,%.2f, 보인 것:%s", t.name.c_str(), lost + 1, expected.x, expected.y, q[0], q[3],
                    list.empty() ? " 없음" : list.c_str());
      // 놓치면 서서 오래 본다 (아래 stare) — 그동안 검출기는 "보여야 할 자리에 안 보인다" 로 마커를 지운다 (사용자 제안 2026-12-08)
      //   마커가 지워졌으면 거기 없는 것이다 → 바로 그만 (넘긴 마커가 다시 찍혀 같은 자리에 12번까지 되돌아왔다, rH)
      ++lost;
      Target gone = t;
      gone.map = remembered;
      if (lost_s() >= pol_.lockon.lost_marker_check_s && !refresh(gone, pol_.lockon.marker_refresh_m)) {
        error = "lock on: " + t.name + (eyed ? " 를 놓쳤다" : " 를 한 번도 못 봤다") + " — 서서 오래 봐도 없어 마커가 지워졌다";
        return false;
      }
      if (lost_s() >= pol_.lockon.lost_give_up_s) {
        error = "lock on: " + t.name + (eyed ? " 를 놓쳤다" : " 를 한 번도 못 봤다");
        return false;
      }
    } else {
      lost = 0;
      eye_at = std::chrono::steady_clock::now();
    }
    // 영상에서 놓친 동안은 마커 자리 (검출기가 계속 고친다 — marker lock on) 로 다가간다
    if (!eye) {
      // 마커가 지워지거나 이름이 바뀌어도 포기하지 않는다: 기억한 자리 40 cm 안 같은 종류 마커로 잇고, 그것도 없으면 기억한 자리로 계속
      //   (놓친 횟수 · 12 s 한도가 끝을 낸다 — "마커도 없어졌다" 로 바로 그만두는 게 가장 잦은 실패였다)
      Target now = t;
      now.map = remembered;
      // 눈으로 본 뒤에는 마지막 본 자리를 믿는다 (seed 1: 눈 0.52 m · 마커 0.28 m — 놓칠 때마다 틀린 마커로 돌아가 계속 놓쳤다)
      if (const auto m = eyed ? std::nullopt : refresh(now, pol_.lockon.marker_refresh_m)) remembered = m->map;
      else if (!eyed && lost == 1) logger().info("MissionManager: [lock] %s 마커가 없다 — 기억한 자리 (%.2f, %.2f) 로 계속 다가가며 찾는다", t.name.c_str(), remembered.x, remembered.y);
      where = srf::tfmath::apply(srf::tfmath::inverse(map_from_base), remembered);
    } else {
      eyed = true;
      if (std::hypot(best->base.x - pol_.lockon.pick_x_m, best->base.y) < pol_.lockon.near_vote_m) ++near_votes[best->category];
      where = best->base;
      remembered = srf::tfmath::apply(map_from_base, where);
    }
    // 고개: 좌우 (joint1) 는 물체 방위로, 위아래 (joint4) 는 화면 세로 가운데로 (화면 1000 · 세로 화각 ~0.73 rad)
    q[0] = std::clamp(std::atan2(where.y, where.x + kArmYawX), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
    if (eye) {
      // 고개가 한계 (0.5 · 1.7) 에 닿았으면 보정을 더 쌓지 않는다 — 멀리서 0.5 에 붙은 채 -0.35 까지 쌓여 가까이 와서 고개가 덜 숙였다 (실기 2026-12-08)
      const double bias = std::clamp(tilt_bias + pol_.lockon.tilt_gain * (best->cy - 500.0) / 1000.0 * 0.73, -pol_.lockon.tilt_bias_limit, pol_.lockon.tilt_bias_limit);
      const double base_tilt = tilt_for(std::hypot(where.x, where.y));
      if (base_tilt + bias >= pol_.head.tilt_min && base_tilt + bias <= pol_.head.tilt_max) tilt_bias = bias;
      q[3] = std::clamp(base_tilt + tilt_bias, pol_.head.tilt_min, pol_.head.tilt_max);
    } else {  // 손목 카메라에 안 잡힌다 (Pi · 마커로 대략 자리만 안다): 그쪽을 위아래로 훑어 면밀히 본다
      // 한두 장 깜빡 놓친 것은 고개를 그대로 둔다 (실기 검출은 깜빡인다 — 바로 훑으면 물체가 화면 밖으로 나갔다)
      //   세 장 넘게 놓쳤으면 기억한 자리 거리에 맞는 고개를 가운데로 ±0.25 rad 를 3 s 에 한 번 천천히 오르내린다
      //   (전에는 영상마다 0 · ∓0.15 · ∓0.25 로 뛰어 실기에서 고개가 심하게 흔들렸다 — 사용자 2026-12-08, 검출 20 장/s 가 되자 더 심했다)
      if (lost_s() < pol_.lockon.lost_stare_s) sweep_t0 = std::chrono::steady_clock::now();
      const double sweep_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - sweep_t0).count();
      q[3] = std::clamp(tilt_for(std::hypot(where.x, where.y)) + tilt_bias + (lost_s() < pol_.lockon.lost_stare_s ? 0.0 : pol_.lockon.sweep_amp_rad * std::sin(2.0 * kPi * sweep_s / pol_.lockon.sweep_period_s)), pol_.head.tilt_min, pol_.head.tilt_max);
    }
    command_head();
    const double bearing = std::atan2(where.y, where.x), gap = where.x - pol_.lockon.pick_x_m;
    // 서는 것은 눈으로 보고 (마커만으로는 몇 cm 어긋나 못 쥐었다). 3 cm 안이면 선다 — 팔이 눈으로 잰 자리로 간다 (fit_reach)
    //   1.5 cm 는 실기 검출 흔들림 (±2 cm) 보다 좁아 캔 앞 0.21 m 에서 앞뒤로 오가다 12 s 를 넘겼다 (2026-12-08)
    if (eye && std::abs(where.y) < pol_.lockon.arrive_y_m && (std::abs(gap) < pol_.lockon.arrive_gap_m || (blocked_close && gap < pol_.lockon.blocked_gap_m))) {
      logger().info("MissionManager: %s lock on → 몸 앞 (%.2f, %.2f) 에 섰다", t.name.c_str(), where.x, where.y);
      std::string seen_c = t.category;
      for (const auto& [c, n] : near_votes)
        if (n > near_votes[seen_c]) seen_c = c;
      // 한 장으로는 마커 종류를 뒤집지 않는다. 집다가 다시 lock on 하면 (끌어오기 뒤) 앞에서 본 종류를 표가 모자란 새 판정으로 덮지 않는다
      //   (seed 37 J: 종이 6장 vs 0 으로 봤는데 두 번째 lock on 이 마커 종류 pet 으로 되돌려 pet 통에 넣었다)
      if (near_votes[seen_c] >= pol_.lockon.vote_min) eyed_category_ = seen_c;
      else if (eyed_category_.empty()) eyed_category_ = t.category;
      if (eyed_category_ != t.category)
        logger().warn("MissionManager: [lock] %s 가까이서 눈으로 보니 %s 다 (%d 장 vs %s %d 장)", t.name.c_str(), eyed_category_.c_str(), near_votes[eyed_category_], t.category.c_str(), near_votes[t.category]);
      sim_sleep(0.6);  // mission 입력이 mux 에서 풀리게 (timeout 0.5) — 다음 팔 동작은 MoveIt
      return true;
    }
    // 서서 오래 본다: 움직이며 보면 0.3~0.55 m 에서 놓쳤다 (rF·G·H 놓침 262번 중 170번) — 몸을 세우고 고개만 훑는다. 그리퍼 밑에 가린 것 (gap < 0.10) 은 아래에서 물러난다
    //   눈으로 보기 전에는 (lockon 처음) 마커 자리 0.6 m 안이면 처음부터 서서 본다 — 더 멀면 마커 자리로 다가간다
    const bool stare = !eye && (lost_s() >= pol_.lockon.lost_stare_s || (!eyed && std::hypot(where.x, where.y) < 0.6)) && gap >= 0.10;
    const auto now_wall = std::chrono::steady_clock::now();
    if (stare) lock_deadline += now_wall - last_tick;
    // 멀리서 (집는 자리까지 20 cm 넘게) 보며 다가가는 동안은 12 s 를 쓰지 않는다 — 0.9 m 에서 시작하면 가는 데만 8 s 였다 (실기 2026-12-08). 전체는 40 s 까지
    if (pol_.lockon.far_extend && eye && gap > pol_.lockon.far_gap_m && now_wall - lock_started < std::chrono::duration<double>(pol_.lockon.deadline_max_s)) lock_deadline += now_wall - last_tick;
    // 몸이 실제로 움직였으면 (map 2 cm) 막힌 것이 아니다 — 눈으로 잰 거리만 보면 멀리서 깊이가 ±20 cm 튀어 0.10 m/s 로 가는 중에 "3 s 안 가까워졌다" 로 물러났다
    if (std::hypot(map_from_base.translation.x - moved_at.x, map_from_base.translation.y - moved_at.y) > pol_.lockon.stuck_move_m) {
      moved_at = map_from_base.translation;
      best_at = now_wall;
    }
    // 놓친 동안 (일부러 물러난다) · 크게 도는 동안은 시계를 멈춘다 — 안 그러면 깜빡 놓쳐 물러난 것을 막힌 것으로 셌다 (seed 25)
    if (!eye || std::abs(bearing) > pol_.lockon.turn_only_bearing_rad) best_at += now_wall - last_tick;
    last_tick = now_wall;
    if (eye && std::abs(bearing) <= pol_.lockon.turn_only_bearing_rad) {
      const double err = std::hypot(gap, where.y);
      if (err < best_err - 0.01 || err < 0.03) best_err = std::min(best_err, err), best_at = now_wall;
      if (now_wall - best_at > std::chrono::duration<double>(pol_.lockon.stuck_s)) {
        // 실기 (2026-12-08): 키 큰 종이팩을 라이다가 보고 앞 0.30 m 에서 세워 0.31 m 에 12 s 서 있다 넘겼다 (4번) → 가까우면 여기서 팔로 집는다
        if (gap < pol_.lockon.blocked_gap_m && std::abs(where.y) < pol_.lockon.arrive_y_m) {
          logger().warn("MissionManager: [lock] %s 몸 앞 %.2f m 에서 더 못 간다 → 여기서 팔을 뻗어 집는다", t.name.c_str(), where.x);
          blocked_close = true;
          continue;
        }
        if (unstuck) return error = "lock on: 몸이 막혀 못 붙는다 (3 s 동안 안 가까워졌다)", false;
        logger().warn("MissionManager: [lock] %s 3 s 동안 안 가까워졌다 (몸이 막혔다) → 10 cm 물러나 다시", t.name.c_str());
        unstuck = true;
        back_out(handle, generation, pol_.lockon.stuck_backoff_m);
        best_err = 1e9, best_at = std::chrono::steady_clock::now();
        continue;
      }
    }
    double wz = std::abs(where.y) >= 0.015 ? std::clamp(pol_.lockon.turn_gain * bearing, -pol_.lockon.max_wz, pol_.lockon.max_wz) : 0.0;
    if (std::abs(bearing) > pol_.lockon.turn_only_bearing_rad) {  // 옆·뒤: 고개만으로는 손목 카메라가 못 본다 (v1) — 몸을 먼저 그쪽으로 크게 돌린다 (서지 않고 이어서)
      // 0.6 rad/s: 실기 검출은 0.2~0.3 s 에 한 번 — 1.6 으로 돌면 영상 사이에 40° 넘게 돌아 물체를 지나쳐 맴돌았다
      run_vx = 0.0, run_wz = std::clamp(pol_.lockon.turn_gain * bearing, -pol_.lockon.max_wz, pol_.lockon.max_wz);
      if (double a = 0.0; turn_room(&a) < pol_.lockon.turn_room_m) run_wz = 0.0, run_vx = std::abs(a) > kPi / 2.0 ? pol_.lockon.creep_vx : -pol_.lockon.creep_vx;  // 뒤가 붙었으면 앞으로 (물러나면 벽에 박았다)
      base(run_vx, run_wz);
      continue;
    }
    logger().info("MissionManager: [lock] %s %s%s (%.3f, %.3f) 고개 %.2f,%.2f", t.name.c_str(), eye ? "눈" : "마커",
                  eye && best->category != t.category ? ("=" + best->category).c_str() : "", where.x, where.y, q[0], q[3]);
    double vx = std::abs(bearing) < pol_.lockon.drive_bearing_rad && std::abs(gap) >= pol_.lockon.min_vx ? std::clamp(pol_.lockon.approach_gain * gap, -0.04, pol_.lockon.max_vx) : 0.0;
    if (!eye && gap < pol_.lockon.blocked_gap_m) vx = std::min(vx, 0.0);  // 마커만으로는 더 붙지 않는다 — 눈으로 보고 붙는다 (마커가 틀려 물체 앞을 지나쳐 섰다)
    // 눈 앞 0.26 m 까지 와서 놓치면 그리퍼 바로 밑이라 손목 카메라에 가린다 (sim: 15 번 내리 못 봤다) → 천천히 물러나 다시 화면에 넣는다
    if (!eye && lost_s() >= pol_.lockon.lost_backoff_s && gap < 0.10) vx = -pol_.lockon.creep_vx;
    if (stare) vx = 0.0, wz = 0.0;
    if (vx != 0.0 && std::abs(vx) < pol_.lockon.min_vx) vx = vx > 0.0 ? pol_.lockon.min_vx : -pol_.lockon.min_vx;
    // 옆·뒤가 붙었다 — 돌면 몸 모서리가 닿는다: 옆이면 물러나고 뒤면 앞으로 (늘 물러나 뒤 벽에 수십 번 부딪혔다, seed 24)
    //   다만 이미 앞으로 다가가는 중이면 돌지만 말고 그대로 간다 (옆 박스 때문에 물러나기만 해 물체에서 멀어졌다, seed 26 F)
    if (double a = 0.0; wz != 0.0 && turn_room(&a) < pol_.lockon.turn_room_m) {
      wz = 0.0;
      if (vx <= 0.0) vx = std::abs(a) > kPi / 2.0 ? pol_.lockon.creep_vx : -pol_.lockon.creep_vx;
    }
    if (eye && gap > 0.08 && std::abs(where.y) < 0.05) {  // 멀다: 서지 않고 이어 간다 (다음 영상까지 이 속도)
      run_vx = vx, run_wz = wz;
      base(vx, wz);
      continue;
    }
    run_vx = run_wz = 0.0;
    for (int k = 0; k < 2; ++k) {  // 가깝다: 한 걸음 (로봇 시간 0.2 s) 움직이고 서서 본다 — 정밀하게
      base(vx, wz);
      sim_sleep(0.1);
    }
    base(0.0);
  }
  error = "lock on: 시간 안에 집는 자리에 못 왔다";
  return false;
}

void MissionManager::align_between_fingers(Handle& handle, int generation, const Target& t, srf::msgs::Point& p, double height, double prefer) {
  // 손목 카메라는 그리퍼와 한 몸이라 손끝은 화면 늘 같은 자리 (gripper 화소) 에 비친다 (사용자 제안 2026-12-08: "그리퍼 사이 시야로 lock on 된 것을 집어넣게")
  //   → 물체 상자 가운데가 그 자리에 오도록 손끝을 옮긴다. 깊이 · 카메라 자세 오차와 상관없이 화면에서 맞춘다 (최대 6 번, 한 번에 6 cm 까지)
  static constexpr double kTanH = 0.6873;            // tan(69° / 2) — D435 컬러 가로 화각
  static constexpr double kTanV = kTanH * 9.0 / 16.0;  // 16:9
  const srf::msgs::Point start = p;
  int seq = -1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seq = seen_seq_;
  }
  for (int k = 0; k < pol_.pick.align.max_iters; ++k) {
    // 팔이 선 뒤 새 영상 두 장 (흔들림이 가라앉은 것)
    std::vector<SeenObject> view;
    std::optional<std::array<double, 2>> gripper;
    for (int frames = 0; frames < 2; ++frames) {
      const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(1);
      for (;;) {
        if (!alive(handle, generation)) return;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (seen_seq_ != seq) {
            seq = seen_seq_;
            view = seen_view_;
            gripper = seen_gripper_;
            break;
          }
        }
        if (std::chrono::steady_clock::now() > give_up) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
    }
    if (!gripper) return;
    // 손끝 자리에 가장 가까운 물품 상자 (찾는 종류 먼저)
    const SeenObject* best = nullptr;
    const auto px = [&](const SeenObject& o) { return std::hypot(o.cx - (*gripper)[0], o.cy - (*gripper)[1]) - (o.category == t.category ? pol_.pick.align.category_bonus_px : 0.0); };
    for (const auto& o : view) {
      if (o.category == "obstacle" || o.category == "bin" || o.category == "tag") continue;
      // 손끝 자리에서 화면 1/4 (250) 넘게 떨어진 것은 다른 물체다 — 실기 (2026-12-08) 화면 (-654, -632) 의 다른 캔 쪽으로 3 cm 옮겨 빈손
      if (std::hypot(o.cx - (*gripper)[0], o.cy - (*gripper)[1]) > pol_.pick.align.reject_px) continue;
      if (!best || px(o) < px(*best)) best = &o;
    }
    if (!best) {
      logger().info("MissionManager: [집기 시야] %s 손 위에서 화면에 물품이 안 보인다 — 눈으로 잰 자리 그대로", t.name.c_str());
      return;
    }
    const double du = best->cx - (*gripper)[0], dv = best->cy - (*gripper)[1];
    if (std::hypot(du, dv) < pol_.pick.align.accept_px) {
      logger().info("MissionManager: [집기 시야] %s 그리퍼 사이에 들어왔다 (화면 %.0f, %.0f) — 고친 양 (%+.1f, %+.1f) cm", t.name.c_str(), du, dv,
                    (p.x - start.x) * 100.0, (p.y - start.y) * 100.0);
      return;
    }
    srf::msgs::Transform cam;
    try {
      cam = tf_buffer_.lookup_transform("base_link", "camera_color_optical_frame").transform;
    } catch (const std::exception&) {
      return;
    }
    const auto o0 = srf::tfmath::apply(cam, srf::msgs::Point{0.0, 0.0, 0.0});
    const auto ox = srf::tfmath::apply(cam, srf::msgs::Point{1.0, 0.0, 0.0});
    const auto oy = srf::tfmath::apply(cam, srf::msgs::Point{0.0, 1.0, 0.0});
    const double r = std::max(0.05, std::hypot(p.x - o0.x, p.y - o0.y, p.z - o0.z));  // 카메라 → 물체 가운데 (눈으로 잰 높이)
    const double mx = du / 500.0 * kTanH * r, my = dv / 500.0 * kTanV * r;  // 화면 오차 → 카메라 x (오른쪽) · y (아래) m
    double cx = pol_.pick.align.gain * (mx * (ox.x - o0.x) + my * (oy.x - o0.x)), cy = pol_.pick.align.gain * (mx * (ox.y - o0.y) + my * (oy.y - o0.y));
    const double n = std::hypot(cx, cy);
    if (n > pol_.pick.align.step_m) cx *= pol_.pick.align.step_m / n, cy *= pol_.pick.align.step_m / n;  // 한 걸음 3 cm 까지
    srf::msgs::Point next{p.x + cx, p.y + cy, p.z};
    if (std::hypot(next.x - start.x, next.y - start.y) > pol_.pick.align.total_m) {
      logger().info("MissionManager: [집기 시야] %s 6 cm 넘게 고쳐야 한다 — 다른 물체를 본 것 같아 그만", t.name.c_str());
      return;
    }
    std::string why;
    if (!arm_to(handle, generation, {next.x, next.y, height}, pol_.pick.grip_open, pol_.pick.arm_fast, why, prefer)) {
      logger().info("MissionManager: [집기 시야] %s 손을 (%.3f, %.3f) 로 못 옮긴다 (%s)", t.name.c_str(), next.x, next.y, why.c_str());
      return;
    }
    logger().info("MissionManager: [집기 시야] %s 화면 오차 (%.0f, %.0f) → 손끝 %+.1f, %+.1f cm", t.name.c_str(), du, dv, cx * 100.0, cy * 100.0);
    p.x = next.x, p.y = next.y;
  }
}

bool MissionManager::vla_pick(Handle& handle, int generation, const Target& t, std::string& error) {
  // 시범은 둘러보는 자세 (look_pose = teacher.json ready_pose) · 그리퍼 연 채로 시작했다
  srf::msgs::moveit::MoveGroupGoal ready;
  ready.joint_goal = {pol_.head.look_pose[0], pol_.head.look_pose[1], pol_.head.look_pose[2], pol_.head.look_pose[3]};
  ready.grip = pol_.pick.grip_open;
  ready.speed = pol_.pick.arm_fast;
  ready.cartesian = false;
  if (!arm(handle, generation, ready, error)) return false;
  static const std::map<std::string, std::string> kWord{{"can", "can"}, {"pet", "plastic bottle"}, {"paper", "paper box"}};  // vla_demos category_word 중 하나
  const auto word = kWord.find(t.category);
  srf::Json goal = srf::Json::object();
  goal["task"] = "pick up the " + (word != kWord.end() ? word->second : t.category);
  goal["url"] = pol_.pick.vla.url;
  goal["execute_steps"] = pol_.pick.vla.execute_steps;
  goal["hz"] = pol_.pick.vla.hz;
  goal["timeout_s"] = pol_.pick.vla.timeout_s;
  publish_status("running", "recycle", t.name + " VLA 로 집는다");
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::String, srf::msgs::String, srf::msgs::String>> h;
  try {
    h = vla_->send_goal(srf::msgs::String{goal.dump()});
  } catch (const std::exception& e) {
    error = std::string("VLA (vla_pick) 없음: ") + e.what();
    return false;
  }
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
  while ((result = h->result(0.05)).status == srf::GoalStatus::Accepted) {
    if (!alive(handle, generation)) {
      (void)h->cancel();
      error = "중지";
      return false;
    }
  }
  head_held_ = true;  // vla_pilot 이 arm_joint_command_mission 으로 팔을 쥐었다 — 다음 MoveIt 전에 mux 를 놓게
  const auto* text = std::any_cast<srf::msgs::String>(&result.result);
  const auto r = text ? srf::Json::parse(text->data) : std::nullopt;
  if (!r || !(*r)["ok"].as_bool()) {
    error = "VLA: " + (r ? (*r)["reason"].as_string("?") + " " + (*r)["detail"].as_string() : std::string("결과 없음"));
    return false;
  }
  std::string why;
  if (holding(why).value_or(false)) {
    logger().info("MissionManager: [VLA] %s 쥐었다 (%s)", t.name.c_str(), why.c_str());
    return true;
  }
  error = "VLA 가 끝났는데 쥐지 않았다 (" + why + ")";
  return false;
}

bool MissionManager::arm(Handle& handle, int generation, srf::msgs::moveit::MoveGroupGoal goal, std::string& error) {
  // 관절 목표는 한계 안으로 (재 둔 관절 값이 한계를 조금 넘으면 MoveIt 이 거부했다 — 집기 닫기)
  static constexpr std::array<double, 4> lower{-2.827433388230814, -1.790707812546182, -0.9424777960769379, -1.790707812546182};
  static constexpr std::array<double, 4> upper{2.827433388230814, 1.5707963267948966, 1.382300767579509, 2.0420352248333655};
  for (std::size_t i = 0; i < goal.joint_goal.size() && i < 4; ++i) goal.joint_goal[i] = std::clamp(goal.joint_goal[i], lower[i] + 1e-4, upper[i] - 1e-4);
  if (head_held_) {  // 주행 중 미션이 쥔 고개를 mux 가 MoveIt 에 넘기게 (timeout 0.5) — 아니면 궤적 첫 0.5 s 가 묻히고 튄다
    sim_sleep(pol_.lockon.release_wait_s);
    head_held_ = false;
  }
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback, srf::msgs::moveit::MoveGroupResult>> h;
  try {
    h = move_->send_goal(goal);
  } catch (const std::exception& e) {
    error = std::string("팔 (move_action) 없음: ") + e.what();
    return false;
  }
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
  while ((result = h->result(0.05)).status == srf::GoalStatus::Accepted) {
    if (holding_base_) base(0.0);  // 치우는 동안 바닥을 쥐고 있는다 (mux 가 Nav2 로 넘기지 않게 — timeout 0.5 s)
    if (!alive(handle, generation)) {
      (void)h->cancel();
      error = "중지";
      return false;
    }
  }
  const auto* r = std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result.result);
  if (result.status == srf::GoalStatus::Succeeded && r && r->error_code == srf::msgs::moveit::MoveGroupResult::NONE) return true;
  error = "팔: " + (r && !r->error_msg.empty() ? r->error_msg : std::string("MoveIt 실패"));
  return false;
}

bool MissionManager::arm_to(Handle& handle, int generation, const srf::msgs::Point& tcp, double grip, double speed, std::string& error, double prefer) {
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  // 손목 각: 기구학으로 닿는 것 중 60° (내려다봄 — 팔뚝이 몸 위로 떠서 몸에 덜 닿는다) 에 가까운 차례로 4개까지 (MoveIt 계획이 느리다)
  std::vector<double> order;
  for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0) {
    if (arm_reaches(tcp, pitch * kPi / 180.0, footprint_z)) order.push_back(pitch);
  }
  std::sort(order.begin(), order.end(), [&](double a, double b) { return std::abs(a - prefer) < std::abs(b - prefer); });
  if (order.size() > 4) order.resize(4);
  if (order.empty()) order = {60.0};  // 기구학으로는 안 닿는다 — 그래도 MoveIt 에 한 번 (모델 차이)
  const double yaw = std::atan2(tcp.y, tcp.x + kArmYawX);
  for (const double pitch : order) {
    srf::msgs::moveit::MoveGroupGoal goal;
    goal.target_pose.header.frame_id = "base_link";
    goal.target_pose.pose.position = tcp;
    goal.target_pose.pose.orientation = srf::tfmath::from_rpy(0.0, pitch * kPi / 180.0, yaw);
    goal.cartesian = false;
    goal.grip = grip;
    goal.speed = speed;
    if (arm(handle, generation, goal, error)) return true;
    if (!alive(handle, generation)) return false;
  }
  char at[64];
  std::snprintf(at, sizeof(at), "(%.2f, %.2f, %.2f)", tcp.x, tcp.y, tcp.z);
  error = std::string("팔이 ") + at + " 에 못 간다: " + error;
  return false;
}

double MissionManager::turn_room(double* angle_out) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_ || scan_->angle_increment == 0.0) return 10.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    const double angle = std::atan2(std::sin(scan_->angle_min + static_cast<double>(i) * scan_->angle_increment),
                                    std::cos(scan_->angle_min + static_cast<double>(i) * scan_->angle_increment));
    const double r = scan_->ranges[i];
    if (std::abs(angle) > 0.7 && std::isfinite(r) && r > scan_->range_min && r < best) {  // 앞 (±40°, 집을 물체) 은 뺀다
      best = r;
      if (angle_out) *angle_out = angle;
    }
  }
  return best;
}

double MissionManager::side_room(bool left) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_ || scan_->angle_increment == 0.0) return 0.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_->ranges.size(); ++i) {
    double angle = scan_->angle_min + static_cast<double>(i) * scan_->angle_increment;
    angle = std::atan2(std::sin(angle), std::cos(angle)) * (left ? 1.0 : -1.0);
    const double r = scan_->ranges[i];
    if (angle >= kPi / 3.0 && angle <= 2.0 * kPi / 3.0 && std::isfinite(r) && r > scan_->range_min) best = std::min(best, r);
  }
  return best;
}

void MissionManager::sim_sleep(double seconds) {
  const double until = now() + seconds;  // 로봇 시간 (시뮬레이터 30배속이면 벽시계로는 1/30)
  while (now() < until) std::this_thread::sleep_for(std::chrono::milliseconds(2));
}

void MissionManager::base(double vx, double wz) {
  srf::msgs::Twist twist;
  twist.linear.x = vx;
  twist.angular.z = wz;
  publish<srf::msgs::Twist>("cmd_vel_recycle", twist, srf::QOS_COMMAND);
}

void MissionManager::set_watch(bool on) {
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_watch", srf::msgs::SetBoolRequest{on});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 검출 %s 실패: %s", on ? "켜기" : "끄기", e.what());  // 카메라 없는 실행 (enable_camera=false)
  }
}

void MissionManager::set_phase(const std::string& phase, const std::string& target) {
  if (phase == phase_ && target == phase_target_) return;
  logger().info("MissionManager: [상태] %s%s%s → %s%s%s", phase_.empty() ? "-" : phase_.c_str(), phase_target_.empty() ? "" : " ", phase_target_.c_str(),
                phase.empty() ? "-" : phase.c_str(), target.empty() ? "" : " ", target.c_str());
  phase_ = phase;
  phase_target_ = target;
  static const std::map<std::string, std::string> kSound{{"탐색", "mission_search"}, {"대상", "mission_target"}, {"lockon", "mission_lockon"},
                                                         {"집기", "mission_pick"}, {"넣기", "mission_deliver"}, {"귀환", "mission_home"}};
  if (const auto it = kSound.find(phase); it != kSound.end()) beep(it->second);
}

void MissionManager::beep(const std::string& sound) {
  logger().info("MissionManager: [소리] %s", sound.c_str());
  publish<srf::msgs::String>("buzzer/play", srf::msgs::String{sound});
}

void MissionManager::publish_status(const std::string& state, const std::string& command, const std::string& detail) {
  srf::Json out = srf::Json::object();
  out["state"] = state;
  out["command"] = command;
  out["detail"] = detail;
  out["phase"] = phase_;
  out["target"] = phase_target_;
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

}  // namespace srf_recycling_ws
