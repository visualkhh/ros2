#include "mission_manager.hpp"
#include "nodes/model_config.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <deque>
#include <stdexcept>
#include <thread>

#include "srf/qos.hpp"

#include "srf/tf/math.hpp"
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf/util/base64.hpp"
#include "srf/util/env.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"
#include "../detect/object_marks.hpp"

#ifndef SRF_RECYCLING_WS_CALIBRATION_DIR
#define SRF_RECYCLING_WS_CALIBRATION_DIR "artifacts/configs"
#endif
#ifndef SRF_RECYCLING_WS_POLICY_DIR
#define SRF_RECYCLING_WS_POLICY_DIR "artifacts/configs/policy/mission"
#endif

namespace srf_recycling_ws {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  // "중지하고 처음위치로" · "처음위치로" · "원위치" · "복귀" → 하던 것을 멈추고 출발 자리로
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류는 나누지 않는다: 보이는 것을 다 집어 종류대로 회수통에 넣는다
  if (has("트래킹") || has("tracking")) return "track";  // 단계 버튼: 매니퓰레이터 오브젝트 tracking
  if (has("치우") || has("clear")) return "clear";        // 단계 버튼: 앞 막은 것 치우기
  if ((has("형태") || has("shape")) && (has("스캔") || has("scan"))) return "shape_scan";  // 팔로 훑어 형태를 모은다
  if (has("형태") || has("shape")) return "shape_detect";  // 깊이만으로 3D 마킹 ("감지" 보다 먼저)
  if (has("감지") || has("detect")) return "detect";      // 검출 켜기 (중지할 때까지)
  if (has("기억") || has("remember")) return "remember";  // 지금 자리를 "here" 로 기억
  if (has("분리수거") || has("recycle")) return "recycle";
  return std::nullopt;
}

namespace {
// goal 글 → 스킬 이름: JSON {"skill": 이름, …인자} (args 에 담는다) 또는 명령 문장 (parse_command). 모르면 ""
std::string skill_of(const std::string& text, srf::Json& args) {
  if (const auto json = text.rfind('{', 0) == 0 ? srf::Json::parse(text) : std::nullopt; json && json->is_object()) {
    args = *json;
    return args["skill"].as_string();
  }
  return parse_command(text).value_or("");
}
}  // namespace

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
// 판단 문턱 · 시간 · 속도 · 거리 · 기능 켜고 끄기는 정책 파일 (pol_, artifacts/configs/policy/mission/) — 여기는 로봇 사양만
// 손목 카메라 화면 세로 가운데에 r (base_link) 앞 바닥 물체가 오는 고개 (joint4, 보는 자세 joint2·3) — 시뮬 눈 검출 1,800 장의 가운데값 (2026-12-07)
double head_tilt_for(double r, const Table& k) {  // k = 정책 head.tilt_table [[거리, joint4], …] (거리 오름차순)
  if (k.empty()) return 0.9;
  if (r <= k.front()[0]) return k.front()[1];
  for (std::size_t i = 1; i < k.size(); ++i)
    if (r <= k[i][0]) return k[i - 1][1] + (k[i][1] - k[i - 1][1]) * (r - k[i - 1][0]) / (k[i][0] - k[i - 1][0]);
  return k.back()[1];
}
// joint1 = 0 이 보는 쪽 (base_link yaw) — URDF joint1 origin rpy yaw. 0 = 앞 (뒤 ±18° 는 못 간다). 2026-12-10 사용자: 뒤 영점에서 되돌림
constexpr double kJoint1Zero = 0.0;
// base_link 에서 본 방향 yaw → 그쪽을 보는 joint1 값
double joint1_of(double yaw) { return std::atan2(std::sin(yaw - kJoint1Zero), std::cos(yaw - kJoint1Zero)); }

template <class M>  // MapMarker · MapZone
std::string prop(const M& m, const std::string& key) {
  for (const auto& kv : m.properties) {
    if (kv.key == key) return kv.value;
  }
  return {};
}

}  // namespace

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

std::array<srf::msgs::Point, 2> arm_camera_tcp(const std::array<double, 4>& q, const srf::msgs::Point& cam, double footprint_z) {
  // URDF (turtlebot3_manipulation.urdf): joint2 는 base_link (-0.080, 0, 0.1775 + footprint_z), 위팔 (0.024, 0.128) · 아래팔 0.124 · 손끝 link5 에서 0.126
  const auto ry = [](double x, double z, double t) { return std::array<double, 2>{x * std::cos(t) + z * std::sin(t), -x * std::sin(t) + z * std::cos(t)}; };
  const auto e = ry(0.024, 0.128, q[1]), f = ry(0.124, 0.0, q[1] + q[2]);
  const double p = q[1] + q[2] + q[3], r5 = e[0] + f[0], z5 = 0.1775 + footprint_z + e[1] + f[1];
  const auto place = [&](const srf::msgs::Point& v) {  // link5 에서 본 v → base_link
    const auto a = ry(v.x, v.z, p);
    const double r = r5 + a[0];
    const double yaw = q[0] + kJoint1Zero;
    return srf::msgs::Point{-kArmYawX + r * std::cos(yaw) - v.y * std::sin(yaw), r * std::sin(yaw) + v.y * std::cos(yaw), z5 + a[1]};
  };
  return {place(cam), place(srf::msgs::Point{0.126, 0.0, 0.0})};
}

std::optional<std::array<double, 4>> aim_joints(const srf::msgs::Point& at, const srf::msgs::Point& cam, double footprint_z, double standoff, double pitch_deg, double j1_min,
                                               double j1_max, bool camera_first) {
  // 그리퍼 축 (손목 → 손끝) 이 at 을 지나게 (자석처럼 그리퍼가 물체를 바라본다), 손끝은 at 에서 standoff 쯤 (더 가깝지는 않게),
  //   손목은 pitch_deg 쪽으로 내려다보고, at 이 카메라 화면 안 (광축에서 0.35 rad 안 — 세로 반화각 ~0.37) 에 든다.
  //   (카메라 → + 선을 맞추던 앞 판은 카메라가 그리퍼 위 6 cm · 옆 3 cm 라 먼 물체에 손목을 -23° 로 들고 joint1 을 옆으로 틀었다 — 실기 2026-12-09)
  const double down = 0.5235987756;  // 카메라는 그리퍼보다 30° 숙여 달렸다 (URDF camera_joint)
  const srf::msgs::Point ahead{cam.x + std::cos(down), cam.y, cam.z - std::sin(down)};
  const auto dir = [](const srf::msgs::Point& a, const srf::msgs::Point& b) {
    const double x = b.x - a.x, y = b.y - a.y, z = b.z - a.z, l = std::sqrt(x * x + y * y + z * z);
    return std::array<double, 4>{x / l, y / l, z / l, l};
  };
  // 멀면 (그리퍼 축 위에 두면 카메라가 30° 숙여 있어 화면 위로 나간다) 카메라 광축을 물체에 — camera_mode
  bool camera_mode = false;
  const auto score = [&](const std::array<double, 4>& q, double& angle) {
    const auto [c, t] = arm_camera_tcp(q, cam, footprint_z);
    const auto w = arm_camera_tcp(q, srf::msgs::Point{0.0, 0.0, 0.0}, footprint_z)[0];  // 손목 (link5)
    const auto look = arm_camera_tcp(q, ahead, footprint_z)[0];
    const auto g = dir(w, t), o = dir(t, at), v = dir(c, look), s = dir(c, at);
    const double seen = std::acos(std::clamp(v[0] * s[0] + v[1] * s[1] + v[2] * s[2], -1.0, 1.0));
    angle = camera_mode ? seen : std::acos(std::clamp(g[0] * o[0] + g[1] * o[1] + g[2] * o[2], -1.0, 1.0));
    if (o[3] < 0.8 * standoff || seen > 0.35 || t.z < footprint_z + 0.03 || c.z < footprint_z + 0.05) return 1e9;
    return 10.0 * angle + std::abs(q[1] + q[2] + q[3] - pitch_deg * kPi / 180.0) + 0.5 * (o[3] - standoff);
  };
  // 그리퍼 축은 joint1 을 지나는 팔 평면에 있다 — joint1 은 물체 쪽 (카메라는 옆 3 cm 라 camera_mode 에서는 조금 더 튼다)
  const double yaw = joint1_of(std::atan2(at.y, at.x + kArmYawX));
  std::array<double, 4> best{};
  double best_cost = 1e9, angle = 0.0;
  for (const bool mode : {camera_first, !camera_first}) {
    camera_mode = mode;
    for (double j1 = std::max(j1_min, yaw - (mode ? 0.1 : 0.0)); j1 <= std::min(j1_max, yaw + (mode ? 0.1 : 0.0)) + 1e-9; j1 += 0.01)
      for (double j2 = -1.0; j2 <= 1.0 + 1e-9; j2 += 0.05)
        for (double j3 = -0.9; j3 <= 0.3 + 1e-9; j3 += 0.05)
          for (double j4 = -1.7; j4 <= 2.0 + 1e-9; j4 += 0.02) {
            const std::array<double, 4> q{j1, j2, j3, j4};
            const double cost = score(q, angle);
            if (angle < 0.05 && cost < best_cost) best = q, best_cost = cost;
          }
    if (best_cost < 1e9) break;
  }
  if (best_cost >= 1e9) return std::nullopt;
  const auto coarse = best;
  for (double d4 = -0.02; d4 <= 0.02 + 1e-9; d4 += 0.001) {
    const std::array<double, 4> q{coarse[0], coarse[1], coarse[2], coarse[3] + d4};
    const double cost = score(q, angle);
    if (cost < best_cost) best = q, best_cost = cost;
  }
  (void)score(best, angle);
  if (angle > 0.02) return std::nullopt;  // 1° 넘게 빗나간다
  return best;
}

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
    if (o["track"].is_object()) s.track_id = o["track"]["id"].as_int(-1);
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

MissionManager::MissionManager(srf::Context& context, std::string aim_offset, detector::CameraModel camera)
    : Node(context, "mission_manager"), camera_(camera), aim_offset_file_(std::move(aim_offset)) {
  register_recycle_action_codec();
  publish_status("idle", "", "");
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  through_ = std::make_unique<ThroughClient>(context, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION);
  move_ = std::make_unique<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION);
  vla_ = std::make_unique<VlaClient>(context, "vla_pick");
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
  }, srf::QOS_LATCHED);
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
  }, srf::QOS_SENSOR_DATA);
  // 손목 RealSense (object_detector 와 같은 토픽 — engine 기본값): 치우기 전 depth 로 크기를 잰다
  color_subscription_ = subscribe<srf::msgs::Image>("camera/color/image_raw", [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
  });
  depth_subscription_ = subscribe<srf::msgs::Image>("camera/depth/image_rect_raw", [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depth_ = m;
  });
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
    joints_at_ = std::chrono::steady_clock::now();
    grip_current_ = current;
  });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  tracks_subscription_ = subscribe<srf::msgs::String>("object_detector/tracks", [this](const srf::msgs::String& m) {
    auto json = srf::Json::parse(m.data);
    if (!json || !json->is_array()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    tracks_ = std::move(*json);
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
    seen_stamp_ = (*json)["stamp"].as_double();
    ++seen_seq_;
  });
  {
    std::string why;
    poses_ = load_arm_poses(why);
    actions_ = load_arm_actions(why);
    if (!why.empty()) logger().warn("MissionManager: [자세] %s", why.c_str());
  }
  server_ = std::make_unique<Server>(
      context, "recycle", [this](Handle& handle) { return run(handle); },
      [this](const srf::msgs::String& goal) {
        // 같은 자원 (팔 · 바퀴 · 그리퍼) 을 쓰는 스킬이 돌면 거부 — 이유는 skills/status 의 rejected.
        //   "처음위치로" 는 하던 것을 멈추게 하고 받는다 (run 이 generation 을 올린다). 모르는 명령은 run 이 실패로 알린다
        srf::Json args;
        const std::string name = skill_of(goal.data, args);
        if (!find_skill(name) || name == "home") return true;
        const auto why = skills_.check(name);
        if (why.empty()) return true;
        logger().warn("MissionManager: [스킬] %s 거부: %s", find_skill(name)->title.c_str(), why.c_str());
        skills_.reject(name, why, now());
        publish_skills();
        return false;
      },
      5);  // 감지 · 주행 트래킹 (카메라만) 은 팔 · 바퀴 스킬과 같이 돈다 + 켜질 때 수납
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
    if (active_.load() == 0 && !skills_.running("detect") && !skills_.running("shape_detect") && !skills_.running("drive_track") && !skills_.running("grip_check")) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    ++generation_;  // 스킬 전부 (모두 중지)
    detect_stop_ = true;
    shape_detect_stop_ = true;
    drive_track_stop_ = true;
    grip_check_stop_ = true;
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  // 스킬 하나 중지: {"skill": 이름} (또는 이름만)
  create_service<srf::msgs::String, srf::msgs::String>("skills/stop", [this](const srf::msgs::String& request) {
    const auto json = srf::Json::parse(request.data);
    const std::string name = json && json->is_object() ? (*json)["skill"].as_string() : request.data;
    srf::Json out = srf::Json::object();
    const Skill* skill = find_skill(name);
    out["ok"] = skill && skills_.running(name);
    if (!skill) {
      out["message"] = "모르는 스킬: " + name;
    } else if (!out["ok"].as_bool()) {
      out["message"] = skill->title + ": 사용중이 아니다";
    } else {
      // shortcut: 팔 · 바퀴 스킬은 모두 팔을 써서 한 번에 하나뿐 — generation 하나로 멈춘다. 자원이 안 겹치는 구동 스킬이 같이 돌게 되면 스킬마다 generation 으로
      if (name == "detect") detect_stop_ = true;
      else if (name == "shape_detect") shape_detect_stop_ = true;
      else if (name == "drive_track") drive_track_stop_ = true;
      else if (name == "grip_check") grip_check_stop_ = true;
      else ++generation_;
      out["message"] = "중지: " + skill->title;
    }
    return srf::msgs::String{out.dump()};
  });
  skills_timer_ = create_timer(1.0, [this] { publish_skills(); });
  // 켜질 때 · OpenCR 가 다시 켜질 때 (joint_states 가 5 s 넘게 끊겼다 다시 온다) 팔을 수납 — 자세 스킬 stow, 실패하면 3 s 뒤 다시 (5번)
  boot_ = std::thread([this] {
    bool need = true;
    while (!closing_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      std::chrono::steady_clock::time_point at;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        at = joints_at_;
      }
      if (at == std::chrono::steady_clock::time_point{}) continue;  // 관절 값이 아직 안 왔다
      const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - at).count();
      // 5 s: 시뮬 10배속 · 무거울 때 2~3 s 끊김이 있었다 (OpenCR 다시 켜짐은 그보다 길다). shortcut: 끊긴 시간만 본다 — OpenCR 이 켜짐을 알리면 그것으로
      if (age > 5.0) {
        if (!need) logger().warn("MissionManager: [자세] joint_states 가 %.0f s 끊겼다 (OpenCR 꺼짐?) — 다시 오면 수납한다", age);
        need = true;
        continue;
      }
      if (!need) continue;
      need = false;
      if (!skills_.holder("팔").empty()) continue;  // 다른 스킬이 팔을 쓰는 중 — 그 스킬에 맡긴다
      for (int k = 1; k <= 5 && !closing_; ++k) {
        Handle handle("boot_stow", srf::msgs::String{R"({"skill":"pose","name":"stow"})"}, {});
        const auto r = srf::Json::parse(run(handle).data).value_or(srf::Json::object());
        if (r["ok"].as_bool()) {
          logger().info("MissionManager: 켜짐 → 팔 수납 (%d번째)", k);
          break;
        }
        logger().warn("MissionManager: 켜짐 → 팔 수납 실패 (%d/5): %s", k, r["error"].as_string().c_str());
        if (r["state"].as_string() == "rejected") break;  // 다른 스킬이 팔을 쓴다 — 그 스킬에 맡긴다
        for (int w = 0; w < 30 && !closing_; ++w) std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
    }
  });
  logger().info("MissionManager: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

MissionManager::~MissionManager() {
  closing_ = true;
  ++generation_;  // 수납 중이면 멈춘다
  if (boot_.joinable()) boot_.join();
}

bool MissionManager::arm_pose(Handle& handle, int generation, const std::array<double, 4>& q, const std::string& preset, std::string& error) {
  srf::msgs::moveit::MoveGroupGoal goal;
  if (preset.empty()) {
    goal.joint_goal = {q[0], q[1], q[2], q[3]};
  } else {  // 자세 이름 (poses_) — 그리퍼도 그 자세대로 (open · close, 없으면 그대로)
    // 들고 가는 중에는 주행 자세 (그리퍼 열림) 대신 들고 가는 자세 (carry: 고개 조금 들고 그리퍼 닫음) — 쥔 것을 떨구지 않게 (사용자 2026-12-11)
    const ArmPose* p = find_pose(poses_, preset == "cruise" && carrying_ && find_pose(poses_, "carry") ? std::string("carry") : preset);
    if (!p) return error = pose_missing(poses_, preset), false;
    goal.joint_goal = {p->joints[0], p->joints[1], p->joints[2], p->joints[3]};
    if (p->grip == "open") goal.grip = pol_.pick.grip_open;
    else if (p->grip == "close") goal.grip = pol_.pick.grip_closed;
  }
  goal.speed = pol_.pick.arm_fast;
  goal.cartesian = false;
  // 수납 · 주행 자세도 바로 간다 — 중간에 팔을 하늘로 뻗던 단계는 뺐다 (사용자 2026-12-11: 그리퍼 조립을 바로잡아 걸림이 없어졌다)
  return arm(handle, generation, goal, error);
}

srf::msgs::String MissionManager::run(Handle& handle) {
  const std::string text = handle.goal().data;
  srf::Json args;
  const std::string name = skill_of(text, args);
  const Skill* skill = find_skill(name);
  srf::Json result = srf::Json::object();
  result["command"] = name;
  result["ok"] = false;
  if (!skill) {
    result["state"] = "failed";
    result["error"] = "모르는 명령: \"" + text + "\" (분리수거해 · 트래킹 · 치우기 · 감지 · 중지하고 처음위치로 · {\"skill\": 이름}, 중지는 recycle/stop)";
    if (skills_.holder("팔").empty()) publish_status("failed", "", result["error"].as_string());
    return srf::msgs::String{result.dump()};
  }
  if (name == "detect") return detect(handle);
  if (name == "shape_detect") return shape_detect(handle);
  if (name == "grip_check") return grip_check(handle);  // 감지처럼 generation 밖 — 다른 스킬과 같이 돈다
  if (name == "drive_track") return drive_track(handle, args);  // 감지처럼 generation 밖 — run_skill 은 시작마다 generation 을 올려 같이 도는 goto 가 이것을 멈췄을 것이다
  if (name == "remember") return remember(args);  // 팔 · 바퀴를 안 쓴다 — run_skill (generation 을 올려 도는 스킬을 멈춘다) 을 거치지 않는다
  if (name == "home") {  // 처음 위치로: 하던 것을 멈추게 하고 (팔 · 바퀴가 풀릴 때까지 10 s) 받는다
    ++generation_;
    for (int k = 0; k < 100 && !skills_.check(name).empty(); ++k) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (const auto why = skills_.start(name, now()); !why.empty()) {
    logger().warn("MissionManager: [스킬] %s 거부: %s", skill->title.c_str(), why.c_str());
    skills_.reject(name, why, now());
    publish_skills();
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] %s 시작", skill->title.c_str());
  publish_skills();
  srf::msgs::String out;
  try {
    out = run_skill(handle, name, text, args);
  } catch (const std::exception& e) {  // 자세 없음 · 그 밖 — 상태판이 사용중으로 남지 않게
    set_phase("");
    publish_status("failed", name, e.what());
    result["state"] = "failed";
    result["error"] = std::string(e.what());
    out = srf::msgs::String{result.dump()};
  }
  result = srf::Json::parse(out.data).value_or(result);
  const std::string state = result["state"].as_string();
  const std::string korean = state == "done" ? "완료" : state == "stopped" ? "중지" : "실패";
  const double took = skills_.finish(name, korean, result, now());
  const std::string why = result[state == "done" ? "detail" : "error"].as_string();
  logger().info("MissionManager: [스킬] %s 시작 → %s (%.1f s)%s%s", skill->title.c_str(), korean.c_str(), took, why.empty() ? "" : " — ", why.c_str());
  publish_skills();
  return out;
}

srf::msgs::String MissionManager::detect(Handle& handle) {
  srf::Json result = srf::Json::object();
  result["command"] = "detect";
  if (const auto why = skills_.start("detect", now()); !why.empty()) {
    skills_.reject("detect", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] 감지 시작");
  detect_stop_ = false;
  set_watch(true);
  skills_.detail("detect", "검출 켜짐 (object_detector/set_watch)");
  publish_skills();
  // 결과 (1 s 마다): 확정 트랙 (확정 · 유지 — 후보 · 기억 마커는 빼고). 트랙 관리는 object_detector (object_marks)
  for (int tick = 0; !detect_stop_ && !handle.is_cancel_requested() && !closing_; ++tick) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (tick % 10) continue;
    srf::Json tracks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracks = tracks_;
    }
    srf::Json out = srf::Json::object(), list = srf::Json::array();
    int tentative = 0;
    for (const auto& t : tracks.as_array()) {
      const auto state = t["state"].as_string();
      if (state == "tentative") ++tentative;
      if (state == "confirmed" || state == "coasting") list.push(t);
    }
    out["count"] = static_cast<std::int64_t>(list.as_array().size());
    out["tentative"] = static_cast<std::int64_t>(tentative);
    out["tracks"] = std::move(list);
    skills_.detail("detect", "확정 트랙 " + std::to_string(out["count"].as_int()) + " 개 · 후보 " + std::to_string(tentative) + " 개");
    skills_.result("detect", std::move(out));
  }
  result["ok"] = true;
  result["state"] = "stopped";
  result["detail"] = "감지: 중지";
  const double took = skills_.finish("detect", "중지", result, now());
  if (!skills_.camera_busy("detect")) set_watch(false);  // 트래킹 · 분리수거가 쓰는 중이면 켜 둔다
  logger().info("MissionManager: [스킬] 감지 시작 → 중지 (%.1f s)", took);
  publish_skills();
  return srf::msgs::String{result.dump()};
}

srf::msgs::String MissionManager::shape_detect(Handle& handle) {
  srf::Json result = srf::Json::object();
  result["command"] = "shape_detect";
  if (const auto why = skills_.start("shape_detect", now()); !why.empty()) {
    skills_.reject("shape_detect", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] 형태 감지 시작");
  shape_detect_stop_ = false;
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", srf::msgs::SetBoolRequest{true});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 형태 감지 켜기 실패: %s", e.what());  // 카메라 없는 실행 (enable_camera=false)
  }
  skills_.detail("shape_detect", "깊이로 3D 마킹 켜짐 (object_detector/set_shape_watch)");
  publish_skills();
  while (!shape_detect_stop_ && !handle.is_cancel_requested() && !closing_) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", srf::msgs::SetBoolRequest{false});
  } catch (const std::exception&) {
  }
  result["ok"] = true;
  result["state"] = "stopped";
  result["detail"] = "형태 감지: 중지";
  const double took = skills_.finish("shape_detect", "중지", result, now());
  logger().info("MissionManager: [스킬] 형태 감지 시작 → 중지 (%.1f s)", took);
  publish_skills();
  return srf::msgs::String{result.dump()};
}

srf::msgs::String MissionManager::remember(const srf::Json& args) {
  // 기억 스킬 (끝이 있는 것, 자원 없음): {"skill":"remember", "name", "x"?, "y"?, "yaw"?, "category"?} — x · y 가 없으면 지금 로봇 자리 (map)
  //   {"skill":"remember", "name", "forget": true} 는 지운다. 결과 = 기억 목록 (object_detector 의 기억 마커)
  srf::Json result = srf::Json::object();
  result["command"] = "remember";
  if (const auto why = skills_.start("remember", now()); !why.empty()) {
    skills_.reject("remember", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  publish_skills();
  const std::string name = args["name"].as_string("here");
  const bool forget = args["forget"].as_bool(false);
  std::string error;
  srf::Json request = srf::Json::object();
  request["name"] = name;
  if (!forget) {
    request["category"] = args["category"].as_string("place");
    if (args["x"].is_number() && args["y"].is_number()) {
      request["x"] = args["x"].as_double(), request["y"] = args["y"].as_double(), request["yaw"] = args["yaw"].as_double(0.0);
    } else {
      try {
        const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
        request["x"] = t.translation.x, request["y"] = t.translation.y, request["yaw"] = srf::tfmath::yaw_of(t.rotation);
      } catch (const std::exception& e) {
        error = std::string("지금 자리 (map ← base_link) 를 모른다: ") + e.what();
      }
    }
  }
  if (error.empty()) {
    try {
      const auto reply = call_service<srf::msgs::String, srf::msgs::String>(forget ? "object_detector/forget" : "object_detector/remember", srf::msgs::String{request.dump()});
      const auto json = srf::Json::parse(reply.data).value_or(srf::Json::object());
      result["memory"] = json["memory"];
      if (!json["ok"].as_bool(false)) error = json["error"].as_string("object_detector 가 거부했다");
    } catch (const std::exception& e) {
      error = std::string("object_detector 에 못 물었다: ") + e.what();
    }
  }
  result["name"] = name;
  result["ok"] = error.empty();
  result["state"] = error.empty() ? "done" : "failed";
  result[error.empty() ? "detail" : "error"] = error.empty() ? (forget ? "잊었다: " : "기억했다: ") + name : error;
  const double took = skills_.finish("remember", error.empty() ? "완료" : "실패", result, now());
  logger().info("MissionManager: [스킬] 기억 %s %s → %s (%.1f s)", forget ? "지우기" : "넣기", name.c_str(), error.empty() ? "완료" : error.c_str(), took);
  publish_skills();
  return srf::msgs::String{result.dump()};
}

const std::array<double, 4>& MissionManager::pose(const std::string& name) const {
  if (const ArmPose* p = find_pose(poses_, name)) return p->joints;
  throw std::runtime_error(pose_missing(poses_, name));
}

void MissionManager::publish_skills() {
  auto out = skills_.json(now());
  auto list = srf::Json::array();  // 팔 자세 (viz Manipulator 버튼 · 미션 패널 자세 스킬)
  {
    std::lock_guard<std::mutex> lock(poses_mutex_);
    for (const auto& p : poses_) {
      srf::Json j = srf::Json::object();
      j["name"] = p.name;
      j["title"] = p.title;
      list.push(j);
    }
  }
  out["poses"] = list;
  auto actions = srf::Json::array();  // 팔 행동 (미션 패널 manipulator 행동 버튼)
  {
    std::lock_guard<std::mutex> lock(poses_mutex_);
    for (const auto& a : actions_) {
      srf::Json j = srf::Json::object();
      j["name"] = a.name;
      j["title"] = a.title;
      actions.push(j);
    }
  }
  out["actions"] = actions;
  publish<srf::msgs::String>("skills/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

srf::msgs::String MissionManager::run_skill(Handle& handle, const std::string& command, const std::string& text, const srf::Json& args) {
  srf::Json result = srf::Json::object();
  result["command"] = command;
  const auto finish = [&](const std::string& state, const std::string& detail) {
    set_phase("");
    if (command == "recycle") beep(state == "done" ? "mission_done" : "mission_fail");
    publish_status(state, command, detail);
    result["ok"] = state == "done";
    result["state"] = state;
    result[state == "done" ? "detail" : "error"] = detail;
    return srf::msgs::String{result.dump()};
  };
  const int generation = ++generation_;  // 하던 run 은 이걸 보고 멈춘다
  ++active_;
  struct Leave {
    std::atomic<int>& n;
    ~Leave() { --n; }
  } leave{active_};
  logger().info("MissionManager: 명령 %s (\"%s\")", command.c_str(), text.c_str());
  {
    std::string why;  // 팔 자세: 명령마다 다시 읽는다
    auto poses = load_arm_poses(why);
    auto actions = load_arm_actions(why);
    if (!why.empty()) logger().warn("MissionManager: [자세] %s", why.c_str());
    std::lock_guard<std::mutex> lock(poses_mutex_);
    poses_ = std::move(poses);
    actions_ = std::move(actions);
  }
  if (command != "pose") (void)pose("cruise"), (void)pose("stow"), (void)pose("carry");  // 없으면 움직이기 전에 실패 ("자세 없음: …")
  {
    // 정책: 명령마다 다시 읽는다 — "분리수거해 policy=이름" 이 SRF_MISSION_POLICY (기본 default) 보다 앞. 못 읽으면 코드 기본값으로 계속
    //   "fallback=on|off" 는 그 정책의 pick.vla.fallback 을 덮어쓴다 (viz 분리수거 탭의 "VLA 실패 시")
    const auto arg = [&](const std::string& key) -> std::optional<std::string> {
      if (args.is_object() && args[key].is_string()) return args[key].as_string();  // {"skill":…, "policy":…}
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
    {  // 그리퍼 조준 offset — 다시 학습하지 않고 고치는 값 (없으면 0)
      const auto path = std::filesystem::path(srf::env::get("SRF_RECYCLING_WS_CALIBRATION_DIR", SRF_RECYCLING_WS_CALIBRATION_DIR)) / aim_offset_file_;
      std::ifstream in(path);
      std::stringstream text_in;
      text_in << in.rdbuf();
      const auto json = in ? srf::Json::parse(text_in.str()) : std::nullopt;
      aim_offset_px_ = {json ? (*json)["aim_dx_px"].as_double(0.0) : 0.0, json ? (*json)["aim_dy_px"].as_double(0.0) : 0.0};
      if (!json) logger().warn("MissionManager: [offset] %s 을 못 읽었다 — 0 으로", path.string().c_str());
      else logger().info("MissionManager: [offset] 그리퍼 조준 (%.0f, %.0f) px", aim_offset_px_[0], aim_offset_px_[1]);
    }
    if (const auto fallback = arg("fallback"); fallback && (*fallback == "on" || *fallback == "off")) {
      pol_.pick.vla.fallback = *fallback == "on";
      logger().info("MissionManager: [정책] 명령이 pick.vla.fallback=%s 로 덮어씀", *fallback == "on" ? "true" : "false");
    }
    // 집기 방식 (viz VLA 패널, model.json planner.mode = script|vla|claude, 사용자 2026-12-11) — 정책 위에, 명령 (vla · planner) 아래
    if (const auto m = configured_value("planner", "mode"); m == "script" || m == "vla" || m == "claude") {
      pol_.pick.vla.enabled = m == "vla";
      pol_.pick.planner.mode = m == "claude" ? "claude" : "script";
      logger().info("MissionManager: [정책] model.json 집기 방식 %s → pick.vla.enabled=%s · pick.planner.mode=%s", m.c_str(), pol_.pick.vla.enabled ? "true" : "false",
                    pol_.pick.planner.mode.c_str());
    }
    // "vla": true|false (또는 vla=on|off) — 쥐는 것을 VLA 서버 (pick.vla.url) 에 맡길지. 줍기 스킬 · 분리수거 둘 다 (사용자 2026-12-11)
    const auto vla = args.is_object() && args["vla"].is_bool() ? std::optional<bool>(args["vla"].as_bool()) : std::optional<bool>();
    if (const auto v = vla ? vla : (arg("vla") == "on" ? std::optional<bool>(true) : arg("vla") == "off" ? std::optional<bool>(false) : std::nullopt)) {
      pol_.pick.vla.enabled = *v;
      logger().info("MissionManager: [정책] 명령이 pick.vla.enabled=%s 로 덮어씀", *v ? "true" : "false");
    }
    // "planner": "claude"|"script" (또는 planner=claude) — 스크립트 집기 전에 쥘 곳을 Claude 서버에 물을지 (사용자 2026-12-11)
    if (const auto planner = arg("planner"); planner && (*planner == "claude" || *planner == "script")) {
      pol_.pick.planner.mode = *planner;
      logger().info("MissionManager: [정책] 명령이 pick.planner.mode=%s 로 덮어씀", planner->c_str());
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

  if (command == "pose") {
    const auto e = skill_pose(handle, generation, args["name"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "action") {
    const auto e = skill_action(handle, generation, args["name"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "home") {
    set_watch(false);
    const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) {
      return m.name == "robot_home" ||
             std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "role" && kv.value == "start"; });
    });
    if (home == markers.markers.end()) return finish("failed", "처음 위치 (robot_home) 마커가 없다");
    publish_status("running", command, "처음 위치로");
    const srf::msgs::Pose2D goal{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)};
    const auto d = drive(handle, generation, {goal}, false, error);
    if (d != Drive::Arrived) return ended(d, "처음 위치로");
    std::string ignore;
    (void)arm_pose(handle, generation, {}, "stow", ignore);  // 처음 자리에서는 접어 둔다
    return finish("done", "처음 위치에 왔다");
  }

  // 사용자 2026-12-09: 플랜을 처음부터 다시 짠다 — 단계 버튼으로 하나씩 (skills/track.cpp · skills/clear.cpp)
  if (command == "track") {
    const auto e = skill_track(handle, generation, args["target"].is_number() ? std::to_string(args["target"].as_int()) : args["target"].as_string(), result);
    return finish(e.state, e.detail);
  }
  if (command == "approach") {
    const auto e = skill_approach(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "pick") {
    const auto e = skill_pick(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "place") {
    const auto e = skill_place(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "clear") {
    const auto e = skill_clear(handle, generation);
    return finish(e.state, e.detail);
  }
  if (command == "goto") {
    const auto e = skill_goto(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "shape_scan") {
    const auto e = skill_shape_scan(handle, generation, result);
    return finish(e.state, e.detail);
  }
  if (command == "look_around") {
    const auto e = skill_look_around(handle, generation, result);
    return finish(e.state, e.detail);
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
    interest_.clear();
    ghosts_.clear();
    tries_.clear();
    paused_.clear();
  }
  beep("mission_start");
  set_watch(true);  // 처음부터 켠다 — 가는 길의 물체도 마커가 돼야 길을 막으면 팔로 치운다 (1번까지는 찾아도 안 멈춘다: look=false)
  std::this_thread::sleep_for(std::chrono::duration<double>(pol_.search.first_detect_wait_s));  // shortcut: 첫 검출 (왕복 ~0.6 s) 이 마커를 올릴 시간 — 검출기는 벽시계로 돈다 (배속과 무관)
  publish_status("running", command, "탐색 경로 1번으로");
  if (!arm_pose(handle, generation, {}, "cruise", error)) return finish(alive(handle, generation) ? "failed" : "stopped", "팔을 보는 자세로: " + error);  // 다니는 동안은 높이 보는 자세 (v1 kSearchPose)
  // 탐색 점마다: 가서 (가는 동안도 본다) → 둘러본다. 찾으면 집어 회수통에 넣고 → 그 탐색 점으로 돌아와 다시 둘러본다
  int collected = 0, failed_in_row = 0, pass = 0, detours = 0;  // detours: 잇달아 "가는 길 몸 앞에" 로 미룬 횟수
  bool here = false;  // route[i] 에 와 있다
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
        // 지도에 찍힌 찾는 물체가 있으면 그것부터 cell 경로로 (사용자 2026-12-09) — 다 치우면 가려던 탐색 점으로 다시
        //   처음부터 (사용자 2026-12-10: "처음부터 search 를 가는 플랜은 폐기") — 마커가 없을 때만 탐색 점을 돈다
        if (const auto* m = pick_target(markers_, wanted_, skipped_, at.x, at.y, pol_.search.known_first_m))
          known = Target{m->name, prop(*m, "category"), m->pose.position, srf::tfmath::yaw_of(m->pose.orientation), m->scale};
      } catch (const std::exception&) {
      }
      if (known) {
        set_phase("대상 이동", known->name);
        logger().info("MissionManager: 탐색 %s 가기 전에 찍혀 있는 %s (%.2f, %.2f) 부터 간다", n.c_str(), known->name.c_str(), known->map.x, known->map.y);
        std::lock_guard<std::mutex> lock(mutex_);
        found_ = known;
        d = Drive::Found;
      } else if (!here) {
        set_phase("탐색", "search_" + std::to_string(i + 1));  // 가며 찾는다
        publish_status("running", command, "탐색 중: " + n + "번으로");
        d = drive(handle, generation, {route[i]}, true, error);
      }
    }
    here = true;
    if (d == Drive::Arrived) {
      try {
        const auto p = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
        logger().info("MissionManager: [탐색] %s번 도착 — 로봇 (%.2f, %.2f), 탐색 점 (%.2f, %.2f)", n.c_str(), p.x, p.y, route[i].x, route[i].y);
      } catch (const std::exception&) {
      }
      // 탐색 점에서 둘러보기 (look_around) 는 하지 않는다 (사용자 2026-12-09) — 가는 길에 본다. 도착하면 다음 탐색 점으로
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
          publish_status("running", command, "다 넣었다 → 처음 자리로");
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
  // 탐색 고개 훑기 — 공간 관심 지도 (interest_, map 10 cm 칸, 사용자 2026-12-09):
  //   검출 영상마다 화면 (FOV) 이 바닥에 닿는 칸을 갱신한다 — 찾는 물체가 잡힌 칸은 +dwell_hit, 봤는데 비었으면 -dwell_empty.
  //   훑는 속도는 지금 화면이 덮은 칸 중 가장 큰 점수로: 높으면 (물체가 있던 곳) 오래 보고, 비었던 곳은 빨리 넘어간다
  double sweep_phase = 0.0, view_score = 0.0;
  int dwell_seq = 0;
  auto sweep_last = std::chrono::steady_clock::now();
  // 대상에 가는 동안 (aim) RealSense 로 그 물체를 잡아 계속 본다 (사용자 2026-12-09) — lock on 과 같은 영상 추적:
  //   처음엔 마커 0.35 m 안의 같은 종류, 잡은 뒤엔 직전 화면 자리 (track_px) 의 상자. 0.6 m 안이거나 마커와 15 cm 넘게 다르면 nav 를 멈추고 lock on 으로
  int aim_seq = -1;
  std::optional<std::array<double, 2>> aim_px;
  std::optional<srf::msgs::Point> aim_seen;
  if (aim) seen_at_.reset();
  while (true) {
    if (!alive(handle, generation)) {
      (void)nav->cancel();
      return Drive::Stopped;
    }
    // 고개 (사용자 2026-12-08): 대상에 가는 동안은 그 마커 쪽을 보고, 탐색 중에는 멀리 (수평) ~ 발밑 (1.0 rad 아래) 을 8 s 에 한 번 천천히 훑는다
    //   (보는 자세 그대로면 수평만 봐서 몸 앞 바닥의 물품을 못 봤다)
    if (look || aim) {
      std::array<double, 4> q{0.0, pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
      if (aim) {
        try {
          const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (seen_seq_ != aim_seq) {
              aim_seq = seen_seq_;
              const srf::msgs::Point ref = aim_seen ? *aim_seen : *aim;
              const auto off = [&](const SeenObject& o) {
                const auto w = srf::tfmath::apply(tf, o.base);
                return std::hypot(w.x - ref.x, w.y - ref.y);
              };
              const SeenObject* best = nullptr;
              for (const auto& o : seen_) {
                if (aim_category_.empty() ? !wanted_.count(o.category) : o.category != aim_category_) continue;
                if (aim_px ? std::hypot(o.cx - (*aim_px)[0], o.cy - (*aim_px)[1]) > pol_.lockon.track_px : off(o) > 0.35) continue;
                if (!best || off(o) < off(*best)) best = &o;
              }
              if (best) aim_px = std::array<double, 2>{best->cx, best->cy}, aim_seen = srf::tfmath::apply(tf, best->base);
            }
          }
          const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf), aim_seen ? *aim_seen : *aim);
          if (pol_.head.aim_marker_while_driving && std::hypot(e.x, e.y) < pol_.head.aim_range_m) {
            q[0] = std::clamp(joint1_of(std::atan2(e.y, e.x + kArmYawX)), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad);
            q[3] = std::clamp(head_tilt_for(std::hypot(e.x, e.y), pol_.head.tilt_table), pol_.head.tilt_min, pol_.head.tilt_max);
          }
          if (aim_seen) {
            const bool close = std::hypot(e.x, e.y) < pol_.approach.standoff_m + pol_.approach.close_margin_m;
            const bool moved = std::hypot(aim_seen->x - aim->x, aim_seen->y - aim->y) > 0.15;
            if (close || moved) {
              (void)nav->cancel();
              seen_at_ = *aim_seen;
              show_target(seen_at_, aim_category_);
              logger().info("MissionManager: [접근] 눈으로 본 물체 (%.2f, %.2f) %.2f m — %s", aim_seen->x, aim_seen->y, std::hypot(e.x, e.y),
                            close ? "가깝다 → nav 를 멈추고 lock on 으로" : "마커와 15 cm 넘게 다르다 → 그 자리로 다시");
              return Drive::Arrived;
            }
          }
        } catch (const std::exception&) {
        }
      } else {
        const auto now_s = std::chrono::steady_clock::now();
        const double dt = std::chrono::duration<double>(now_s - sweep_last).count();
        sweep_last = now_s;
        bool fresh = false;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if (seen_seq_ != dwell_seq) dwell_seq = seen_seq_, fresh = true;
        }
        if (fresh) view_score = update_interest();
        // 점수 0 = 보통 속도, + 면 1/(1+gain·점수) 로 느리게 (머문다), - 면 최대 2 배 빠르게
        const double speed = view_score >= 0.0 ? 1.0 / (1.0 + pol_.head.dwell_gain * view_score) : std::min(2.0, 1.0 - 0.5 * pol_.head.dwell_gain * view_score);
        sweep_phase += 2.0 * kPi * dt / std::max(pol_.head.search_sweep_period_s, 0.1) * speed;
        q[3] = !pol_.head.search_tilt_sweep ? pose("cruise")[3] : 0.5 * (pol_.head.search_tilt_low + pol_.head.search_tilt_high) - 0.5 * (pol_.head.search_tilt_high - pol_.head.search_tilt_low) * std::cos(sweep_phase);  // 0.7 (수평) → 1.7 (발밑) → 0.7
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
    if (now() - stall_since > pol_.drive.stall_s && !stall_swept) {  // 들고 가는 중에도 쓴다 (사용자 2026-12-09: 길 막은 박스는 기본으로 밀친다)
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
        // 팔로 쓸지 않는다 (사용자 2026-12-11) — 물러나 자리를 내면 costmap 장애물 층으로 길이 그것을 돌아간다
        logger().warn("MissionManager: [주행] 마커 없는 것이 앞 %.2f m 를 막고 섰다 → 물러나 돌아갈 길을 낸다", f->x);
        back_out(handle, generation, pol_.drive.wall_backoff_m);
        stall_since = now();
        continue;
      } else {
        // 라이다에 안 걸리는 낮은 것 (쓰러진 박스 3~5 cm — seed 14~19) 에 몸이 걸려 섰다 → 물러나 손목 카메라로 앞 바닥을 보게 한다
        //   (검출기가 마커를 찍으면 길이 그것을 돌아간다)
        logger().warn("MissionManager: [주행] 라이다에 안 걸리는 낮은 것에 걸려 섰다 → 20 cm 물러나 앞을 본다");
        back_out(handle, generation, pol_.drive.low_obstacle_backoff_m);
        std::string ignore;
        (void)arm_pose(handle, generation, {}, "cruise", ignore);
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
      // 탐색 길에 찾는 것이 보였다 → 탐색 경로를 멈추고 그 물체로 (collect: 설 자리로 cell 경로 → lock on → 집기 → 회수통 → 이 탐색 점으로 다시)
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
    // 그냥 가는 길 (탐색 1번 첫 길 · 처음 자리로: look·aim 둘 다 없음) 은 물품을 집으러 서지 않는다 — 박스만 치운다 (사용자 2026-12-09)
    const bool transit = !look && aim == nullptr;
    if (!near_goal && !carrying_ && !transit) {
      try {
        const auto base_from_map = srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform);
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& m : markers_.markers) {
          const auto category = prop(m, "category");
          if (m.kind != "dynamic" || category == "obstacle" || !wanted_.count(category)) continue;
          // 넘긴 것 (lock on 에서 눈에 안 보였다) 은 길을 막은 것으로 안 본다 — 실기 (2026-12-08): 몸 앞 0.22 m 에 넘긴 pet 마커가 붙어 있어
          //   다른 대상으로 돌다 서고 다시 돌기를 되풀이했다 (사용자: "회전을 왜 자꾸 하냐")
          if (skipped_.count(m.name)) continue;
          // 지금 일부러 그 물체 앞으로 가는 중이면 (aim) 그 마커는 막은 것이 아니다 — 실기 (2026-12-10): 마커는 몸 앞 0.3 m, 눈 (depth) 은 0.9 m 로 재
          //   lock on 이 "멀다 → cell 경로" 를 내면 여기서 바로 Found 로 서서 4번 제자리였다
          if (aim && std::hypot(m.pose.position.x - aim->x, m.pose.position.y - aim->y) < pol_.drive.aim_self_m) continue;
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
    // 가는 길을 막은 박스 · 사람은 팔로 치우지 않는다 — costmap 장애물 층으로 길이 돌아간다 (사용자 2026-12-11. 치우기 스킬은 그대로 남는다)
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
  back.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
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
  // 지도 어디든 찍힌 찾는 물체 (known_first_m 안) 가 있으면 탐색 길을 멈추고 그리로 (사용자 2026-12-09)
  const auto* m = pick_target(markers_, wanted_, skipped_, at.x, at.y, std::max(pol_.search.see_range_m, pol_.search.known_first_m));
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
  // 집은 자리 (map) 의 트랙 (object_detector/tracks) 으로 본다: 집은 뒤에 다시 보였으면 (검출 · depth 덩어리 — 검출이 깜빡여도) 아직 있다.
  //   그 자리 트랙이 지워졌거나 (depth 로 빈 바닥) floor_check_s 동안 다시 안 보이면 없다 (쥐었다). 예전: 새 영상 두 장에 검출이 없으면 없다 — 깜빡임에 속았다
  //   물품 트랙은 종류가 섞일 수 있어 (object_marks: 캔 · 페트 헛갈림) 물품이면 다 본다
  const bool item = category != "obstacle" && category != "bin";
  const double from = now();
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(pol_.pick.floor_check_s));
  while (std::chrono::steady_clock::now() < give_up) {
    srf::Json tracks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracks = tracks_;
    }
    bool listed = false;
    for (const auto& t : tracks.as_array()) {
      const auto kind = t["category"].as_string();
      const auto& at = t["at"].as_array();
      if (t["state"].as_string() == "memory" || at.size() < 2) continue;
      if (item ? (kind == "obstacle" || kind == "bin") : kind != category) continue;
      if (std::hypot(at[0].as_double() - spot.x, at[1].as_double() - spot.y) >= pol_.pick.floor_match_m) continue;
      listed = true;
      if (t["last_seen"].as_double() > from) return true;
    }
    if (!listed) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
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
  set_phase("대상 이동", t.name);  // 마커로 고른 것 — 마커 자리로 cell 경로 (눈에 안 보여도 실패가 아니다)
  aim_category_ = t.category;
  show_target(t.map, t.name);
  struct ClearAim {
    MissionManager& self;
    ~ClearAim() {
      self.aim_category_.clear();
      self.show_target(std::nullopt);
    }
  } clear_aim{*this};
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
  {
    std::lock_guard<std::mutex> lock(mutex_);
    held_category_ = category;
  }
  set_phase("picked", t.name);
  publish_status("running", "recycle", t.name + " 를 쥐었다 → " + category + " 회수통으로");
  const auto put = [&]() { return deliver(handle, generation, category, error); };
  bool ok = put();
  // 통 앞까지 와서 못 넣었다 (칸에 비스듬히 들어가 칸막이에 걸려 통 앞면까지 못 붙었다 · seed 5) → 물러나 한 번 더
  if (!ok && alive(handle, generation) && error.find("떨어뜨렸다") == std::string::npos) {
    logger().warn("MissionManager: [넣기] %s 못 넣었다 (%s) → 30 cm 물러나 한 번 더", t.name.c_str(), error.c_str());
    error.clear();
    back_out(handle, generation, 0.30);
    ok = put();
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

std::optional<std::array<double, 4>> align_push_arc(double px, double py, double axis, double length, double arm_x, double off_limit, double over) {
  const double bearing = std::atan2(py, px + arm_x);
  const double rel = std::remainder(axis - bearing, kPi);  // 긴 축 − 팔 방향 (±90°)
  if (std::abs(rel) <= off_limit) return std::nullopt;
  const double hx = 0.5 * length * std::cos(axis), hy = 0.5 * length * std::sin(axis);
  const bool plus = std::hypot(px + hx + arm_x, py + hy) >= std::hypot(px - hx + arm_x, py - hy);  // 팔에서 먼 끝
  const double ex = (plus ? px + hx : px - hx) + arm_x, ey = plus ? py + hy : py - hy;
  const double end = std::atan2(ey, ex);
  const double side = std::remainder(end - bearing, 2.0 * kPi) >= 0.0 ? 1.0 : -1.0;
  return std::array<double, 4>{std::hypot(ex, ey), end + side * over, bearing, rel};  // 먼 끝 바깥 (over) 에서 물체 방향 선까지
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
      const auto d = drive(handle, generation, {spot}, false, error, &at);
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
  // 가까워도 사이에 지도 벽이 있으면 바로 붙지 않는다 — 실기 (2026-12-09) 칸막이 너머 물체에 팔을 벽으로 뻗었다 → cell 경로로 돌아간다
  const bool walled = wall_between(t.map);
  if (walled) logger().info("MissionManager: [집기] %s 와 몸 사이에 지도 벽이 있다 → cell 경로로 돌아간다", t.name.c_str());
  if (pol_.approach.close_backup && !lying && !walled && close_d < pol_.approach.standoff_m + pol_.approach.close_margin_m) {
    // 가까운 것은 따로 (사용자 2026-12-09): cell 경로 없이 손목 카메라 lock on 으로 몸과의 거리를 보며 천천히 붙는다 — 옆 · 뒤면 lock on 이 몸을 돌리고,
    //   너무 가까우면 lock on 이 천천히 물러난다. 집을 수 있는 자리 (pick_x_m) 에 서면 VLA 집기
    logger().info("MissionManager: [집기] %s 몸 가까이 (%.2f m, %.0f°) — 길을 내지 않고 lock on 으로 천천히 붙는다", t.name.c_str(), close_d, close_bearing * 180.0 / kPi);
  } else if (pol_.approach.direct_if_in_eye && in_eye && !walled) {
    logger().info("MissionManager: [집기] %s 지금 눈에 보인다 → 설 자리로 돌지 않고 바로 lock on", t.name.c_str());
  } else if (!approach(lying, t.map)) {
    return false;
  }
  // 2) 눈 lock on: 마커로 고른 물체를 영상마다 다시 찾아 붙들고 (고개 joint1 · 몸) 한 걸음씩 다가가 몸 정면 pol_.lockon.pick_x_m 에 세운다
  srf::msgs::Point p;
  lock_stand_x_ = pol_.pick.vla.enabled ? pol_.pick.vla.start_m : 0.0;
  for (int hop = 0; !approach_to(handle, generation, t, p, error); ++hop) {
    if (!lock_far_ || hop >= 3 || !alive(handle, generation)) return false;
    logger().info("MissionManager: [lock] %s 멀다 — lock 한 물체 (%.2f, %.2f) 앞으로 cell 경로", t.name.c_str(), lock_far_->x, lock_far_->y);
    set_phase("대상 이동", t.name);
    show_target(lock_far_, t.name);
    if (!approach(lying, *lock_far_)) return false;
  }
  set_phase("pick", t.name);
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
      (void)arm_pose(handle, generation, {}, "cruise", why);
      if (!alive(handle, generation)) return error = "중지", false;
      if (!approach_to(handle, generation, t, p, error)) return false;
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
    // 팔 방향 (joint1) 과 긴 축 사이 — 20° 넘으면 (지름 5.3 cm 캔을 30° 비스듬히 쥐면 손가락 사이가 6 cm 넘어 손가락이 캔 위에 얹혔다, seed 6)
    //   몸을 긴 축 끝으로 돌리지 않고 (사용자 2026-12-10) 팔로 먼 끝을 팔 방향 선 쪽으로 밀어 세로로 맞춘 뒤 다시 잰다 (low 밀치기 높이의 바닥 호)
    const double length = std::max({t.size.x, t.size.y, pol_.pick.align_len_m});
    const auto arc = align_push_arc(p.x, p.y, axis_base, length, kArmYawX, pol_.pick.realign_off_rad, pol_.pick.align_over_rad);
    logger().info("MissionManager: [집기] %s 누움 (윗면 %.3f) — 긴 축 (%s) 팔 방향과 %.0f°", t.name.c_str(), 2.0 * p.z, how,
                  arc ? (*arc)[3] * 180.0 / kPi : std::remainder(axis_base - std::atan2(p.y, p.x + kArmYawX), kPi) * 180.0 / kPi);
    if (!arc) break;
    if (pol_.pick.realign_mode == "move") {
      // 몸을 긴 축 끝으로 (사용자 2026-12-11: 밀면 캔이 굴러간다 → 노드가 쥘 수 있는 자리를 계산해 간다):
      //   긴 축 (base_link) → map, 물체 가운데 (지금 잰 p) → map. 1) 의 approach (누움) 가 긴 축 두 끝 중 가까운 쪽 뒤 standoff 에 세운다 → 다시 lock on
      double axis_map = axis_base;
      srf::msgs::Point at_map = t.map;
      try {
        const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
        axis_map = axis_base + srf::tfmath::yaw_of(tf.rotation);
        at_map = srf::tfmath::apply(tf, srf::msgs::Point{p.x, p.y, 0.0});
      } catch (const std::exception&) {
      }
      logger().info("MissionManager: [정렬] %s 긴 축 끝으로 몸을 옮긴다 — 물체 map (%.2f, %.2f), 긴 축 map %.0f°", t.name.c_str(), at_map.x, at_map.y, axis_map * 180.0 / kPi);
      publish_status("running", "recycle", t.name + " (누움) 긴 축 끝으로 간다");
      if (!approach(true, at_map, axis_map)) return false;
      if (!alive(handle, generation)) return error = "중지", false;
      if (!approach_to(handle, generation, t, p, error)) return false;  // 다시 붙들고 잰다
      continue;
    }
    const auto [r, a0, a1, rel] = *arc;
    const double hook_z = std::max(0.012, std::max(p.z, 0.0));  // 물체 가운데 높이 (바닥 위 낮게)
    const auto at = [&](double a, double z) { return srf::msgs::Point{-kArmYawX + r * std::cos(a), r * std::sin(a), z}; };
    logger().info("MissionManager: [정렬] %s 먼 끝을 밀어 세로로 — 반지름 %.3f m, joint1 %.0f° → %.0f°, 높이 %.3f", t.name.c_str(), r, a0 * 180.0 / kPi, a1 * 180.0 / kPi, hook_z);
    publish_status("running", "recycle", t.name + " 정렬 (비틀어짐 " + std::to_string(static_cast<int>(std::abs(rel) * 180.0 / kPi)) + "°)");
    std::string why;
    // 손목 45° 쪽부터 (실기 2026-12-10: 88° (수직) 로는 0.37 m 바닥에 IK 가 안 나와 세 번 다 못 밀었다)
    const double wrist = pol_.pick.align_wrist_deg;
    const bool pushed = arm_to(handle, generation, at(a0, hook_z + 0.06), pol_.pick.grip_closed, pol_.pick.arm_fast, why, wrist) &&
                        arm_to(handle, generation, at(a0, hook_z), -1.0, pol_.pick.arm_sweep, why, wrist) &&
                        arm_to(handle, generation, at(a1, hook_z), -1.0, pol_.pick.arm_sweep, why, wrist) &&
                        arm_to(handle, generation, at(a1, hook_z + 0.08), -1.0, pol_.pick.arm_fast, why, wrist);
    if (!pushed) logger().warn("MissionManager: [정렬] 다 못 밀었다 (%s) — 다시 잰다", why.c_str());
    if (!alive(handle, generation)) return error = "중지", false;
    if (!approach_to(handle, generation, t, p, error)) return false;  // 다시 붙들고 잰다 (팔은 주행 자세, joint1 만)
  }
  // 2-3) VLA 집기 (정책 pick.vla.enabled): 다가가기 · lock on · 장애물 밀기 · 누운 것 정렬은 위 스크립트 그대로 하고, 쥐는 것만 VLA 에 맡긴다
  //   (사용자 2026-12-09: 마커만 보고 VLA 에 처음부터 넘겼더니 빈 바닥 · 공중에서 쥐었다 — "그립핑할 때만 VLA"). 못 쥐면 fallback 이면 다시 lock on 해 아래 스크립트로
  if (pol_.pick.vla.enabled) {
    lock_stand_x_ = 0.0;  // VLA 를 못 쥐면 스크립트 집기는 pick_x_m 까지 붙는다
    // VLA 로 attempts 번 해 본다 (사용자 2026-12-11) — 몸은 서 있으니 그 자리에서 손을 펴고 다시
    for (int attempt = 1; attempt <= std::max(1, pol_.pick.vla.attempts); ++attempt) {
      if (attempt > 1) {
        logger().warn("MissionManager: [VLA] %s %d 번째 못 집었다 (%s) → VLA 다시 (%d/%d)", t.name.c_str(), attempt - 1, error.c_str(), attempt, pol_.pick.vla.attempts);
        std::string ignore;
        (void)release(handle, generation, ignore);
        error.clear();
      }
      if (vla_pick(handle, generation, t, p, error)) return true;
      if (!alive(handle, generation)) return error = "중지", false;
    }
    if (!pol_.pick.vla.fallback) return false;
    logger().warn("MissionManager: [VLA] %s 못 집었다 (%s) → 스크립트 집기", t.name.c_str(), error.c_str());
    std::string ignore;
    (void)release(handle, generation, ignore);
    (void)arm_pose(handle, generation, {}, "cruise", ignore);
    error.clear();
    if (!approach_to(handle, generation, t, p, error)) return false;  // VLA 가 몸 · 팔을 움직였다 — 물체 자리 (p) 를 다시 잰다
  }
  // 2-4) Claude 로 쥘 곳 (정책 pick.planner.mode = claude, 사용자 2026-12-11): 물체 자리 (p) · 선/누움을 Claude 가 본 대로
  std::optional<bool> planned_standing;
  // API 호출을 아끼려고 (사용자 2026-12-11) 물체마다 첫 시도에만 묻는다 — 다시 집을 때는 스크립트가 잰 그대로
  if (pol_.pick.planner.mode == "claude" && attempt == 0) {
    // 집기 준비 자세에서 찍는다 (사용자 2026-12-11) — 선/누움은 lock on 이 잰 것으로 골라 그 준비 자세 (joint1 은 물건 쪽, 그리퍼 열림)
    {
      const double top0 = 2.0 * std::max(p.z, 0.0);
      const bool long0 = width > 0.0 && length / width >= pol_.pick.lying_elongation;
      const bool stand0 = top0 > pol_.pick.standing_top_m && !(long0 && top0 <= pol_.pick.standing_max_z_m);
      const char* ready = stand0 ? "pick_standing_ready" : "pick_lying_ready";
      if (const ArmPose* rp = find_pose(poses_, ready)) {
        srf::msgs::moveit::MoveGroupGoal g;
        g.joint_goal = {std::atan2(p.y, p.x + kArmYawX), rp->joints[1], rp->joints[2], rp->joints[3]};
        g.grip = pol_.pick.grip_open;
        g.speed = pol_.pick.arm_fast;
        g.cartesian = false;
        std::string why;
        if (!arm(handle, generation, g, why)) logger().warn("MissionManager: [Claude] %s %s 자세로 못 갔다 (%s) — 지금 자세에서 찍는다", t.name.c_str(), ready, why.c_str());
        else logger().info("MissionManager: [Claude] %s %s 자세에서 찍어 묻는다", t.name.c_str(), ready);
      }
      if (!alive(handle, generation)) return error = "중지", false;
    }
    const auto ai = claude_plan(handle, generation, t, p);
    planned_standing = ai.standing;
    if (!ai.joints.empty()) {
      std::string why;
      if (claude_grasp(handle, generation, t, ai, p, why)) {
        logger().info("MissionManager: [Claude] %s AI 관절로 쥐었다", t.name.c_str());
        return true;
      }
      if (!alive(handle, generation)) return error = "중지", false;
      logger().warn("MissionManager: [Claude] %s AI 관절로 못 쥐었다 (%s) → 스크립트 집기", t.name.c_str(), why.c_str());
      std::string ignore;
      (void)release(handle, generation, ignore);  // 손을 펴고 위로 — 스크립트가 처음부터
    }
  } else if (pol_.pick.planner.mode == "claude") logger().info("MissionManager: [Claude] %s 다시 집기 (%d) — Claude 에 안 묻는다 (첫 시도만)", t.name.c_str(), attempt);
  if (!alive(handle, generation)) return error = "중지", false;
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
  const bool standing = planned_standing ? *planned_standing : top > pol_.pick.standing_top_m && !(long_shape && top <= pol_.pick.standing_max_z_m);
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
  // 집기 준비 자세 (사용자 2026-12-10, manipulator.json): joint2~4 는 사용자가 맞춘 값, joint1 은 물건 쪽 (arm_to 와 같은 식). 없거나 못 가면 그대로 집는다
  if (const char* ready = standing ? "pick_standing_ready" : "pick_lying_ready"; const ArmPose* rp = find_pose(poses_, ready)) {
    srf::msgs::moveit::MoveGroupGoal ready_goal;  // 그리퍼도 준비 자세에서 연다 (사용자: 준비 자세 = 열림)
    ready_goal.joint_goal = {std::atan2(p.y, p.x + kArmYawX), rp->joints[1], rp->joints[2], rp->joints[3]};
    ready_goal.grip = pol_.pick.grip_open;
    ready_goal.speed = pol_.pick.arm_fast;
    ready_goal.cartesian = false;
    std::string why;
    if (!arm(handle, generation, ready_goal, why)) {
      if (!alive(handle, generation)) return error = "중지", false;
      logger().warn("MissionManager: [집기] %s 자세로 못 갔다 (%s) — 그대로 집는다", ready, why.c_str());
    }
  } else {
    logger().info("MissionManager: [집기] %s 자세가 없다 — 건너뛴다", ready);
  }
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
  // 쥔 손목 각 그대로 든다 — 기본 60° 로 들면 서 있는 것 (88° 로 쥠) 을 쥔 채 손목을 비틀어 손가락 사이에서 빠졌다 (SIM_DEBUG_GRASP, 2026-12-09)
  if (!arm_to(handle, generation, {p.x, p.y, z + pol_.pick.pre_grasp_m}, -1.0, pol_.pick.arm_sweep, error, prefer)) return false;
  return carry_and_check(handle, generation, t, pick_spot, error);
}

bool MissionManager::carry_and_check(Handle& handle, int generation, const Target& t, const srf::msgs::Point& pick_spot, std::string& error) {
  std::optional<std::array<double, 5>> q;
  // 집은 뒤: 들고 가는 자세 (carry — 고개 조금 들고 그리퍼 닫은 채, 사용자 2026-12-11)
  srf::msgs::moveit::MoveGroupGoal carry;
  carry.joint_goal = {pose("carry")[0], pose("carry")[1], pose("carry")[2], pose("carry")[3]};
  carry.grip = pol_.pick.grip_closed;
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
  (void)arm_pose(handle, generation, {}, "cruise", why);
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

bool MissionManager::deliver(Handle& handle, int generation, const std::string& category, std::string& error) {
  // 1) 그 종류 회수통 approach 마커 (role=bin_approach, category) 로 셀 이동 — 가는 길에 막은 물체는 쓸어 치운다
  std::optional<srf::msgs::Pose2D> approach;
  std::string approach_name;
  std::optional<srf::msgs::MapZone> bin;  // 회수통 자리는 마커 (zone kind=bin) 가 안다 — 놓을 자리도 거기서
  double bin_height = pol_.deliver.default_bin_height_m;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers) {
      if (prop(m, "role") == "bin_approach" && prop(m, "category") == category)
        approach = srf::msgs::Pose2D{m.pose.position.x, m.pose.position.y, srf::tfmath::yaw_of(m.pose.orientation)}, approach_name = m.name;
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
  {  // 놓으러 가는 동안은 들고 가는 자세 (VLA 로 쥐었으면 팔이 아직 쥔 자리 위에 있다)
    std::string why;
    if (!arm_pose(handle, generation, {}, "carry", why)) logger().warn("MissionManager: [놓기] 들고 가는 자세로 못 갔다: %s", why.c_str());
  }
  // 집었으면 그 종류 회수통 approach 좌표로 바로 cell 경로 (사용자 2026-12-09) — 칸 앞 빈 자리 · 직각 들어가기는 하지 않는다
  set_phase("bin 이동", approach_name);
  auto d = drive(handle, generation, {*approach}, false, error);
  if (d != Drive::Arrived) {
    if (error.empty()) error = category + " 회수통 앞으로 못 갔다";
    return false;
  }
  set_phase("bin 접근", approach_name);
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
  set_phase("place", approach_name);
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
    held_category_.clear();  // 놓는다 — 잡기 확인 · 넣기가 보는 종류도 비운다
  }
  srf::msgs::moveit::MoveGroupGoal open;
  if (q) open.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
  else open.preset = "home";
  open.grip = pol_.pick.grip_open;
  open.speed = pol_.pick.arm_fast;
  open.cartesian = false;
  if (!arm(handle, generation, open, error)) return false;
  srf::msgs::moveit::MoveGroupGoal up;
  up.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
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
    // 마커 (검출) 를 보지 않는다 (사용자 2026-12-09): 라이다가 앞을 막았는데 그 자리가 정적 지도 (벽 · 회수통) 가 아니면 치울 물체다
    //   — 로컬 costmap 은 장애물 층이 꺼져 늘 비었다. 지도 벽 8 cm 안은 벽으로 본다 (위치 추정 오차)
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_) return std::nullopt;
    constexpr double kWallMargin = 0.08;
    const double step = std::max(map_->info.resolution, 0.02);
    for (double dx = -kWallMargin; dx <= kWallMargin + 1e-9; dx += step)
      for (double dy = -kWallMargin; dy <= kWallMargin + 1e-9; dy += step)
        if (std::hypot(dx, dy) <= kWallMargin && !detector::on_floor(*map_, at.x + dx, at.y + dy)) return std::nullopt;
    const srf::msgs::Point map_at{at.x, at.y, 0.0};
    return Blocker{"앞 물체", "obstacle", *f, *f, map_at, srf::tfmath::yaw_of(map_from_base.rotation), {}};
  } catch (const std::exception&) {
    return std::nullopt;
  }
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

bool MissionManager::grab_frame(Handle& handle, int generation, detector::Frame& frame, std::string& why) {
  const double still = now();  // 팔이 선 뒤 찍은 color · depth 한 쌍 (3 s 까지 기다린다)
  for (int k = 0; k < 30 && frame.color.width == 0 && alive(handle, generation); ++k) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (color_.header.stamp > still && depth_.header.stamp > still) frame.color = color_, frame.depth = depth_;
    }
    if (frame.color.width == 0) sim_sleep(0.1);
  }
  if (frame.color.width == 0) return why = "팔이 선 뒤 영상이 안 왔다", false;
  frame.model = camera_;
  try {  // object_detector::look 과 같게: 영상 시각의 TF (없으면 가장 최근)
    const auto tf_at = [&](const std::string& child) {
      try {
        return tf_buffer_.lookup_transform("base_link", child, frame.color.header.stamp).transform;
      } catch (const std::exception&) {
        return tf_buffer_.lookup_transform("base_link", child).transform;
      }
    };
    frame.base_from_camera = tf_at("camera_color_optical_frame");
    frame.base_from_depth = tf_at("camera_depth_optical_frame");
    frame.gripper_z = tf_at("end_effector_link").translation.z;
  } catch (const std::exception& e) {
    return why = std::string("카메라 TF: ") + e.what(), false;
  }
  return true;
}

MissionManager::AiPlan MissionManager::claude_plan(Handle& handle, int generation, const Target& t, srf::msgs::Point& p) {
  // 손목 카메라 한 장을 Claude 서버 (tools/cloude/cloude_ai_server.py POST /vla) 에 보내 쥘 물체 상자 · 선/누움을 받는다 (사용자 2026-12-11).
  //   상자는 object_detector 와 같은 locate_shape 로 depth 덩어리 → 3D (base_link). 못 받거나 못 재면 lock on 이 잰 그대로 (nullopt)
  AiPlan out;
  detector::Frame frame;
  std::string why;
  if (!grab_frame(handle, generation, frame, why)) {
    logger().warn("MissionManager: [Claude] %s 영상을 못 잡았다: %s — 스크립트 그대로", t.name.c_str(), why.c_str());
    return out;
  }
  if (frame.color.encoding != "jpeg") {
    logger().warn("MissionManager: [Claude] 손목 영상이 jpeg 가 아니다 (%s) — 스크립트 그대로", frame.color.encoding.c_str());
    return out;
  }
  srf::Json body = srf::Json::object();
  body["image"] = srf::base64::encode(frame.color.data);
  body["media_type"] = "image/jpeg";
  body["category"] = t.category;
  body["width"] = static_cast<std::int64_t>(frame.color.width);
  body["height"] = static_cast<std::int64_t>(frame.color.height);
  // 지금 상태 (사용자 2026-12-11: AI 가 스스로 계산하게 TF · 관절 · 카메라 · lock on 대상을 같이) — 모두 영상을 찍은 시각, base_link (x 앞 · y 왼 · z 위, m)
  const auto arr = [](std::initializer_list<double> v) {
    auto a = srf::Json::array();
    for (const double x : v) a.push(x);
    return a;
  };
  const auto xyz = [&](double x, double y, double z) { return arr({x, y, z}); };
  srf::Json state = srf::Json::object();
  state["frame"] = "base_link: x forward, y left, z up (m). camera optical: x right, y down, z forward";
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joints_) state["joints_rad"] = arr({(*joints_)[0], (*joints_)[1], (*joints_)[2], (*joints_)[3], (*joints_)[4]});  // joint1~4 · gripper
  }
  const double fx = frame.color.width / 2.0 / std::tan(frame.model.color_hfov_deg * kPi / 360.0);
  const auto& c = frame.base_from_camera;
  srf::Json camera = srf::Json::object();
  camera["base_from_camera_t"] = xyz(c.translation.x, c.translation.y, c.translation.z);
  camera["base_from_camera_q_xyzw"] = arr({c.rotation.x, c.rotation.y, c.rotation.z, c.rotation.w});
  // 어떤 카메라 · 화각 (사용자 2026-12-11: AI 가 더 자세히 알게)
  camera["name"] = "Intel RealSense D435 color (RGB) — wrist camera on link5, ~6 cm above and ~3 cm beside the gripper axis, pitched 30 deg down from it";
  camera["image"] = "color JPEG " + std::to_string(frame.color.width) + "x" + std::to_string(frame.color.height) + " (not depth)";
  camera["hfov_deg"] = frame.model.color_hfov_deg;
  camera["vfov_deg"] = 2.0 * std::atan(frame.color.height / 2.0 / fx) * 180.0 / kPi;
  camera["fx_fy_cx_cy_px"] = arr({fx, fx, frame.color.width / 2.0, frame.color.height / 2.0});
  state["camera"] = camera;
  try {
    const auto e = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
    state["gripper_tip"] = xyz(e.x, e.y, e.z);
    state["floor_z"] = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  srf::Json target = srf::Json::object();  // lock on 이 depth 로 잰 물체 가운데 — 여러 개 보이면 이것을 집는다
  target["base_link"] = xyz(p.x, p.y, p.z);
  if (const auto px = detector::project(frame, srf::msgs::Vector3{p.x, p.y, p.z})) target["pixel_0_1000"] = arr({(*px)[0], (*px)[1]});
  state["lockon_target"] = target;
  // 팔: 관절 범위 · 그리퍼 값 · 이름 붙은 자세 (사용자가 맞춘 값 — 관절 계산의 기준)
  srf::Json arm = srf::Json::object();
  arm["joint_limits_rad"] = srf::Json::parse(R"({"joint1":[-2.82,2.82],"joint2":[-1.79,1.57],"joint3":[-0.94,1.38],"joint4":[-1.79,2.04]})").value_or(srf::Json::object());
  arm["gripper_open"] = pol_.pick.grip_open;
  arm["gripper_closed"] = pol_.pick.grip_closed;
  srf::Json named = srf::Json::object();
  for (const char* name : {"pick_lying_ready", "pick_standing_ready", "carry", "cruise"})
    if (const ArmPose* rp = find_pose(poses_, name)) named[name] = arr({rp->joints[0], rp->joints[1], rp->joints[2], rp->joints[3]});
  arm["named_poses_rad"] = named;
  state["arm"] = arm;
  body["state"] = state;
  publish_status("running", "recycle", t.name + " AI 에게 쥘 곳을 묻는다");
  const auto t0 = now();
  const auto chosen = configured_value("planner", "url");  // viz VLA 패널에서 고른 서버 · 모델 (model.json) — 없으면 정책
  const std::string url = chosen.empty() ? pol_.pick.planner.url : chosen;
  const auto r = srf::http::post_json(url, body.dump(), pol_.pick.planner.timeout_s);
  const auto reply = srf::Json::parse(r.body).value_or(srf::Json::object());
  if (!r.ok || !reply["ok"].as_bool()) {
    logger().warn("MissionManager: [Claude] %s 답 실패 (%.1f s): %s %s — 스크립트 그대로", t.name.c_str(), now() - t0, r.error.c_str(),
                  reply["error"].as_string().substr(0, 200).c_str());
    return out;
  }
  const auto& plan = reply["plan"];
  logger().info("MissionManager: [Claude] %s 답 (%.1f s, %s): %s", t.name.c_str(), now() - t0, reply["model"].as_string().c_str(), plan.dump().c_str());
  std::optional<bool>& standing = out.standing;
  if (plan["pose"].as_string() == "standing") standing = true;
  if (plan["pose"].as_string() == "lying") standing = false;
  // 몸 미세 조정 · 관절 차례 (claude_grasp 가 검사하고 밟는다)
  out.turn_rad = plan["twist"]["turn_deg"].as_double() * kPi / 180.0;
  out.forward_m = plan["twist"]["forward_m"].as_double();
  for (const auto& step : plan["joints"].as_array()) {
    const auto& s = step.as_array();
    if (s.size() != 5) {
      logger().warn("MissionManager: [Claude] %s 관절 한 칸이 다섯 수가 아니다 — AI 관절은 안 쓴다", t.name.c_str());
      out.joints.clear();
      break;
    }
    out.joints.push_back({s[0].as_double(), s[1].as_double(), s[2].as_double(), s[3].as_double(), s[4].as_double()});
  }
  const auto& b = plan["bbox"].as_array();
  if (b.size() != 4) return out;
  const std::array<double, 4> bbox{b[0].as_double(), b[1].as_double(), b[2].as_double(), b[3].as_double()};
  // AI 가 상태값으로 계산한 자리 (base_link) — depth 로 상자를 못 재면 이것을 쓴다 (손이 닿는 범위 안일 때만)
  std::optional<srf::msgs::Point> ai_at;
  if (const auto& a = plan["xyz"].as_array(); a.size() == 3) {
    const srf::msgs::Point q{a[0].as_double(), a[1].as_double(), a[2].as_double()};
    if (std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && q.x > 0.0 && q.x < 0.6 && std::abs(q.y) < 0.5 && q.z > -0.05 && q.z < 0.3) ai_at = q;
    logger().info("MissionManager: [Claude] %s AI 계산 자리 (%.3f, %.3f, %.3f)%s · lock on (%.3f, %.3f, %.3f)", t.name.c_str(), q.x, q.y, q.z,
                  ai_at ? "" : " — 범위 밖, 안 쓴다", p.x, p.y, p.z);
  }
  const auto found = detector::locate_shape(frame, bbox, 0.0);
  if (!found) {
    if (ai_at) {
      logger().warn("MissionManager: [Claude] %s 상자 (%.0f %.0f %.0f %.0f) 를 depth 로 못 쟀다 — AI 계산 자리로", t.name.c_str(), bbox[0], bbox[1], bbox[2], bbox[3]);
      p = *ai_at;
      return out;
    }
    logger().warn("MissionManager: [Claude] %s 상자 (%.0f %.0f %.0f %.0f) 를 depth 로 못 쟀다 — lock on 자리 그대로", t.name.c_str(), bbox[0], bbox[1], bbox[2], bbox[3]);
    return out;
  }
  logger().info("MissionManager: [Claude] %s 자리 lock on (%.3f, %.3f, %.3f) → Claude 상자 depth (%.3f, %.3f, %.3f) · %s", t.name.c_str(), p.x, p.y, p.z,
                found->center.x, found->center.y, found->center.z, standing ? (*standing ? "서 있다" : "누웠다") : "선/누움 모름");
  p.x = found->center.x, p.y = found->center.y, p.z = found->center.z;
  return out;
}

bool MissionManager::claude_grasp(Handle& handle, int generation, const Target& t, const AiPlan& plan, srf::msgs::Point& p, std::string& error) {
  // 먼저 다 검사한다 (움직이기 전에): 몸 조정 한도 · 관절 범위 · 그리퍼 값 · 손끝이 바닥 아래로 안 가나 (FK)
  if (plan.joints.empty()) return error = "AI 관절이 없다", false;
  if (std::abs(plan.turn_rad) > pol_.pick.planner.max_turn_deg * kPi / 180.0 || std::abs(plan.forward_m) > pol_.pick.planner.max_forward_m)
    return error = "몸 조정이 한도 밖 (돌기 " + std::to_string(plan.turn_rad * 180.0 / kPi) + "° · 앞 " + std::to_string(plan.forward_m) + " m)", false;
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  for (std::size_t k = 0; k < plan.joints.size(); ++k) {
    const auto& q = plan.joints[k];
    const bool in = std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); }) && std::abs(q[0]) <= 2.82 && q[1] >= -kPi * 0.57 &&
                    q[1] <= kPi * 0.5 && q[2] >= -kPi * 0.3 && q[2] <= kPi * 0.44 && q[3] >= -kPi * 0.57 && q[3] <= kPi * 0.65 &&
                    q[4] >= pol_.pick.grip_closed - 0.005 && q[4] <= pol_.pick.grip_open + 0.005;
    if (!in) return error = "관절 " + std::to_string(k + 1) + " 번째가 범위 밖", false;
    const auto tip = arm_camera_tcp({q[0], q[1], q[2], q[3]}, srf::msgs::Point{}, footprint_z)[1];
    if (tip.z < footprint_z + 0.005) return error = "관절 " + std::to_string(k + 1) + " 번째 손끝이 바닥 아래 (" + std::to_string(tip.z) + ")", false;
  }
  // 몸: 제자리에서 돌고 → 앞으로 (천천히). p 도 새 몸 기준으로 (스크립트로 넘어가면 그 p 로 집는다)
  if (std::abs(plan.turn_rad) > 1e-3) {
    if (!turn(handle, generation, plan.turn_rad, pol_.search.body_turn_speed)) return error = "몸 돌기 실패", false;
    const double cs = std::cos(-plan.turn_rad), sn = std::sin(-plan.turn_rad);
    p = srf::msgs::Point{cs * p.x - sn * p.y, sn * p.x + cs * p.y, p.z};
  }
  if (std::abs(plan.forward_m) > 1e-3) {
    constexpr double kSpeed = 0.04;
    const double until = now() + std::abs(plan.forward_m) / kSpeed;
    while (alive(handle, generation) && now() < until) {
      base(plan.forward_m > 0.0 ? kSpeed : -kSpeed);
      sim_sleep(0.05);
    }
    base(0.0);
    p.x -= plan.forward_m;
  }
  if (!alive(handle, generation)) return error = "중지", false;
  // 팔: 관절 차례대로 (그리퍼도 그 값으로)
  srf::msgs::Point pick_spot = t.map;  // 집는 자리 (map) — 든 뒤 다시 볼 곳
  try {
    pick_spot = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, srf::msgs::Point{p.x, p.y, 0.0});
  } catch (const std::exception&) {
  }
  for (std::size_t k = 0; k < plan.joints.size(); ++k) {
    const auto& q = plan.joints[k];
    logger().info("MissionManager: [Claude] %s 관절 %zu/%zu (%.3f, %.3f, %.3f, %.3f) 그리퍼 %.3f", t.name.c_str(), k + 1, plan.joints.size(), q[0], q[1], q[2], q[3], q[4]);
    srf::msgs::moveit::MoveGroupGoal g;
    g.joint_goal = {q[0], q[1], q[2], q[3]};
    g.grip = q[4];
    g.speed = pol_.pick.arm_sweep;
    g.cartesian = false;
    if (!arm(handle, generation, g, error)) return false;
  }
  return carry_and_check(handle, generation, t, pick_spot, error);
}

bool MissionManager::vla_pick(Handle& handle, int generation, const Target& t, const srf::msgs::Point& at, std::string& error) {
  // 시범은 둘러보는 자세 (look_pose = teacher.json ready_pose) · 그리퍼 연 채로 시작했다
  srf::msgs::moveit::MoveGroupGoal ready;
  ready.joint_goal = {pose("cruise")[0], pose("cruise")[1], pose("cruise")[2], pose("cruise")[3]};
  ready.grip = pol_.pick.grip_open;
  ready.speed = pol_.pick.arm_fast;
  ready.cartesian = false;
  if (!arm(handle, generation, ready, error)) return false;
  static const std::map<std::string, std::string> kWord{{"can", "can"}, {"pet", "plastic bottle"}, {"paper", "paper box"}};  // vla_demos category_word 중 하나
  const auto word = kWord.find(t.category);
  srf::Json goal = srf::Json::object();
  goal["task"] = "pick up the " + (word != kWord.end() ? word->second : t.category);
  // viz VLA 패널에서 고른 서버 (model.json vla.url) 가 있으면 그것, 없으면 정책 파일의 서버
  const std::string chosen = configured_value("vla", "url");
  goal["url"] = chosen.empty() ? pol_.pick.vla.url : chosen;
  {  // 대상 가운데 (base_link) — pick 모델 state 의 target xyz. 지도 마커가 아니라 lock on 이 방금 잰 자리 (실기 2026-12-11: 마커는 몸 속 0.06 m · 높이 0 이었다)
    srf::Json target = srf::Json::array();
    for (const double v : {at.x, at.y, at.z}) target.push(v);
    goal["target"] = target;
    logger().info("MissionManager: [VLA] %s 대상 (base_link, lock on) %.3f, %.3f, %.3f · 모델 %s", t.name.c_str(), at.x, at.y, at.z, configured_model("vla").c_str());
  }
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
  // 0.5 s 마다 쥐었나 본다 (사용자 2026-12-09) — 두 번 잇달아 쥐었으면 VLA 를 멈추고 들어 올린다 → collect 가 회수통 approach 로 cell 경로를 낸다
  int held_n = 0;
  auto next_check = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while ((result = h->result(0.05)).status == srf::GoalStatus::Accepted) {
    if (!alive(handle, generation)) {
      (void)h->cancel();
      error = "중지";
      return false;
    }
    if (std::chrono::steady_clock::now() < next_check) continue;
    next_check += std::chrono::milliseconds(500);
    std::string why;
    if (!holding(why).value_or(false)) {
      held_n = 0;
      continue;
    }
    if (++held_n < 2) continue;
    (void)h->cancel();
    head_held_ = true;
    logger().info("MissionManager: [VLA] %s 쥐었다 (%s) → VLA 를 멈추고 들어 올린다", t.name.c_str(), why.c_str());
    try {
      const auto tip = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
      std::string ignore;
      (void)arm_to(handle, generation, {tip.x, tip.y, tip.z + pol_.pick.pre_grasp_m}, -1.0, pol_.pick.arm_fast, ignore);
    } catch (const std::exception&) {
    }
    return true;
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
  for (std::size_t i = 0; i < goal.joint_goal.size() && i < 4; ++i) goal.joint_goal[i] = std::clamp(goal.joint_goal[i], kArmLower[i] + 1e-4, kArmUpper[i] - 1e-4);
  ++arm_moving_;  // 주행 트래킹이 비켜 준다 (skills/drive_track.cpp)
  struct Done {
    std::atomic<int>& n;
    ~Done() { --n; }
  } done{arm_moving_};
  // 주행 트래킹이 arm_servo (mux 40) 로 쥐고 있었으면 풀릴 때까지 (arm_servo input_timeout 0.5 + mux timeout 0.5) — MoveIt (10) 첫 부분이 묻혀 튀지 않게
  while (now() - drive_track_sent_.load() < 1.1 && alive(handle, generation)) sim_sleep(0.05);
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
  if (!on && (skills_.running("detect") || skills_.running("drive_track"))) return;  // 감지 · 주행 트래킹이 켜 둔 것은 끄지 않는다
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_watch", srf::msgs::SetBoolRequest{on});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 검출 %s 실패: %s", on ? "켜기" : "끄기", e.what());  // 카메라 없는 실행 (enable_camera=false)
  }
}

bool MissionManager::wall_between(const srf::msgs::Point& at) {
  srf::msgs::Point from;
  try {
    const auto p = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    from = {p.x, p.y, 0.0};
  } catch (const std::exception&) {
    return false;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!map_) return false;
  // 몸 가운데 → 물체 직선을 2 cm 마다: 정적 지도에서 바닥이 아닌 칸 (벽 · 회수통) 이 하나라도 있으면 벽. 물체 쪽 끝 5 cm 는 뺀다 (벽에 붙은 물체)
  const double d = std::hypot(at.x - from.x, at.y - from.y);
  for (double s = 0.0; s < d - 0.05; s += 0.02) {
    const double x = from.x + (at.x - from.x) * s / d, y = from.y + (at.y - from.y) * s / d;
    if (!detector::on_floor(*map_, x, y)) return true;
  }
  return false;
}

double MissionManager::update_interest() {
  // 화면 (D435 color 가로 69° · 세로 42°) 을 5x4 광선으로 나눠 바닥 (map z 0) 과 만나는 칸 = 지금 본 칸 (2.5 m 안)
  constexpr double kHalfH = 69.4 / 2.0 * kPi / 180.0, kHalfV = 42.5 / 2.0 * kPi / 180.0, kCell = 0.10;
  srf::msgs::Transform cam, base;
  try {
    cam = tf_buffer_.lookup_transform("map", "camera_color_optical_frame").transform;
    base = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return 0.0;
  }
  const auto key = [&](double x, double y) { return std::make_pair(static_cast<int>(std::floor(x / kCell)), static_cast<int>(std::floor(y / kCell))); };
  std::set<std::pair<int, int>> viewed, hit;
  const srf::msgs::Point o = srf::tfmath::apply(cam, srf::msgs::Point{0.0, 0.0, 0.0});
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 4; ++j) {
      const double u = -1.0 + 2.0 * i / 4.0, v = -1.0 + 2.0 * j / 3.0;
      const auto p = srf::tfmath::apply(cam, srf::msgs::Point{std::tan(kHalfH) * u, std::tan(kHalfV) * v, 1.0});
      const double dz = p.z - o.z;
      if (dz >= -1e-3) continue;  // 바닥을 안 향한다 (수평 위)
      const double s = -o.z / dz, x = o.x + s * (p.x - o.x), y = o.y + s * (p.y - o.y);
      if (std::hypot(x - o.x, y - o.y) <= 2.5) viewed.insert(key(x, y));
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& s : seen_) {
    if (!wanted_.count(s.category)) continue;
    const auto w = srf::tfmath::apply(base, s.base);
    hit.insert(key(w.x, w.y));
    viewed.insert(key(w.x, w.y));
  }
  double best = -1e9;
  for (const auto& k : viewed) {
    double& v = interest_[k];
    v = hit.count(k) ? std::min(v + pol_.head.dwell_hit, pol_.head.dwell_max) : std::max(v - pol_.head.dwell_empty, -pol_.head.dwell_max);
    best = std::max(best, v);
  }
  return viewed.empty() ? 0.0 : best;
}

void MissionManager::show_target(const std::optional<srf::msgs::Point>& at, const std::string& name) {
  if (!at) {
    (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{"target_object"});
    return;
  }
  srf::msgs::MapMarker m;
  m.name = "target_object";
  m.kind = "mission";  // 물체 마커 (dynamic · object_detector) 가 아니다 — 대상 고르기 · 치우기에 안 섞인다
  m.owner = "mission_manager";
  m.persistent = false;
  m.pose.position = srf::msgs::Point{at->x, at->y, 0.0};
  m.pose.orientation = srf::tfmath::from_yaw(0.0);
  m.scale = srf::msgs::Vector3{0.14, 0.14, 0.14};
  m.properties = {{"color", "#ff00ff"}, {"label", "target_object " + name}, {"radius", "0.14"}};
  srf::msgs::MapMarkers out;
  out.header = srf::msgs::Header{now(), "map"};
  out.markers.push_back(std::move(m));
  (void)call_service<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", out);
}

void MissionManager::set_phase(const std::string& phase, const std::string& target) {
  if (phase == phase_ && target == phase_target_) return;
  logger().info("MissionManager: [상태] %s%s%s → %s%s%s", phase_.empty() ? "-" : phase_.c_str(), phase_target_.empty() ? "" : " ", phase_target_.c_str(),
                phase.empty() ? "-" : phase.c_str(), target.empty() ? "" : " ", target.c_str());
  phase_ = phase;
  phase_target_ = target;
  static const std::map<std::string, std::string> kSound{{"search 이동", "mission_search"}, {"탐색", "mission_search"}, {"대상 이동", "mission_target"},
                                                         {"lockon 접근", "mission_lockon"}, {"pick", "mission_pick"}, {"bin 이동", "mission_deliver"},
                                                         {"귀환", "mission_home"}};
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
  if (state == "running") skills_.detail(skills_.holder("팔"), phase_.empty() ? detail : "[" + phase_ + "] " + detail);  // 팔 · 바퀴 스킬은 한 번에 하나 — 그 스킬의 진행 글
  publish_skills();
}

}  // namespace srf_recycling_ws
