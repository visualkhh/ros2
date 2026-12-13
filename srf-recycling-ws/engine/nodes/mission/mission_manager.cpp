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
bool grasp_reaches(double x, double y, double z, double pre, double prefer_deg, double footprint_z) {
  for (double d = std::max(-60.0, prefer_deg - 40.0); d <= 90.0; d += 5.0)
    if (arm_reaches({x, y, z}, d * kPi / 180.0, footprint_z) && arm_reaches({x, y, z + pre}, d * kPi / 180.0, footprint_z)) return true;
  return false;
}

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
    if (const auto& bb = o["base_bbox"]; bb.is_array() && bb.as_array().size() >= 3) s.base_bbox = srf::msgs::Point{bb.as_array()[0].as_double(), bb.as_array()[1].as_double(), bb.as_array()[2].as_double()};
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
  shapes_subscription_ = subscribe<srf::msgs::String>("object_detector/shapes", [this](const srf::msgs::String& msg) {
    auto json = srf::Json::parse(msg.data);
    if (!json) return;
    std::lock_guard<std::mutex> lock(mutex_);
    shapes_report_ = std::move(*json);
    ++shapes_seq_;
  });
  held_subscription_ = subscribe<srf::msgs::String>("object_detector/held", [this](const srf::msgs::String& m) {
    const auto json = srf::Json::parse(m.data);
    if (!json) return;
    std::lock_guard<std::mutex> lock(mutex_);
    held_points_ = static_cast<int>((*json)["points"].as_int(-1));
    held_at_ = now();
  });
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
    if (active_.load() == 0 && !skills_.running("shape_detect") && !skills_.running("drive_track") && !skills_.running("grip_check")) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    ++generation_;  // 스킬 전부 (모두 중지)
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
      if (name == "shape_detect") shape_detect_stop_ = true;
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
  shape_watch(true);
  skills_.detail("shape_detect", "깊이로 3D 마킹 켜짐 (object_detector/set_shape_watch)");
  publish_skills();
  while (!shape_detect_stop_ && !handle.is_cancel_requested() && !closing_) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  shape_watch(false);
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
  if (command == "reorder_depth") {
    const auto e = skill_reorder_depth(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "pick_vla") {  // 3D lockon 마커 pick(VLA) — pick(depth) 와 같은 측정 · 끝 처리, 집기만 VLA (IK 가 안 나오면 그렇다고)
    srf::Json a = args;
    a["by"] = "vla";
    const auto e = skill_pick_depth(handle, generation, a, result);
    return finish(e.state, e.detail);
  }
  if (command == "pick_depth") {
    const auto e = skill_pick_depth(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "approach_fine") {
    const auto e = skill_approach_fine(handle, generation, args, result);
    return finish(e.state, e.detail);
  }
  if (command == "approach") {
    const auto e = skill_approach(handle, generation, args, result);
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

  if (command == "recycle") {
    const auto e = skill_recycle(handle, generation, result);
    return finish(e.state, e.detail);
  }
  return finish("failed", "모르는 스킬: " + command);
}

MissionManager::Drive MissionManager::drive(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look,
                                      std::string& error, const srf::msgs::Point* aim) {
  for (int attempt = 0;; ++attempt) {
    const Drive d = drive_once(handle, generation, goals, look, error, aim);
    // 구석에서 앞이 막혀 (충돌 감시가 세움) 제자리였다: 뒤로 조금 빼서 돌 자리를 내고 길을 다시 낸다
    if (d != Drive::Failed || attempt >= pol_.drive.stuck_retries) return d;
    // 길 계획이 "시작이 벽 안" — 로봇 자리에 검출기가 올린 물체 keepout 구역이 걸렸다 (카메라에 안 보이는 뒤쪽 마커의 것은 검출기가 못 내린다 —
    //   seed 7 에서 50 번, 사용자 2026-12-14): 둘레 60 cm 안의 그 구역을 지우고 다시
    //   (미션이 받는 문구는 bt_navigator 의 "경로 계획 실패" 뿐이다 — planner 의 "시작이 벽 안" 은 로그에만, 그래서 이 처리가 한 번도 안 불렸다)
    if (error.find("경로 계획 실패") != std::string::npos || error.find("시작이 벽 안") != std::string::npos) {
      std::vector<std::string> near;
      try {
        const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& z : markers_.zones)
          if (z.kind == "keepout" && z.owner == "object_detector" && std::hypot(z.pose.position.x - t.x, z.pose.position.y - t.y) < 0.60) near.push_back(z.name);
      } catch (const std::exception&) {
      }
      if (near.empty()) error += " (몸이 벽에 닿는다)";  // 물체 keepout 이 아니다 — 지도 벽 팽창 안: 아래 벽 반대쪽으로 빠져나가기로
      for (const auto& name : near) {
        logger().warn("MissionManager: [주행] 시작 자리가 물체 keepout %s 에 걸렸다 → 지우고 다시", name.c_str());
        try {
          (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name});
        } catch (const std::exception&) {
        }
      }
      if (!near.empty()) {
        sim_sleep(0.5);  // costmap 이 새 구역을 받게
        error.clear();
        continue;
      }
    }
    // 몸이 지도 벽에 붙어 컨트롤러가 첫 걸음부터 거부했다 ("…벽에 닿는다" — 칸막이 옆에서 집고 넣으러 갈 때, seed 42 2026-12-13):
    //   가장 가까운 지도 벽 (40 cm 안) 의 반대쪽으로 돌아 12 cm 나간 뒤 다시. back_out 은 몸 방향으로만 물러나 옆 벽에서는 못 벗어났다
    if (error.find("벽에 닿는다") != std::string::npos) {
      std::optional<double> away;
      try {
        const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
        const double rx = tf.translation.x, ry = tf.translation.y, yaw = srf::tfmath::yaw_of(tf.rotation);
        std::lock_guard<std::mutex> lock(mutex_);
        double best = 0.40;
        for (double dx = -0.40; map_ && dx <= 0.40; dx += 0.02)
          for (double dy = -0.40; dy <= 0.40; dy += 0.02)
            if (const double r = std::hypot(dx, dy); r < best && !detector::on_floor(*map_, rx + dx, ry + dy)) best = r, away = std::remainder(std::atan2(-dy, -dx) - yaw, 2 * kPi);
        if (away) logger().warn("MissionManager: [주행] 몸이 벽에 붙었다 (%s, 벽까지 %.2f m) → 벽 반대쪽 (%.0f°) 으로 돌아 12 cm 나가 다시 (%d번째)", error.c_str(), best, *away * 180 / kPi, attempt + 1);
      } catch (const std::exception&) {
      }
      if (!away) return d;
      if (!turn(handle, generation, *away)) return alive(handle, generation) ? d : Drive::Stopped;
      for (int k = 0; alive(handle, generation) && k < 20; ++k) {
        if (const auto f = front(); f && f->x < pol_.drive.stop_x_m) break;
        base(0.06);
        sim_sleep(0.1);
      }
      base(0.0);
      error.clear();
      continue;
    }
    if (error.find("움직이지 못했다") == std::string::npos) return d;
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
  double empty_since = -1.0;  // 들고 가는 중 빈손으로 잰 첫 시각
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
  int stall_pushes = 0;  // 못 움직이고 선 채 앞 물체를 팔로 민 횟수 (교착 — 사용자 2026-12-14)
  int cleared = 0;           // 이 길에서 팔로 쳐낸 횟수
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
    // 앞을 막은 것 (지도 벽 · 회수통이 아닌 것 — 상자) 은 기다리지 않고 바로 팔로 옆으로 쳐낸다 (사용자 2026-12-13: 20 초 서 있다가 물러나기만 했다).
    //   경로는 그대로 두고 쳐낸 뒤 이어 간다. 가는 목표 물체 (aim) 자신은 쳐내지 않는다. 쥔 것은 그대로 (clear_aside 가 그리퍼를 둔다)
    if (cleared < 3) {
      if (const auto b = blocker(pol_.drive.stop_x_m); b && (!aim || std::hypot(b->map.x - aim->x, b->map.y - aim->y) > 0.12)) {
        ++cleared;
        logger().warn("MissionManager: [주행] 앞 %.2f m 를 물체가 막았다 → 바로 팔로 쳐낸다 (%d번째)", b->front.x, cleared);
        std::string why;
        if (!clear_aside(handle, generation, *b, why)) logger().warn("MissionManager: [주행] 못 쳐냈다: %s", why.c_str());
        stall_since = now();
        continue;
      }
    }
    // 못 움직이고 선 지 stall_s 의 40 % (8 s) — 교착: 앞이 물체면 팔로 민다 (세 번까지, 들고 가는 중에도). 20 s 를 다 기다려 물러나기만 했다 (사용자 2026-12-14)
    if (now() - stall_since > pol_.drive.stall_s * 0.4 && stall_pushes < 3) {
      ++stall_pushes;
      if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
        srf::msgs::Point at = *f;
        try {
          at = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, *f);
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
        if (const auto b = blocker(pol_.drive.stop_x_m + 0.05); b && (!aim || std::hypot(b->map.x - aim->x, b->map.y - aim->y) > 0.12)) {
          logger().warn("MissionManager: [주행] 못 움직이고 섰다 (교착) — 앞 %.2f m 물체를 팔로 민다 (%d번째)", b->front.x, stall_pushes);
          std::string why;
          if (!clear_aside(handle, generation, *b, why)) logger().warn("MissionManager: [주행] 못 밀었다: %s", why.c_str());
          stall_since = now();
          continue;
        }
        // 밀 것이 안 잡힌다 — 물러나 다시 붙는다
        logger().warn("MissionManager: [주행] 쳐내도 앞 %.2f m 가 막혔다 → 물러나 다시", f->x);
        back_out(handle, generation, pol_.drive.wall_backoff_m);
        cleared = 0;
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
    if (carrying_) {  // 들고 가는 중: 걸음마다 아직 쥐고 있나 (v1 still_holding) — 빈손이 1 s 넘게 이어져야 떨어뜨린 것
      //   (한 번 잰 전류 0 으로 떨어뜨렸다 하고 넣기를 그만둬, 쥔 종이팩을 든 채 형태 스캔을 했다 — 사용자 2026-12-14. 연성 물품은 닿음이 잠깐씩 끊긴다)
      std::string why;
      const auto held = holding(why);
      if (!held || *held) empty_since = -1.0;
      else if (empty_since < 0.0) empty_since = now();
      if (empty_since >= 0.0 && now() - empty_since > 1.0) {
        (void)nav->cancel();
        error = "들고 가다 떨어뜨렸다 (" + why + ")";
        logger().warn("MissionManager: %s → 서서 차체 위를 쓸어 낸다 (상판에 떨어졌으면 바닥으로 — 분리수거가 가까운 마커로 다시 간다)", error.c_str());
        base(0.0);
        clear_deck(handle, generation);  // 상판에 실린 캔을 210 s 싣고 다니다 회수통 앞에 떨궈 못 찾았다 (사용자 2026-12-14)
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

MissionManager::Drive MissionManager::look_around(Handle& handle, int generation, std::string& error, const std::function<bool()>& stop) {
  const auto seen = [&] {
    if (stop) return stop();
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
  // 깊이 (손끝 둘레 5 cm 의 점 수): 손끝이 바닥 위로 올라와 있는데 점이 보이면 아직 쥐고 있다 — 전류가 잠깐 0 이어도 (연성 물품은 닿음이 끊긴다,
  //   그걸로 떨어뜨렸다 하고 넣기를 그만뒀다 — 사용자 2026-12-14). 점 0 은 빈손의 증거로 안 쓴다 (쥐고 16 cm 들었는데 0 점이라 놓았다 — 그리퍼 마스크에 가린다, 2026-12-13)
  int points = -1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (now() - held_at_ < 1.0) points = held_points_;
  }
  double tip_up = -1.0;
  try {
    tip_up = tf_buffer_.lookup_transform("base_footprint", "end_effector_link").transform.translation.z;
  } catch (const std::exception&) {
  }
  const bool seen = points >= 10 && tip_up > 0.08;
  if (points >= 0) why += " · 깊이 점 " + std::to_string(points) + (tip_up > 0.08 ? " (손끝 바닥 위 " + std::to_string(static_cast<int>(tip_up * 100)) + " cm)" : "");
  // 전류가 있으면 전류로 (얇은 것을 쥐면 끝까지 닫혀도 누르고 있다) — 전류가 없어도 깊이로 보이면 쥐고 있다. 전류를 모르면 끝까지 닫혔나로
  if (!std::isnan(current)) {
    if (current < pol_.pick.hold_current_a && seen) why += " → 전류는 없지만 깊이로 보인다";
    return current >= pol_.pick.hold_current_a || seen;
  }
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
  // 집은 자리 앞이 붙어 있으면: 지도 벽이 아닌 물체 (상자) 면 팔로 옆으로 치우고 (쥔 것은 그대로), 벽이면 25 cm 물러나서 간다 (사용자 2026-12-13: 상자니까 치우고 진행)
  if (const auto f = front(); f && f->x < pol_.drive.stop_x_m + 0.05) {
    if (const auto b = blocker(pol_.drive.stop_x_m + 0.05)) {
      logger().info("MissionManager: [넣기] 앞 %.2f m 를 물체가 막았다 → 팔로 치우고 간다", f->x);
      std::string why;
      if (!clear_aside(handle, generation, *b, why)) logger().warn("MissionManager: [넣기] 못 치웠다 (%s) — 그대로 간다", why.c_str());
    } else {
      logger().info("MissionManager: [넣기] 앞 %.2f m 가 벽이다 → 25 cm 물러나서 간다", f->x);
      back_out(handle, generation, 0.25);
    }
  }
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
  // 앞면까지 거리 (몸 기준 x): 라이다 앞 점. 쥔 물체 (서 있는 페트 18 cm) 가 라이다 높이 (13 cm) 를 정면에서 가리면 앞 점이 안 나와
  //   "앞면을 라이다로 못 찾았다" 로 4 번 실패했다 (seed 42, 2026-12-13) → 그때는 지도의 회수통 구역 (bin zone) 과 TF 로 앞면을 계산한다
  const auto gap = [&]() -> std::optional<srf::msgs::Point> {
    if (const auto f = front(); f && f->x > 0.10) return f;  // 0.10 안은 쥔 물체 자신
    if (!bin) return std::nullopt;
    try {
      const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), bin->pose.position);
      return srf::msgs::Point{b.x - bin->size.x / 2.0, b.y, 0.0};  // 통 가운데 − 반 길이 = 앞면 (몸 앞으로 들어간다)
    } catch (const std::exception&) {
      return std::nullopt;
    }
  };
  for (int k = 0; k < 100 && alive(handle, generation); ++k) {
    const auto f = gap();
    if (!f || f->x <= pol_.deliver.bin_stop_m) break;
    base(0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  if (!alive(handle, generation)) {
    error = "중지";
    return false;
  }
  const auto f = gap();
  if (!f || f->x > pol_.deliver.bin_stop_m + 0.08) {
    error = category + " 회수통 앞면을 못 찾았다 (라이다 · 지도 모두)";
    return false;
  }
  logger().info("MissionManager: [넣기] 통 앞면 %.2f m (%s)", f->x, front() && front()->x > 0.10 ? "라이다" : "지도 · TF — 쥔 것이 라이다를 가렸다");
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
      clear_deck(handle, generation);  // 상판에 떨어졌으면 바닥으로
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
    // 회수통 (지도 bin 구역 둘레 10 cm) 은 치울 물체가 아니다 — 회수통 앞에서 회수통을 쥔 손으로 쳐내 캔을 떨어뜨렸다 (사용자 2026-12-13)
    for (const auto& z : markers_.zones) {
      if (z.kind != "bin") continue;
      const double yaw = srf::tfmath::yaw_of(z.pose.orientation), dx = at.x - z.pose.position.x, dy = at.y - z.pose.position.y;
      if (std::abs(std::cos(yaw) * dx + std::sin(yaw) * dy) <= z.size.x / 2 + 0.10 && std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) <= z.size.y / 2 + 0.10) return std::nullopt;
    }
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

bool MissionManager::arm(Handle& handle, int generation, srf::msgs::moveit::MoveGroupGoal goal, std::string& error, const std::function<bool()>& stop) {
  // 관절 목표는 한계 안으로 (재 둔 관절 값이 한계를 조금 넘으면 MoveIt 이 거부했다 — 집기 닫기)
  for (std::size_t i = 0; i < goal.joint_goal.size() && i < 4; ++i) goal.joint_goal[i] = std::clamp(goal.joint_goal[i], kArmLower[i] + 1e-4, kArmUpper[i] - 1e-4);
  // 들고 가는 중 (carrying_) 의 팔 동작 — 밀쳐내기 등 — 은 그리퍼를 닫힘으로 고정하고 느리게: 그리퍼 목표 없음 (-1) 이면 풀려 쥔 캔이 빠졌다 (넣으러 가다 쳐내기, 사용자 2026-12-13)
  if (carrying_) {
    if (goal.grip < -0.5) goal.grip = pol_.pick.grip_closed;
    goal.speed = std::min(goal.speed, pol_.pick.arm_sweep * 0.5);
  }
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
    if (stop && stop()) {  // 부른 쪽이 멈추라 했다 (스캔 중 대상 마커가 찍혔다)
      (void)h->cancel();
      error = "멈춤";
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
  if (!on && skills_.running("drive_track")) return;  // 주행 트래킹이 켜 둔 것은 끄지 않는다
  if (!on && skills_.running("recycle") && !recycle_ending_) return;  // 분리수거가 처음부터 켜 둔 것도 (단계 스킬이 끝나며 끄지 않게, 사용자 2026-12-14)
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
