// 다가가기 스킬 (바퀴 · 팔 · 카메라, 사용자 2026-12-13): 3D 형태 마커 (shape_*) 중 내 자리에서 가장 가까운 것 (또는 {"target": 이름}) 으로 간다.
//   설 자리: 마커의 긴 축 (상자 안의 선) 을 따라 바라보는 방향 — 로봇이 보면 물체가 세로로 놓인다 (손가락이 몸 옆으로 닫혀 폭을 가로질러 쥔다).
//   긴 축의 두 끝 중 둘레가 더 넓은 쪽 (지도 벽까지 거리) 을 고른다. 서 있는 것 (긴 축 없음) 은 8 방향 중 가장 넓은 쪽.
//   물체 가운데가 몸 정면 lockon.pick_x_m 에 오게 선다. 길은 nav_cell (drive), 가는 동안 고개는 그 마커 쪽 (lock on)
#include <algorithm>
#include <cmath>
#include <map>
#include <cstdio>
#include <cstdlib>

#include "nodes/detect/object_marks.hpp"
#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

// lock on 한 형태 마커 (locked) — 없으면 이름 (wanted) · 가장 가까운 형태 마커
std::optional<srf::msgs::MapMarker> MissionManager::lock_target(const std::string& wanted) {
  std::optional<srf::msgs::MapMarker> best;
  srf::msgs::Point me{};
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    me = {t.x, t.y, 0.0};
  } catch (const std::exception&) {
  }
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    if (m.name.rfind("shape_", 0) != 0) continue;
    if (std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "locked" && kv.value == "yes"; })) return m;
    const auto d = [&](const srf::msgs::MapMarker& k) { return std::hypot(k.pose.position.x - me.x, k.pose.position.y - me.y); };
    if ((!wanted.empty() && m.name == wanted) || (wanted.empty() && (!best || d(m) < d(*best)))) best = m;
  }
  return best;
}

// 투명 페트 가운데: 깊이 가운데 (near, base_link) 15 cm 안의 YOLO 페트 검출 상자 가운데 (base_bbox) — 깊이는 끝 조각만 나와 가운데가 8 cm 틀렸다 (사용자 2026-12-14)
std::optional<srf::msgs::Point> MissionManager::pet_center(const srf::msgs::Point& near) {
  std::lock_guard<std::mutex> lock(mutex_);
  std::optional<srf::msgs::Point> best;
  double best_d = 0.15;
  for (const auto& o : seen_)
    if (o.category == "pet" && o.base_bbox)
      if (const double d = std::hypot(o.base_bbox->x - near.x, o.base_bbox->y - near.y); d < best_d) best_d = d, best = o.base_bbox;
  return best;
}

std::optional<detector::FoundObject> MissionManager::live_shape(Handle& handle, int generation, const srf::msgs::Point& near) {
  // 검출기가 매 장 낸 덩어리 (object_detector/shapes) 중 lock on 한 마커 번호와 같은 것 — 지금 깊이 그대로 (마커는 여러 장을 모아 번질 수 있다:
  //   번진 마커 가운데 15 cm 안에서 찾다가 진짜 덩어리를 못 찾아 마커 값으로 허공을 쥐었다, 사용자 2026-12-13). 번호가 없으면 마커 가까운 것 (30 cm 안)
  std::string locked;
  if (const auto t = lock_target("")) locked = t->name;
  const std::int64_t want = locked.rfind("shape_", 0) == 0 ? std::atoll(locked.c_str() + 6) : -1;
  std::int64_t seq = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    seq = shapes_seq_;
  }
  srf::Json report;
  for (int k = 0; k < 40 && alive(handle, generation); ++k) {  // 새 장 (2 s 까지 — 로봇 시간)
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (shapes_seq_ > seq) {
        report = shapes_report_;
        break;
      }
    }
    sim_sleep(0.05);
  }
  if (!report["shapes"].is_array()) return std::nullopt;
  srf::msgs::Transform map_from_base;
  try {
    map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  std::optional<detector::FoundObject> best, mine;
  double best_d = 0.30;
  for (const auto& sh : report["shapes"].as_array()) {
    if (!sh["base"].is_array() || sh["rejected"].is_string()) continue;
    detector::FoundObject f;
    const auto& b = sh["base"].as_array();
    f.center = {b[0].as_double(), b[1].as_double(), b[2].as_double()};
    const auto& z = sh["size"].as_array();
    f.footprint = {z[1].as_double(), z[0].as_double()};
    f.height = z[2].as_double();
    f.axis_yaw = sh["axis"].as_double();
    f.elongation = sh["elongation"].as_double(1.0);
    // 보이는 겉면 보정: 깊이는 카메라 쪽 겉면만 보여 점들의 가운데가 실제 중심보다 카메라 쪽으로 치우친다 (누운 캔 2.3 cm 앞을 쥐어 손가락이 한쪽에 걸렸다,
    //   진실값과 맞춤 2026-12-13) → 카메라에서 먼 쪽 (바닥 위 방향) 으로 반지름 × 0.85 (누운 것은 높이 / 2, 선 것은 짧은 폭 / 2)
    try {
      const auto cam = tf_buffer_.lookup_transform("base_link", "camera_depth_optical_frame").transform.translation;
      const double vx = f.center.x - cam.x, vy = f.center.y - cam.y, n = std::hypot(vx, vy);
      const bool lying = f.height <= f.footprint[1] || f.height <= pol_.pick.standing_top_m;  // 8 cm 아래는 누운 것 (서 있는 물품은 10 cm 넘는다)
      const double shift = 0.85 * (lying ? f.height : f.footprint[0]) / 2.0;
      if (n > 1e-3) f.center.x += shift * vx / n, f.center.y += shift * vy / n;
    } catch (const std::exception&) {
    }
    if (sh["id"].is_number() && sh["id"].as_int() == want) {  // lock on 한 것 — 여러 조각이면 검출기가 모아 다시 잰 것 (merged) 을 먼저
      if (sh["merged"].as_bool(false)) return f;
      if (!mine) mine = f;
      continue;
    }
    const auto w = srf::tfmath::apply(map_from_base, srf::msgs::Point{f.center.x, f.center.y, f.center.z});
    if (const double d = std::hypot(w.x - near.x, w.y - near.y); d < best_d) best_d = d, best = f;
  }
  return mine ? mine : best;
}

MissionManager::SkillEnd MissionManager::skill_approach(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  publish_status("running", "approach", "다가가기");
  shape_watch(true);  // 형태 감지를 켜 둔다 — 마커 · 이 장의 덩어리 (지금 깊이) 가 나온다
  srf::msgs::Pose2D robot;
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
  } catch (const std::exception& e) {
    return {"failed", std::string("로봇 위치가 없다: ") + e.what()};
  }
  // 1) 대상: 이름이 있으면 그것, 없으면 가장 가까운 형태 마커
  const std::string wanted = args["target"].as_string();
  std::optional<srf::msgs::MapMarker> target;
  std::optional<srf::msgs::OccupancyGrid> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    map = map_;
    for (const auto& m : markers_.markers) {
      if (m.name.rfind("shape_", 0) != 0 || (!wanted.empty() && m.name != wanted)) continue;
      // YOLO 가 상자로 센 형태 마커는 대상이 아니다 (사용자 2026-12-14) — 이름으로 고른 것은 그대로
      if (wanted.empty() && std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "class" && kv.value == "box"; })) continue;
      const auto d = [&](const srf::msgs::MapMarker& k) { return std::hypot(k.pose.position.x - robot.x, k.pose.position.y - robot.y); };
      if (!target || d(m) < d(*target)) target = m;
    }
  }
  if (!target) return {"failed", wanted.empty() ? "형태 마커가 없다 (형태 감지 · 스캔으로 먼저 찍는다)" : "형태 마커가 없다: " + wanted};
  const std::string name = target->name;
  const auto& c = target->pose.position;
  const double axis = srf::tfmath::yaw_of(target->pose.orientation);  // 긴 축 (scale.x 방향)
  const bool standing = std::any_of(target->properties.begin(), target->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
  set_phase("다가가기", name);
  try {  // lock on — 마커가 진한 색 · locked 로 보이고, 크기가 바뀌어 합쳐져도 검출기가 넘겨받는다
    (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_lock", srf::msgs::String{"{\"name\":\"" + name + "\"}"});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: [다가가기] lock on 실패: %s", e.what());
  }
  // 2) 설 자리 후보: 긴 축의 두 끝 (서 있는 것은 8 방향). 그 자리의 둘레 넓이 = 가장 가까운 지도 벽까지 거리 (40 cm 까지 본다)
  const double stand = pol_.lockon.pick_x_m;
  const auto room = [&](double x, double y) {
    if (!map) return 0.0;
    if (!detector::on_floor(*map, x, y)) return -1.0;  // 벽 속
    double best = 0.40;
    for (double dx = -0.40; dx <= 0.40; dx += 0.02)
      for (double dy = -0.40; dy <= 0.40; dy += 0.02)
        if (const double r = std::hypot(dx, dy); r < best && !detector::on_floor(*map, x + dx, y + dy)) best = r;
    return best;
  };
  std::vector<double> headings;  // 로봇이 바라볼 방향 (map)
  if (standing)
    for (int k = 0; k < 8; ++k) headings.push_back(k * kPi / 4);
  else
    headings = {axis, axis + kPi};
  srf::msgs::Pose2D goal;
  double best_room = -1e9, best_score = -1e9;
  std::vector<std::pair<double, srf::msgs::Pose2D>> ranked;  // 점수 순 후보 — 길이 안 나오면 다음 후보 (벽 옆, 사용자 2026-12-14)
  auto candidates = srf::Json::array();
  // 지금 자리에서 그 후보까지 곧게 가는 길이 물체 (반지름 + 12 cm) 를 지나면 뒤로 미룬다 — 누운 캔은 라이다보다 낮아, 반대편 자리로 가는 길이 캔 위를 지나
  //   몸으로 밀고 다녔다 (캔 마커가 40 cm 씩 옮겨 가며 lock on 이 세 번 풀렸다, 사용자 2026-12-14)
  srf::msgs::Point me{c.x, c.y, 0.0};
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
    me = {t.x, t.y, 0.0};
  } catch (const std::exception&) {
  }
  const double body_r = std::max(target->scale.x, target->scale.y) / 2.0 + 0.12;
  const auto crosses = [&](double x, double y) {  // 선분 me → (x, y) 와 물체 가운데 거리 < body_r
    const double vx = x - me.x, vy = y - me.y, l2 = vx * vx + vy * vy;
    const double t = l2 > 1e-9 ? std::clamp(((c.x - me.x) * vx + (c.y - me.y) * vy) / l2, 0.0, 1.0) : 0.0;
    return std::hypot(me.x + t * vx - c.x, me.y + t * vy - c.y) < body_r;
  };
  for (const double h : headings) {
    const double x = c.x - stand * std::cos(h), y = c.y - stand * std::sin(h);
    const double r = room(x, y);
    const bool cross = r >= 0 && crosses(x, y);
    const double score = r - (cross ? 1.0 : 0.0);
    char text[120];
    std::snprintf(text, sizeof(text), "(%.2f, %.2f) 방향 %.0f° 둘레 %.0f cm%s", x, y, std::remainder(h, 2 * kPi) * 180 / kPi, r * 100, cross ? " · 가는 길이 물체를 지난다" : "");
    candidates.push(std::string(text));
    if (score > best_score) best_score = score, best_room = r, goal = {x, y, h};
    if (r >= 0) ranked.push_back({score, {x, y, h}});
  }
  std::sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
  logger().info("MissionManager: [다가가기] %s (%.2f, %.2f) %s 긴 축 %.0f° — 설 자리 후보 %zu 곳 중 둘레가 가장 넓은 (%.2f, %.2f) 방향 %.0f° (%.0f cm)", name.c_str(), c.x, c.y,
                standing ? "서 있다" : "누웠다", axis * 180 / kPi, headings.size(), goal.x, goal.y, std::remainder(goal.theta, 2 * kPi) * 180 / kPi, best_room * 100);
  result["target"] = name;
  result["candidates"] = candidates;
  if (best_room < 0) return {"failed", name + " 둘레에 설 자리가 없다 (후보가 모두 벽 속)"};
  // 3) nav_cell 로 간다 — 가는 동안 고개는 그 마커 쪽 (lock on)
  std::string error;
  // 마지막 15 cm 는 물체를 마주 보고 곧게 들어간다 — 먼저 그 방향 15 cm 뒤 자리 (벽 속이면 바로). 길이 안 나오면 (경로 계획 실패) 다음 후보
  Drive d = Drive::Failed;
  for (const auto& [score, cand] : ranked) {
    goal = cand;
    std::vector<srf::msgs::Pose2D> path{goal};
    if (const double px = goal.x - 0.15 * std::cos(goal.theta), py = goal.y - 0.15 * std::sin(goal.theta); room(px, py) >= 0 && !crosses(px, py)) path.insert(path.begin(), {px, py, goal.theta});
    error.clear();
    d = drive(handle, generation, path, false, error, &c);
    if (d == Drive::Arrived || !alive(handle, generation) || error.find("경로 계획 실패") == std::string::npos) break;
    logger().warn("MissionManager: [다가가기] (%.2f, %.2f) 방향 %.0f° 로 길이 안 나온다 → 다음 후보", goal.x, goal.y, std::remainder(goal.theta, 2 * kPi) * 180 / kPi);
  }
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf), c);
    result["front_cm"] = std::round(b.x * 1000) / 10.0;
    result["side_cm"] = std::round(b.y * 1000) / 10.0;
    logger().info("MissionManager: [다가가기] %s 도착 — 물체 몸 앞 (%.1f, %.1f) cm, 긴 축 어긋남 %.0f°", name.c_str(), b.x * 100, b.y * 100,
                  std::remainder(axis - srf::tfmath::yaw_of(tf.rotation), kPi) * 180 / kPi);
  } catch (const std::exception&) {
  }
  if (d == Drive::Stopped) return {"stopped", "다가가기: 중지"};
  if (d != Drive::Arrived) return {"failed", "다가가기: " + error};
  return {"done", name + " 앞에 섰다"};
}

// 3D lockon 마커 접근 (depth) (바퀴 · 팔 · 카메라, 사용자 2026-12-13): 다가간 뒤부터는 깊이만 본다 (팔은 형태 보기 자세 — 위에서 내려다본다) — lock on 한 형태 마커 (locked) 를 다시 읽으며
//   그 물체를 쥘 손끝 (쥘 높이 · 그 위 pre_grasp) 에 IK 가 나오고, 누운 것은 긴 축이 몸 앞과 10° 안이 될 때까지 몸을 조금씩 옮긴다 (10 번까지).
//   한 번: 설 자리 (긴 축 끝, 물체 가운데가 몸 정면 lockon.pick_x_m) 를 새 마커로 다시 구해 → 그쪽으로 돌고 (뒤면 반대로) → 가고 · 물러나고 → 방향을 맞춘다
MissionManager::SkillEnd MissionManager::skill_approach_fine(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  publish_status("running", "approach_fine", "3D lockon 마커 접근 (depth)");
  shape_watch(true);  // 이 장의 덩어리 (지금 깊이) 가 나와야 한다
  // 접근하는 동안 YOLO 로 종류를 센다 (사용자 2026-12-13): 잴 때마다 물체 20 cm 안에 나온 종류 한 표 — 안 잡힌 번은 건너뛴다.
  //   2 표 이상 · 2 등보다 많으면 그 종류를 lock on 마커에 class 로 적는다 (1 등이 바뀌면 다시). 끝나면 YOLO 는 처음 상태로
  set_watch(true);
  struct WatchOff {
    MissionManager& self;
    ~WatchOff() { self.set_watch(false); }  // 다른 스킬 (주행 트래킹) 이 켜 둔 것은 set_watch 가 안 끈다
  } watch_off{*this};
  std::map<std::string, int> votes;
  std::string written;  // 마커에 적은 종류
  const auto vote = [&](const std::string& shape, const srf::msgs::Point& at_base) {
    std::string seen;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      double best = pol_.lockon.near_vote_m;
      for (const auto& o : seen_)
        if (const double d = std::hypot(o.base.x - at_base.x, o.base.y - at_base.y); o.has_base && d < best) best = d, seen = o.category == "obstacle" ? "box" : o.category;
    }
    if (seen.empty()) return;
    ++votes[seen];
    std::string top;
    int first = 0, second = 0;
    for (const auto& [c, v] : votes) {
      if (v > first) second = first, first = v, top = c;
      else if (v > second) second = v;
    }
    logger().info("MissionManager: [3D lockon 접근] YOLO → %s (1 등 %s %d 표 · 2 등 %d 표)", seen.c_str(), top.c_str(), first, second);
    if (first < 2 || first <= second || top == written) return;
    try {
      (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/set_shape_class", srf::msgs::String{"{\"name\":\"" + shape + "\",\"class\":\"" + top + "\"}"});
      written = top;
      logger().info("MissionManager: [3D lockon 접근] %s 의 종류를 %s 로 적었다", shape.c_str(), top.c_str());
    } catch (const std::exception& e) {
      logger().warn("MissionManager: [3D lockon 접근] 종류를 못 적었다: %s", e.what());
    }
  };
  const auto tally = [&] {
    auto j = srf::Json::object();
    for (const auto& [c, v] : votes) j[c] = v;
    return j;
  };
  const std::string wanted = args["target"].as_string();
  const auto locked = [&] { return lock_target(wanted); };
  double stand = pol_.lockon.pick_x_m;  // 설 거리 — 그 물체를 IK 로 쥘 수 있는 거리 중 기본 (pick_x_m) 에 가장 가까운 것 (매번 다시)
  // 마지막으로 본 lock on 물체 자리 (map) — 마커가 지워지면 (몸에 가려 · 바짝 붙어) 물러나 그 둘레 20 cm 의 형태 마커를 다시 lock on 한다
  std::optional<srf::msgs::Point> last_at;
  if (args["x"].is_number() && args["y"].is_number()) last_at = srf::msgs::Point{args["x"].as_double(), args["y"].as_double(), 0.0};
  const auto& k = pol_.pick;
  // 회전이 막히면 (몸이 벽 · 상자에 걸려 충돌 감시가 세움 — 10 s 에 38°) 10 cm 물러나 남은 만큼 한 번 더 (사용자 2026-12-14)
  const auto turn_to = [&](double rad) {
    if (std::abs(rad) <= 0.05) return true;
    double before = 0.0;
    try {
      before = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    if (turn(handle, generation, rad, std::abs(rad) > 0.6 ? 1.0 : 0.3)) return true;
    if (!alive(handle, generation)) return false;
    logger().warn("MissionManager: [3D lockon 접근] 회전이 막혔다 → 10 cm 물러나 다시");
    back_out(handle, generation, 0.10);
    double now_yaw = before;
    try {
      now_yaw = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    } catch (const std::exception&) {
    }
    const double left = std::remainder(rad - std::remainder(now_yaw - before, 2 * kPi), 2 * kPi);
    return std::abs(left) <= 0.05 || turn(handle, generation, left, std::abs(left) > 0.6 ? 1.0 : 0.3);
  };
  std::optional<srf::msgs::Point> aim_map;  // lock on 물체 가운데 (map) — 앞을 막은 것이 그것이면 쳐내지 않는다
  int pushed = 0;                          // 이 접근에서 앞을 막은 것을 팔로 쳐낸 횟수
  const auto forward = [&](double meters) {  // 앞 라이다를 보며 — 남은 거리 + 몸 앞 끝 8 cm 보다 가까운 것 (가는 물체 자신은 빼고) 이 있으면 선다
    const int steps = static_cast<int>(meters / 0.006);
    for (int i = 0; alive(handle, generation) && i < steps; ++i) {
      const auto f = front();
      // 앞 점이 lock on 물체 자신 (그 가운데 10 cm 안) 이면 막은 것이 아니다 — 정면 (좌우 4 cm) 만 빼서, 비스듬히 옆걸음할 때 물체를 장애물로 보고
      //   몇 cm 만 가고 섰다 (좌우 −15 → −4 cm 에 다섯 번, 사용자 2026-12-14)
      bool self = f && std::abs(f->y) <= 0.04;
      if (f && aim_map) try {
          const auto a = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), *aim_map);
          self = self || std::hypot(f->x - a.x, f->y - a.y) < 0.10;
        } catch (const std::exception&) {
        }
      if (f && f->x < (steps - i) * 0.006 + 0.08 && !self) {
        // lock on 물체가 아닌 것 (상자) 이 막았다 — 팔로 쳐내고 이어 간다 (두 번까지, 사용자 2026-12-14). 다가가기 (drive) 와 같은 clear_aside
        if (pushed < 2) {
          if (const auto b = blocker(pol_.drive.stop_x_m + 0.05); b && (!aim_map || std::hypot(b->map.x - aim_map->x, b->map.y - aim_map->y) > 0.12)) {
            ++pushed;
            base(0.0);
            logger().warn("MissionManager: [3D lockon 접근] 앞 %.2f m 를 다른 물체가 막았다 → 팔로 쳐낸다 (%d번째)", b->front.x, pushed);
            std::string why;
            if (!clear_aside(handle, generation, *b, why)) logger().warn("MissionManager: [3D lockon 접근] 못 쳐냈다: %s", why.c_str());
            break;  // 다음 번에 형태 보기 자세로 다시 재고 간다
          }
        }
        break;
      }
      base(0.06);
      sim_sleep(0.1);
    }
    base(0.0);
  };
  // 팔은 형태 보기 자세 (스캔의 마지막 — 위에서 내려다본다, 사용자 2026-12-13), joint1 만 lock on 마커 쪽 — 접근하는 동안 물체가 화면에 들게
  const auto look = [&]() {
    const auto t = locked();
    if (!t) return;
    try {
      const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), t->pose.position);
      srf::msgs::moveit::MoveGroupGoal goal;
      goal.joint_goal = {std::clamp(std::atan2(b.y, b.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad), pose("shape_look")[1], pose("shape_look")[2], pose("shape_look")[3]};
      goal.grip = pol_.pick.grip_open;
      goal.speed = pol_.search.look_speed;
      goal.cartesian = false;
      std::string why;
      if (!arm(handle, generation, goal, why)) logger().warn("MissionManager: [3D lockon 접근] 형태 보기 자세로 못 갔다: %s", why.c_str());
    } catch (const std::exception&) {
    }
  };
  auto tries = srf::Json::array();
  for (int i = 0; i < 10 && alive(handle, generation); ++i) {
    look();
    sim_sleep(0.5);  // 깊이 몇 장으로 마커가 다시 재지게 (로봇 시간)
    auto m = locked();
    if (m && !std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "locked" && kv.value == "yes"; }) && last_at &&
        std::hypot(m->pose.position.x - last_at->x, m->pose.position.y - last_at->y) > 0.20)
      m.reset();  // lock on 이 없어 가장 가까운 것을 받았는데 그 물체가 아니다
    if (!m && last_at) {
      // 마커가 지워졌다 (다가가기가 몸 앞 6.5 cm 까지 붙어 몸 영역에 들어가 깊이에서 빠졌다 — seed 42 2026-12-14): 15 cm 물러나 다시 보고, 그 자리 20 cm 안 형태 마커를 lock on
      logger().warn("MissionManager: [3D lockon 접근] lock on 마커가 없다 → 15 cm 물러나 (%.2f, %.2f) 둘레를 다시 본다", last_at->x, last_at->y);
      back_out(handle, generation, 0.15);
      look();
      sim_sleep(1.0);
      std::optional<srf::msgs::MapMarker> near;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& c : markers_.markers)
          if (c.name.rfind("shape_", 0) == 0 && std::hypot(c.pose.position.x - last_at->x, c.pose.position.y - last_at->y) < 0.20 &&
              (!near || std::hypot(c.pose.position.x - last_at->x, c.pose.position.y - last_at->y) < std::hypot(near->pose.position.x - last_at->x, near->pose.position.y - last_at->y)))
            near = c;
      }
      if (near) {
        (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_lock", srf::msgs::String{"{\"name\":\"" + near->name + "\"}"});
        logger().info("MissionManager: [3D lockon 접근] %s 를 다시 lock on", near->name.c_str());
        m = near;
      }
    }
    if (!m) return {"failed", "lock on 한 형태 마커가 없다 (먼저 '3D 마커 중 가까운 곳으로 접근')"};
    last_at = m->pose.position;
    srf::msgs::Pose2D robot;
    srf::msgs::Point b;
    double floor_z = 0.0;
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
      b = srf::tfmath::apply(srf::tfmath::inverse(tf), m->pose.position);
      floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception& e) {
      return {"failed", std::string("TF: ") + e.what()};
    }
    // 쥘 자리는 지금 깊이 한 장으로 (마커는 lock on — 어느 물체인지만): 가운데 · 윗면 높이 · 긴 축. 깊이로 못 잡으면 마커로
    bool standing = std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
    double top = m->scale.z, axis = srf::tfmath::yaw_of(m->pose.orientation);
    const auto live = live_shape(handle, generation, m->pose.position);
    if (live) {
      const srf::msgs::Point marker_b = b;
      b = {live->center.x, live->center.y, live->center.z}, top = live->height, standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
      if (live->elongation >= 1.3) axis = live->axis_yaw + robot.theta;
      logger().info("MissionManager: [3D lockon 접근] 지금 깊이: 몸 앞 (%.1f, %.1f) cm · 높이 %.1f cm · 길쭉함 %.1f — 마커와 (%+.1f, %+.1f) cm", b.x * 100, b.y * 100, top * 100, live->elongation,
                    (b.x - marker_b.x) * 100, (b.y - marker_b.y) * 100);
    } else {
      logger().warn("MissionManager: [3D lockon 접근] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", m->name.c_str());
    }
    if (std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "class" && kv.value == "pet"; }) || written == "pet")
      if (const auto pc = pet_center(b)) {  // 투명 페트: 가운데는 YOLO 상자로
        logger().info("MissionManager: [3D lockon 접근] 페트 가운데를 YOLO 상자로: 몸 앞 (%.1f, %.1f) cm (깊이와 %+.1f, %+.1f cm)", pc->x * 100, pc->y * 100, (pc->x - b.x) * 100, (pc->y - b.y) * 100);
        b.x = pc->x, b.y = pc->y;
      }
    const double z = floor_z + (standing ? std::min(k.standing_max_z_m, std::max(top / 2.0, top - k.standing_grip_below_m)) : std::clamp(top * 0.3, k.lie_z_min_m, k.lie_z_max_m));
    const double pitch = (standing ? k.wrist_standing_deg : k.wrist_lying_deg) * kPi / 180.0;
    const bool ik = grasp_reaches(b.x, b.y, z, k.pre_grasp_m, pitch * 180.0 / kPi, floor_z);  // 집기 (arm_to) 와 같이 선호 손목 둘레 각도 다
    // 긴 축 − 그리퍼 방향 (π 주기): 집을 때 그리퍼는 어깨 (joint1) 에서 물체 쪽을 본다 — 몸 방향으로 재면 옆에 있는 물체 (몸 앞 17, 19 cm) 가
    //   그리퍼로는 맞는데 −10 ~ −15° 로 "안 맞다" 가 되어 9 번 움직였다 (사용자 2026-12-14)
    const double off = standing ? 0.0 : std::remainder(axis - (robot.theta + std::atan2(b.y, b.x + kArmYawX)), kPi);
    char text[160];
    std::snprintf(text, sizeof(text), "%d: %s 몸 앞 (%.1f, %.1f) cm · 긴 축 %.0f° · IK %s", i + 1, m->name.c_str(), b.x * 100, b.y * 100, off * 180 / kPi, ik ? "됨" : "안 됨");
    tries.push(std::string(text));
    logger().info("MissionManager: [3D lockon 접근] %s", text);
    vote(m->name, b);
    if (ik && std::abs(off) < 0.17) {
      // 섰는데 종류를 아직 못 정했으면 그 자리에서 몇 장 더 본다 (최대 6 장 — 바로 서면 한 표뿐이다)
      for (int extra = 0; written.empty() && extra < 6 && alive(handle, generation); ++extra) {
        sim_sleep(0.4);
        vote(m->name, b);
      }
      result["tries"] = tries;
      result["target"] = m->name;
      result["votes"] = tally();
      result["class"] = written;
      return {"done", m->name + " 를 쥘 수 있는 자리 (IK 됨) — " + std::to_string(i + 1) + " 번"};
    }
    // 설 자리를 새 마커로: 누운 것은 긴 축의 두 끝 중 몸 방향에 가까운 쪽, 서 있는 것은 지금 쪽에서
    const double h = standing ? robot.theta + std::atan2(b.y, b.x)
                              : (std::abs(std::remainder(axis - robot.theta, 2 * kPi)) <= kPi / 2 ? axis : axis + kPi);
    const auto c_map = srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, b);  // 물체 가운데 (지금 깊이, map)
    aim_map = c_map;
    // 설 거리: 몸 앞 12 ~ 32 cm 중 이 물체 (높이 · 손목) 를 IK 로 쥘 수 있는 거리, 기본 (pick_x_m) 에 가장 가까운 것 (사용자 2026-12-14).
    //   고정 거리에서 "2 cm 더 다가선다" 는 키 큰 선 페트 (17 cm) 를 14 cm 까지 붙여 팔이 못 접혀 IK 가 영영 안 나왔다 — 키 큰 것은 더 떨어져야 한다
    if (!ik) {
      std::optional<double> fit;
      for (double s = 0.12; s <= 0.3201; s += 0.01)
        if (grasp_reaches(s, 0.0, z, k.pre_grasp_m, pitch * 180.0 / kPi, floor_z) && (!fit || std::abs(s - pol_.lockon.pick_x_m) < std::abs(*fit - pol_.lockon.pick_x_m)))
          fit = s;
      if (fit && std::abs(*fit - stand) > 0.005) logger().info("MissionManager: [3D lockon 접근] 이 높이 (손끝 바닥 위 %.0f cm) 는 몸 앞 %.0f cm 에서 IK 가 나온다 → 거기 선다", (z - floor_z) * 100, *fit * 100);
      if (fit) stand = *fit;
    }
    // 멀리서 정렬하고, 맞으면 그때 곧게 들어간다 (사용자 2026-12-14 — 물체 바로 앞에서 돌고 움직이다 몸으로 쳐 방향이 바뀌었다):
    //   긴 축이 그리퍼 방향과 10° 안이 아니면 설 거리 + 12 cm 자리에서 맞추고, 맞으면 그 방향 그대로 앞으로만 설 거리까지
    const bool aligned = std::abs(off) < 0.17;
    const double go = aligned ? stand : stand + 0.12;
    if (!aligned && std::hypot(b.x, b.y) < 0.25) {  // 가까이서는 돌지 않는다 — 먼저 물러난다
      logger().info("MissionManager: [3D lockon 접근] 가깝고 (%.0f cm) 안 맞다 → 물러나 %.0f cm 에서 맞춘다", std::hypot(b.x, b.y) * 100, go * 100);
      back_out(handle, generation, std::max(0.05, go - b.x));
      continue;
    }
    const srf::msgs::Point want{c_map.x - go * std::cos(h), c_map.y - go * std::sin(h), 0.0};
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf), want);
    if (const double dist = std::hypot(e.x, e.y); dist > 0.02) {
      const double facing = std::atan2(e.y, e.x);
      const bool behind = std::abs(facing) > kPi / 2;
      if (!turn_to(behind ? std::remainder(facing + kPi, 2 * kPi) : facing)) {
        if (!alive(handle, generation)) return {"stopped", "중지"};
        continue;  // 다음 회차에 다시 재고 움직인다
      }
      if (behind) back_out(handle, generation, dist);
      else forward(dist);
    }
    const auto tf2 = tf_buffer_.lookup_transform("map", "base_link").transform;
    if (!turn_to(std::remainder(h - srf::tfmath::yaw_of(tf2.rotation), 2 * kPi)) && !alive(handle, generation)) return {"stopped", "중지"};
  }
  result["tries"] = tries;
  result["votes"] = tally();
  result["class"] = written;
  if (!alive(handle, generation)) return {"stopped", "3D lockon 접근: 중지"};
  return {"failed", "10 번 옮겨도 쥘 자리 (IK) 가 안 나왔다"};
}

}  // namespace srf_recycling_ws
