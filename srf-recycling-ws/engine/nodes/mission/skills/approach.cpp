// 다가가기 스킬 (바퀴 · 팔 · 카메라, 사용자 2026-12-13): 3D 형태 마커 (shape_*) 중 내 자리에서 가장 가까운 것 (또는 {"target": 이름}) 으로 간다.
//   설 자리: 마커의 긴 축 (상자 안의 선) 을 따라 바라보는 방향 — 로봇이 보면 물체가 세로로 놓인다 (손가락이 몸 옆으로 닫혀 폭을 가로질러 쥔다).
//   긴 축의 두 끝 중 둘레가 더 넓은 쪽 (지도 벽까지 거리) 을 고른다. 서 있는 것 (긴 축 없음) 은 8 방향 중 가장 넓은 쪽.
//   물체 가운데가 몸 정면 lockon.pick_x_m 에 오게 선다. 길은 nav_cell (drive), 가는 동안 고개는 그 마커 쪽 (lock on)
#include <cmath>
#include <cstdio>

#include "nodes/detect/object_marks.hpp"
#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MissionManager::SkillEnd MissionManager::skill_approach(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  publish_status("running", "approach", "다가가기");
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
  double best_room = -1e9;
  auto candidates = srf::Json::array();
  for (const double h : headings) {
    const double x = c.x - stand * std::cos(h), y = c.y - stand * std::sin(h);
    const double r = room(x, y);
    char text[96];
    std::snprintf(text, sizeof(text), "(%.2f, %.2f) 방향 %.0f° 둘레 %.0f cm", x, y, std::remainder(h, 2 * kPi) * 180 / kPi, r * 100);
    candidates.push(std::string(text));
    if (r > best_room) best_room = r, goal = {x, y, h};
  }
  logger().info("MissionManager: [다가가기] %s (%.2f, %.2f) %s 긴 축 %.0f° — 설 자리 후보 %zu 곳 중 둘레가 가장 넓은 (%.2f, %.2f) 방향 %.0f° (%.0f cm)", name.c_str(), c.x, c.y,
                standing ? "서 있다" : "누웠다", axis * 180 / kPi, headings.size(), goal.x, goal.y, std::remainder(goal.theta, 2 * kPi) * 180 / kPi, best_room * 100);
  result["target"] = name;
  result["candidates"] = candidates;
  if (best_room < 0) return {"failed", name + " 둘레에 설 자리가 없다 (후보가 모두 벽 속)"};
  // 3) nav_cell 로 간다 — 가는 동안 고개는 그 마커 쪽 (lock on)
  std::string error;
  const auto d = drive(handle, generation, {goal}, false, error, &c);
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

}  // namespace srf_recycling_ws
