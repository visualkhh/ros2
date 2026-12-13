// 정렬 스킬 (팔 · 그리퍼): {"target": 형태 마커} — 몸으로는 쥘 방향에 못 설 때 (벽에 붙었다 · 긴 축이 비스듬하다) 팔로 물체를 옮겨 놓는다.
//   1) 벽 가까이 (가운데 → 지도 벽 pick.wall_gap_m 안): 벽 쪽 너머에 손끝을 내려 벽 반대쪽으로 pick.scrape_pull_m 끌어온다
//   2) 누운 것의 긴 축이 팔 방향과 pick.realign_off_rad 넘게 어긋났다: 먼 끝을 팔로 호를 그려 밀어 세로로 (align_push_arc)
//   옮긴 뒤 팔을 들고 끝낸다 — 다시 재고 다가가는 것은 부른 쪽 (분리수거) 이 한다. 쥔 것이 없을 때만 쓴다 (그리퍼는 닫고 민다)
#include <cmath>

#include "nodes/mission/mission_manager.hpp"
#include "nodes/detect/object_marks.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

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

MissionManager::SkillEnd MissionManager::skill_nudge(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  std::string name = args["target"].as_string();  // 비면 가장 가까운 형태 마커
  publish_status("running", "nudge", "정렬: " + name);
  set_phase("정렬", name);
  const auto s = shape_of(name);
  if (!s) return {"failed", "형태 마커가 없다: " + name};
  name = s->name;
  const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
  const auto base_from_map = srf::tfmath::inverse(tf);
  const auto p = srf::tfmath::apply(base_from_map, s->map);  // 물체 가운데 (몸 기준)
  const double robot_yaw = srf::tfmath::yaw_of(tf.rotation);
  const auto& k = pol_.pick;
  const double hook_z = std::clamp(s->size.z / 2.0, 0.012, 0.04);  // 물체 가운데 높이 (바닥 위 낮게)
  const auto stroke = [&](const std::vector<srf::msgs::Point>& path, double wrist) {  // 손끝을 차례로 — 처음은 위에서 들어가고 끝은 들어 올린다
    std::string why;
    bool ok = arm_to(handle, generation, {path.front().x, path.front().y, path.front().z + 0.06}, k.grip_closed, k.arm_fast, why, wrist);
    for (std::size_t i = 0; ok && i < path.size(); ++i) ok = arm_to(handle, generation, path[i], -1.0, k.arm_sweep, why, wrist);
    if (ok) (void)arm_to(handle, generation, {path.back().x, path.back().y, path.back().z + 0.08}, -1.0, k.arm_fast, why, wrist);
    if (!ok) logger().warn("MissionManager: [정렬] 다 못 했다: %s", why.c_str());
    return ok;
  };
  // 0) 휘젓기 (mode "stir", 사용자 2026-12-13): 정렬이 안 되고 밀어 맞추기도 안 될 때 — 닫은 손으로 물체 가운데를 가로질러 쓸어 방향이 아무렇게나 바뀌게 한 뒤
  //    부른 쪽이 다시 재서 정렬된 상태가 나오면 집는다. 쓰는 방향은 dir (+1 · −1, 번갈아): 몸 옆 (y) 으로 물체 가운데 x 를 ±10 cm 가로지른다
  if (args["mode"].as_string() == "stir") {
    const double dir = args["dir"].is_number() && args["dir"].as_double() < 0 ? -1.0 : 1.0;
    std::vector<srf::msgs::Point> path;
    for (int i = 0; i <= 4; ++i) path.push_back({p.x, p.y - dir * 0.10 + dir * 0.05 * i, hook_z});
    logger().info("MissionManager: [정렬] %s 를 팔로 휘젓는다 — 가운데 (%.2f, %.2f) 를 좌우로 %s 쓸어 방향을 바꾼다", name.c_str(), p.x, p.y, dir > 0 ? "→" : "←");
    const bool ok = stroke(path, k.align_wrist_deg);
    result["how"] = "stir";
    if (!alive(handle, generation)) return {"stopped", "정렬: 중지"};
    return {ok ? "done" : "failed", name + (ok ? " 를 휘저었다" : " 를 못 휘저었다")};
  }
  // 1) 가장 가까운 지도 벽 (가운데에서 25 cm 안)
  double wall_d = 1e9, wx = 0.0, wy = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (double dx = -0.25; map_ && dx <= 0.25; dx += 0.01)
      for (double dy = -0.25; dy <= 0.25; dy += 0.01)
        if (const double r = std::hypot(dx, dy); r < wall_d && !detector::on_floor(*map_, s->map.x + dx, s->map.y + dy)) wall_d = r, wx = dx, wy = dy;
  }
  if (wall_d < k.wall_gap_m) {
    // 벽 쪽 방향 (몸 기준) — 그 너머 (물체 끝 + 1 cm, 벽 2.5 cm 앞까지) 에 손끝을 내려 벽 반대쪽으로 끈다
    const double a = std::atan2(wy, wx) - robot_yaw, ux = std::cos(a), uy = std::sin(a);
    const double reach = std::min(std::min(s->size.x, s->size.y) / 2.0 + 0.01, wall_d - 0.025);
    const srf::msgs::Point hook{p.x + reach * ux, p.y + reach * uy, hook_z}, pulled{hook.x - k.scrape_pull_m * ux, hook.y - k.scrape_pull_m * uy, hook_z};
    logger().info("MissionManager: [정렬] %s 벽까지 %.0f cm → 벽 쪽 너머 (%.2f, %.2f) 에 손끝을 내려 %.0f cm 끌어온다", name.c_str(), wall_d * 100, hook.x, hook.y, k.scrape_pull_m * 100);
    const bool ok = stroke({hook, pulled}, 88.0);
    result["how"] = "pull";
    result["wall_cm"] = std::round(wall_d * 1000) / 10.0;
    if (!alive(handle, generation)) return {"stopped", "정렬: 중지"};
    return {ok ? "done" : "failed", name + (ok ? " 를 벽에서 끌어왔다" : " 를 못 끌어왔다")};
  }
  // 2) 긴 축이 팔 방향과 어긋났다 → 먼 끝을 밀어 세로로
  const double axis = std::remainder(s->yaw - robot_yaw, 2 * kPi);
  const auto arc = align_push_arc(p.x, p.y, axis, std::max({s->size.x, s->size.y, k.align_len_m}), kArmYawX, k.realign_off_rad, k.align_over_rad);
  if (!arc) return {"done", name + " 는 정렬할 필요가 없다"};
  const auto [r, a0, a1, rel] = *arc;
  const auto at = [&](double ang) { return srf::msgs::Point{-kArmYawX + r * std::cos(ang), r * std::sin(ang), hook_z}; };
  logger().info("MissionManager: [정렬] %s 긴 축이 팔 방향과 %.0f° → 먼 끝을 민다 (반지름 %.3f m, joint1 %.0f° → %.0f°)", name.c_str(), rel * 180 / kPi, r, a0 * 180 / kPi, a1 * 180 / kPi);
  std::vector<srf::msgs::Point> path;
  for (int i = 0; i <= 4; ++i) path.push_back(at(a0 + (a1 - a0) * i / 4.0));  // 호를 다섯 점으로
  const bool ok = stroke(path, k.align_wrist_deg);
  result["how"] = "push";
  result["off_deg"] = std::round(rel * 1800 / kPi) / 10.0;
  if (!alive(handle, generation)) return {"stopped", "정렬: 중지"};
  return {ok ? "done" : "failed", name + (ok ? " 를 밀어 세로로 맞췄다" : " 를 다 못 밀었다")};
}

}  // namespace srf_recycling_ws
