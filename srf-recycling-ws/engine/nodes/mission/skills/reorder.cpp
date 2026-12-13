// 3D lockon 마커 재정렬 (depth) (팔 · 그리퍼, 사용자 2026-12-14): 벽 · 모서리에 붙어 쥘 자리 (IK) 가 안 나오는 lock on 물체를 팔로 끌어내 집을 수 있게 만든다.
//   몸은 안 움직인다. 매번 지금 깊이로 물체 자리를 재고 (형태 보기 자세, joint1 만 물체 쪽) → 쥘 자리가 나오면 끝.
//   아니면 닫은 손끝을 바닥 가까이 내려 끈다: 물체 뒤 (벽 쪽) 에서 로봇 쪽으로, 또는 옆에서 가로질러 — 고르는 것 · 시작점 · 끄는 길이는 무작위 (같은 것을 되풀이해 막히지 않게).
//   최대 6 번. 손끝이 못 가는 시작점 (IK) 이면 그 번은 건너뛴다
#include <algorithm>
#include <cmath>
#include <random>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

MissionManager::SkillEnd MissionManager::skill_reorder_depth(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  publish_status("running", "reorder_depth", "3D lockon 마커 재정렬 (depth)");
  shape_watch(true);  // 이 장의 덩어리 (지금 깊이) 가 나와야 한다
  const std::string wanted = args["target"].as_string();
  if (!lock_target(wanted)) return {"failed", "lock on 한 형태 마커가 없다 (먼저 '3D 마커 중 가까운 곳으로 접근')"};
  const auto& k = pol_.pick;
  std::mt19937 rng(std::random_device{}());
  std::uniform_real_distribution<double> u(0.0, 1.0);
  auto tries = srf::Json::array();
  // 물체 쪽을 내려다보고 지금 깊이로 잰다 → 몸 기준 가운데 · 높이 · 반지름 · 쥘 자리 (IK) 가 나오나
  struct Seen {
    srf::msgs::Point p;
    double top = 0.0, radius = 0.03, floor_z = 0.0;
    bool standing = false, ik = false;
  };
  const auto see = [&]() -> std::optional<Seen> {
    const auto m = lock_target(wanted);
    if (!m) return std::nullopt;
    Seen s;
    try {
      s.p = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), m->pose.position);
      s.floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception&) {
      return std::nullopt;
    }
    srf::msgs::moveit::MoveGroupGoal look;
    look.joint_goal = {std::clamp(std::atan2(s.p.y, s.p.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad), pose("shape_look")[1], pose("shape_look")[2], pose("shape_look")[3]};
    look.grip = k.grip_closed;  // 끌 때 손끝이 가늘게
    look.speed = pol_.search.look_speed;
    look.cartesian = false;
    std::string why;
    if (!arm(handle, generation, look, why)) logger().warn("MissionManager: [재정렬] 형태 보기 자세로 못 갔다: %s", why.c_str());
    sim_sleep(0.5);
    s.top = m->scale.z;
    s.standing = std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
    s.radius = std::min(m->scale.x, m->scale.y) / 2.0;
    if (const auto live = live_shape(handle, generation, m->pose.position)) {
      s.p = {live->center.x, live->center.y, live->center.z}, s.top = live->height, s.standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
      s.radius = std::min(live->footprint[0], live->footprint[1]) / 2.0;
    } else {
      logger().warn("MissionManager: [재정렬] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", m->name.c_str());
    }
    const double z = s.floor_z + (s.standing ? std::min(k.standing_max_z_m, std::max(s.top / 2.0, s.top - k.standing_grip_below_m)) : std::clamp(s.top * 0.3, k.lie_z_min_m, k.lie_z_max_m));
    const double pitch = (s.standing ? k.wrist_standing_deg : k.wrist_lying_deg) * kPi / 180.0;
    s.ik = grasp_reaches(s.p.x, s.p.y, z, k.pre_grasp_m, pitch * 180.0 / kPi, s.floor_z);
    return s;
  };
  for (int i = 0; i < 6 && alive(handle, generation); ++i) {
    const auto s = see();
    if (!s) return {"failed", "lock on 한 형태 마커가 없어졌다"};
    if (s->ik) {
      result["tries"] = tries;
      std::string ignore;
      (void)arm_pose(handle, generation, {}, "shape_look", ignore);
      return {"done", i == 0 ? "이미 쥘 수 있는 자리다" : std::to_string(i) + " 번 끌어 쥘 수 있는 자리가 됐다"};
    }
    // 팔이 닿는 거리 (몸 앞 30 cm) 밖이면 끌 수 없다 — 먼저 다가간다 (35 cm 에서 6 번 다 IK 밖으로 헛돌았다, 2026-12-14)
    if (std::hypot(s->p.x, s->p.y) > 0.30) {
      result["tries"] = tries;
      return {"failed", "몸 앞 " + std::to_string(static_cast<int>(std::hypot(s->p.x, s->p.y) * 100)) + " cm — 팔이 끌 수 있는 거리 (30 cm) 밖이다"};
    }
    // 끄는 방향: 물체 → 로봇 (u) 이 기본 (벽에서 떼어 낸다). 옆 (v) 으로 가로지르기도 섞는다
    const double n = std::max(1e-3, std::hypot(s->p.x, s->p.y));
    const srf::msgs::Point to_robot{-s->p.x / n, -s->p.y / n, 0.0}, side{-to_robot.y, to_robot.x, 0.0};
    const double pick = u(rng);
    const double sgn = u(rng) < 0.5 ? 1.0 : -1.0;
    const srf::msgs::Point dir = pick < 0.5 ? to_robot : srf::msgs::Point{side.x * sgn, side.y * sgn, 0.0};  // 반은 로봇 쪽, 반은 옆
    const double behind = s->radius + 0.03, length = 0.06 + 0.04 * u(rng), jitter = (u(rng) - 0.5) * 0.04;
    const srf::msgs::Point perp{-dir.y, dir.x, 0.0};
    const double z = s->floor_z + std::clamp(s->top * 0.5, 0.015, 0.04);  // 물체 옆구리 (바닥에 안 긁히게 1.5 cm 위부터)
    const srf::msgs::Point from{s->p.x - dir.x * behind + perp.x * jitter, s->p.y - dir.y * behind + perp.y * jitter, z};
    const srf::msgs::Point to{from.x + dir.x * (behind + length), from.y + dir.y * (behind + length), z};
    char text[200];
    std::snprintf(text, sizeof(text), "%d: 몸 앞 (%.1f, %.1f) cm %s → %s 으로 %.0f cm 끈다 (손끝 바닥 위 %.1f cm)", i + 1, s->p.x * 100, s->p.y * 100, s->standing ? "섰다" : "누웠다",
                  pick < 0.5 ? "로봇 쪽" : sgn > 0 ? "왼쪽" : "오른쪽", (behind + length) * 100, (z - s->floor_z) * 100);
    logger().info("MissionManager: [재정렬] %s", text);
    tries.push(std::string(text));
    std::string error;
    const bool ok = arm_to(handle, generation, {from.x, from.y, z + 0.08}, k.grip_closed, k.arm_fast, error) &&  // 위에서 내려간다 (물체를 누르지 않게)
                    arm_to(handle, generation, from, -1.0, k.arm_sweep, error) && arm_to(handle, generation, to, -1.0, k.arm_sweep * 0.5, error) &&
                    arm_to(handle, generation, {to.x, to.y, z + 0.08}, -1.0, k.arm_fast, error);
    if (!alive(handle, generation)) return {"stopped", "중지"};
    if (!ok) logger().warn("MissionManager: [재정렬] %d 번째 못 끌었다 (%s) — 다른 쪽으로", i + 1, error.c_str());
  }
  result["tries"] = tries;
  const auto s = see();
  std::string ignore;
  (void)arm_pose(handle, generation, {}, "shape_look", ignore);
  if (s && s->ik) return {"done", "6 번 끌어 쥘 수 있는 자리가 됐다"};
  return {alive(handle, generation) ? "failed" : "stopped", "6 번 끌어도 쥘 자리 (IK) 가 안 나왔다"};
}

}  // namespace srf_recycling_ws
