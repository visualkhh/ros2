// 3D lockon 마커 pick (depth) (팔 · 그리퍼, 사용자 2026-12-13): lock on 한 형태 마커 (깊이로 잰 3D 상자) 를 본 그대로 MoveIt 로 집는다. 몸은 안 움직인다
//   (다가가기 · 3D lockon 마커 접근이 끝났다고 본다). 깊이 몇 장으로 마커가 다시 재진 뒤 그 가운데를 몸 기준으로 →
//   위 (pre_grasp) 에서 열고 → 내려가 → 닫고 (0.5 s 꽉 문다) → 느리게 들어 → 들고 가는 자세 (그리퍼 닫힘 유지) → 쥐었나 (그리퍼 전류).
//   쥐는 높이 (바닥 기준 → base_link 는 바닥 오프셋을 더한다): 누운 것은 높이의 30 %, 선 것은 윗면 standing_grip_below_m 아래.
//   손목: 선 것은 위에서 (wrist_standing_deg), 누운 것은 wrist_lying_deg. 못 쥐면 손을 펴고 든다
#include <algorithm>
#include <cmath>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_pick_depth(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  publish_status("running", "pick_depth", "3D lockon 마커 pick (depth)");
  shape_watch(true);  // 이 장의 덩어리 (지금 깊이) 가 나와야 한다
  sim_sleep(0.5);  // 깊이 몇 장으로 마커가 다시 재지게 (로봇 시간)
  const auto m = lock_target(args["target"].as_string());
  if (!m) return {"failed", "lock on 한 형태 마커가 없다 (먼저 '3D 마커 중 가까운 곳으로 접근')"};
  const std::string name = m->name;
  set_phase("줍기", name);
  srf::msgs::Point p;
  double floor_z = 0.0;
  try {
    p = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), m->pose.position);
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception& e) {
    return {"failed", std::string("TF: ") + e.what()};
  }
  const auto& k = pol_.pick;
  bool standing = std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "pose" && kv.value == "standing"; });
  double top = m->scale.z;
  // 쥘 자리는 지금 깊이 한 장으로 (마커는 lock on — 어느 물체인지만). 못 잡으면 마커로
  if (const auto live = live_shape(handle, generation, m->pose.position)) {
    logger().info("MissionManager: [pick depth] 지금 깊이: 몸 앞 (%.3f, %.3f) 높이 %.3f — 마커와 (%+.1f, %+.1f) cm", live->center.x, live->center.y, live->height, (live->center.x - p.x) * 100,
                  (live->center.y - p.y) * 100);
    p = {live->center.x, live->center.y, live->center.z}, top = live->height, standing = live->height > live->footprint[1];
  } else {
    logger().warn("MissionManager: [pick depth] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", name.c_str());
  }
  const double z = floor_z + (standing ? std::min(k.standing_max_z_m, std::max(top / 2.0, top - k.standing_grip_below_m)) : std::clamp(top * 0.3, k.lie_z_min_m, k.lie_z_max_m));
  const double prefer = standing ? k.wrist_standing_deg : k.wrist_lying_deg;
  logger().info("MissionManager: [pick depth] %s 몸 앞 (%.3f, %.3f) 높이 %.3f %s → 손끝 높이 %.3f (바닥 위 %.3f) 손목 %.0f°", name.c_str(), p.x, p.y, top,
                standing ? "서 있다 (위에서)" : "누웠다", z, z - floor_z, prefer);
  std::string error;
  const auto fail = [&](const std::string& why) -> SkillEnd {
    std::string ignore;
    (void)release(handle, generation, ignore);  // 쥐다 만 것을 놓고 팔을 든다
    return {alive(handle, generation) ? "failed" : "stopped", name + " 못 집었다: " + why};
  };
  const srf::msgs::Point above{p.x, p.y, z + k.pre_grasp_m};
  if (!arm_to(handle, generation, above, k.grip_open, k.arm_fast, error, prefer) || !arm_to(handle, generation, {p.x, p.y, z}, -1.0, k.arm_sweep, error, prefer)) return fail(error);
  std::optional<std::array<double, 5>> q;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
  }
  if (!q) return fail("팔 관절 (joint_states) 을 모른다");
  srf::msgs::moveit::MoveGroupGoal close;
  close.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
  close.grip = k.grip_closed;
  close.speed = k.arm_fast;
  close.cartesian = false;
  if (!arm(handle, generation, close, error)) return fail(error);
  sim_sleep(0.5);  // 손가락이 꽉 문 뒤 든다
  // 쥔 채로는 느리게 (arm_sweep 의 반) · 들고 가는 자세에서도 그리퍼는 닫힘 (목표 없음 -1 이면 풀렸다)
  if (!arm_to(handle, generation, above, -1.0, k.arm_sweep * 0.5, error, prefer)) return fail(error);
  srf::msgs::moveit::MoveGroupGoal carry;
  carry.joint_goal = {pose("carry")[0], pose("carry")[1], pose("carry")[2], pose("carry")[3]};
  carry.grip = k.grip_closed;
  carry.speed = k.arm_sweep * 0.5;
  carry.cartesian = false;
  if (!arm(handle, generation, carry, error)) return fail(error);
  std::string why;
  const auto held = holding(why);
  logger().info("MissionManager: [pick depth] %s 든 뒤 %s → %s", name.c_str(), why.c_str(), held ? (*held ? "쥐었다" : "빈손") : "모른다");
  result["target"] = name;
  result["standing"] = standing;
  result["tip_z"] = std::round((z - floor_z) * 1000.0) / 1000.0;
  result["holding"] = why;
  if (held && !*held) return fail("빈손 (" + why + ")");
  for (const auto& kv : m->properties)
    if (kv.key == "class") {
      std::lock_guard<std::mutex> lock(mutex_);
      held_category_ = kv.value;  // 넣기가 쓴다 (종류를 확인해 마커에 적었으면)
    }
  return {"done", name + " 를 쥐었다"};
}

}  // namespace srf_recycling_ws
