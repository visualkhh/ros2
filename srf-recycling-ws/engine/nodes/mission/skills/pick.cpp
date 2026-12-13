// 줍기 스킬 (팔 · 그리퍼): {"target": 형태 마커} — 선 자리에서 MoveIt 로 집는다. 물체 가운데 (마커) 를 몸 기준으로 바꿔
//   닿게 (fit_reach) → 위 (pre_grasp) 에서 열고 → 내려가 → 닫고 → 올려 → 들고 가는 자세 (carry) → 쥐었나 (그리퍼 · 전류).
//   서 있는 것은 위에서 (손목 88°) 윗면 4 cm 아래를, 누운 것은 가운데 5 mm 아래를 60° 로. 쥔 채 끝낸다 (놓지 않는다)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <thread>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

// 그리퍼 사이로 맞춘다 — 깊이 기준 (사용자 2026-12-13): 손 위 (height) 에서 깊이로 잰 형태 마커 가운데와 손끝 (TF end_effector_link) 의 앞뒤 · 좌우 차이를
//   p (base_link) 에 고쳐 다시 내려 보낸다. 최대 max_iters 번, 한 번에 step_m 까지, 합쳐서 total_m 넘게 고칠 일이면 다른 것을 본 것으로 보고 그만둔다.
//   (깊이 영상 좌표로 상자 가운데와 십자를 빼는 것은 서 있는 것에서 시차가 커 — 높이 18 cm 상자 가운데 ≠ 손끝 높이 — 0.5 cm 안이던 것을 1.6 cm 벌렸다: 같은 높이의 3D 로 비교한다)
void MissionManager::align_between_fingers(Handle& handle, int generation, const std::string& shape_name, srf::msgs::Point& p, double height, double prefer) {
  const srf::msgs::Point start = p;
  for (int k = 0; k < pol_.pick.align.max_iters && alive(handle, generation); ++k) {
    wait_shape(shape_name, pol_.search.first_detect_wait_s);  // 팔이 선 뒤 새 깊이 두 장 (고정 대기 대신)
    const auto s = shape_of(shape_name);
    if (!s) return;
    srf::msgs::Point obj, tcp;
    try {
      const auto o = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), s->map);
      const auto t = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
      obj = {o.x, o.y, o.z}, tcp = {t.x, t.y, t.z};
    } catch (const std::exception&) {
      return;
    }
    double cx = obj.x - tcp.x, cy = obj.y - tcp.y;
    if (const double e = std::hypot(cx, cy); e < 0.008) {
      logger().info("MissionManager: [집기 시야] %s 그리퍼 사이에 들어왔다 (손끝 − 물체 %+.1f, %+.1f cm) — 고친 양 (%+.1f, %+.1f) cm", shape_name.c_str(), -cx * 100, -cy * 100, (p.x - start.x) * 100, (p.y - start.y) * 100);
      return;
    }
    cx *= pol_.pick.align.gain, cy *= pol_.pick.align.gain;
    if (const double n = std::hypot(cx, cy); n > pol_.pick.align.step_m) cx *= pol_.pick.align.step_m / n, cy *= pol_.pick.align.step_m / n;
    const srf::msgs::Point next{p.x + cx, p.y + cy, p.z};
    if (std::hypot(next.x - start.x, next.y - start.y) > pol_.pick.align.total_m) {
      logger().info("MissionManager: [집기 시야] %s %.0f cm 넘게 고쳐야 한다 — 다른 것을 본 것 같아 그만", shape_name.c_str(), pol_.pick.align.total_m * 100);
      return;
    }
    std::string why;
    if (!arm_to(handle, generation, {next.x, next.y, height}, pol_.pick.grip_open, pol_.pick.arm_fast, why, prefer)) {
      logger().info("MissionManager: [집기 시야] %s 손을 (%.3f, %.3f) 로 못 옮긴다 (%s)", shape_name.c_str(), next.x, next.y, why.c_str());
      return;
    }
    logger().info("MissionManager: [집기 시야] %s 손끝 − 물체 (%+.1f, %+.1f) cm → 손끝 %+.1f, %+.1f cm", shape_name.c_str(), -(obj.x - tcp.x) * 100, -(obj.y - tcp.y) * 100, cx * 100.0, cy * 100.0);
    p.x = next.x, p.y = next.y;
  }
}

MissionManager::SkillEnd MissionManager::skill_pick(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  std::string name = args["target"].as_string();  // 비면 가장 가까운 형태 마커
  publish_status("running", "pick", "줍기: " + name);
  set_phase("줍기", name);
  // 집을 자리는 깊이로 (검출기는 종류 확인에서만) — 형태 감지는 켠 채로라 종류 확인이 물체를 보던 동안 마커가 이미 새로 재졌다.
  //   다시 겨눠 보지 않는다 (사용자 2026-12-13: 위에서 두리번거리지 말고 바로 집어라). 손 위에서 한 번 더 맞추는 것은 아래 align_between_fingers
  shape_watch(true);
  const auto s = shape_of(name);
  if (!s) return {"failed", "형태 마커가 없다: " + name};
  name = s->name;
  srf::msgs::Point p;
  try {
    p = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), s->map);
  } catch (const std::exception& e) {
    return {"failed", std::string("로봇 위치가 없다: ") + e.what()};
  }
  const auto& k = pol_.pick;
  const double top = s->size.z;
  const bool standing = s->standing && top > k.standing_top_m;
  // 바닥 기준 높이 → base_link 높이: base_link 는 바닥 (base_footprint) 보다 floor_z (약 −1 cm) 위에 있다 — 그대로 쓰면 손끝이 1 cm 높아 누운 캔의 중심 위를 쥐어
  //   원통이 손가락 사이로 빠져 빈손이었다 (seed 42: 손끝 3.7 cm vs 캔 중심 2.65 cm, 들면서 벌림 14 → 9.6 mm)
  double floor_z = 0.0;
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  // 누운 페트는 중심보다 3 cm 위를 쥔다 — 집기 벤치 (vla_demos --pick-only, 120 회) 에서 grasp_below_top 0 (= 중심 + 3 cm) 이면 누운 페트 11/56 → 22/63 으로 두 배
  //   (누운 캔은 8/26 → 3/19 로 나빠져 캔 · 선 것은 그대로 — 종류마다 쥐는 높이가 다르다). 그 밖의 누운 것은 중심 5 mm 아래
  const std::string klass = args["class"].as_string().empty() ? s->klass : args["class"].as_string();  // 종류 확인 직후는 마커에 아직 안 올라왔을 수 있어 부른 쪽이 넘긴다
  const bool lying_pet = !standing && klass == "pet";
  const double z = floor_z + (standing ? std::min(k.standing_max_z_m, std::max(top / 2.0, top - k.standing_grip_below_m))
                                       : lying_pet ? std::min(top / 2.0 + 0.03, std::max(top - 0.01, k.lie_z_min_m)) : std::clamp(top * 0.3, k.lie_z_min_m, k.lie_z_max_m));  // 누운 것은 깊게: 높이의 30 % (캔 5.6 cm → 1.7 cm — 중심 −5 mm 로는 손가락이 아래를 못 감쌌다, 사용자 2026-12-13)
  const double prefer = standing ? k.wrist_standing_deg : k.wrist_lying_deg;
  logger().info("MissionManager: [줍기] %s 몸 앞 (%.3f, %.3f) 윗면 %.3f → %s, 손끝 높이 %.3f 손목 %.0f°", name.c_str(), p.x, p.y, top, standing ? "서 있다 (위에서)" : "누웠다", z, prefer);
  std::string error;
  const auto fail = [&](const std::string& why) -> SkillEnd {
    std::string ignore;
    (void)release(handle, generation, ignore);  // 쥐다 만 것을 놓고 팔을 든다
    return {alive(handle, generation) ? "failed" : "stopped", name + " 못 집었다: " + why};
  };
  const srf::msgs::Point above{p.x, p.y, z + k.pre_grasp_m};
  if (!fit_reach(handle, generation, p, {z, z + k.pre_grasp_m}, error) || !arm_to(handle, generation, above, k.grip_open, k.arm_fast, error, prefer)) return fail(error);
  if (k.align.enabled) align_between_fingers(handle, generation, name, p, z + k.pre_grasp_m, prefer);  // 손 위에서 화면으로 한 번 더 맞춘다
  if (!arm_to(handle, generation, {p.x, p.y, z}, -1.0, k.arm_sweep, error, prefer)) return fail(error);
  // 누운 것인데 손끝이 바란 높이보다 finger_stuck_m 넘게 위에서 멈췄다 = 열린 손가락이 물체 위에 얹혔다 (마커가 1~2 cm 어긋났다 — 캔 윗면 6.2 cm 에서 멈춰 빈손 4번, seed 42)
  //   → 손목을 세워 (88°) 쥐는 방향 (base y) 으로 side_steps_m 만큼 비켜 다시 내려 본다. 들어간 곳이 있으면 p.y 를 그만큼 고친다
  const auto tip_z = [&]() {
    try {
      return tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation.z;
    } catch (const std::exception&) {
      return z;
    }
  };
  if (!standing && tip_z() - z > 2.0 * k.finger_stuck_m) {  // 2 cm: 바닥 쪽은 손끝이 목표까지 못 내려가는 한계가 1 cm 쯤 있다 (바닥 오프셋 반영 뒤 1 cm 로는 오판했다)
    logger().warn("MissionManager: [줍기] %s 손끝이 %.1f cm 높게 멈췄다 — 손가락이 물체 위에 얹혔다 → 옆으로 비켜 다시 내려 본다", name.c_str(), (tip_z() - z) * 100.0);
    bool fit = false;
    std::string why;
    for (const double dy : k.side_steps_m) {
      if (dy == 0.0) continue;  // 방금 그 자리
      if (!arm_to(handle, generation, {p.x, p.y + dy, z + 0.04}, k.grip_open, k.arm_fast, why, 88.0) || !arm_to(handle, generation, {p.x, p.y + dy, z}, -1.0, k.arm_sweep, why, 88.0)) continue;
      if (tip_z() - z <= 2.0 * k.finger_stuck_m) {
        p.y += dy;
        fit = true;
        logger().info("MissionManager: [줍기] %s 옆으로 %+.1f cm 에서 내려갔다", name.c_str(), dy * 100.0);
        break;
      }
    }
    if (!alive(handle, generation)) return fail("중지");
    if (!fit) {  // 비켜도 안 내려간다 — 포기하지 않고 처음 자리로 돌아와 그 높이에서 쥐어 본다
      logger().warn("MissionManager: [줍기] %s 비켜도 안 내려간다 — 처음 자리에서 그대로 쥐어 본다", name.c_str());
      (void)arm_to(handle, generation, {p.x, p.y, z + 0.04}, k.grip_open, k.arm_fast, why, prefer);
      (void)arm_to(handle, generation, {p.x, p.y, z}, -1.0, k.arm_sweep, why, prefer);
    }
  }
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
  const auto check = [&](const char* when) {  // 어느 단계에서 풀리는지 — 닫은 뒤 · 들어올린 뒤 · 들고 가는 자세 뒤
    std::string w;
    const auto h = holding(w);
    logger().info("MissionManager: [줍기] %s: %s → %s", when, w.c_str(), h ? (*h ? "쥠" : "빈손") : "모름");
  };
  if (!arm(handle, generation, close, error)) return fail(error);
  sim_sleep(0.5);
  check("닫은 뒤");  // 손가락이 물체를 꽉 문 뒤 든다 (닫히는 중에 들면 빠졌다)
  // 쥔 채로는 덜 빠르게 (arm_sweep 의 반) — 기본 속도로 들고 가는 자세로 휙 돌려 손끝이 0.10 → 0.15 m 로 오를 때 쥔 캔이 빠졌다 (seed 42 2026-12-13, 옛 코드는 carry.speed = arm_sweep)
  if (!arm_to(handle, generation, above, -1.0, k.arm_sweep * 0.5, error, prefer)) return fail(error);
  check("들어올린 뒤");
  srf::msgs::moveit::MoveGroupGoal carry;
  carry.joint_goal = {pose("carry")[0], pose("carry")[1], pose("carry")[2], pose("carry")[3]};
  carry.grip = k.grip_closed;  // -1.0 (목표 없음) 으로 바꿨더니 들고 가는 자세로 갈 때 쥔 것이 풀렸다 (그립 유지 가설은 틀렸다 — 종이가 매번 들어가던 것이 0/13 으로)
  carry.speed = k.arm_sweep * 0.5;
  carry.cartesian = false;
  if (!arm(handle, generation, carry, error)) return fail(error);
  check("들고 가는 자세 뒤");
  std::string why;
  const auto held = holding(why);
  logger().info("MissionManager: [줍기] 든 뒤 %s → %s", why.c_str(), held ? (*held ? "쥐었다" : "빈손") : "모른다 (얇은 것은 끝까지 닫혀 전류가 없다 — 쥔 것으로 본다)");
  if (held && !*held) return fail("빈손 (" + why + ")");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    held_category_ = klass;  // 넣기가 쓴다
  }
  result["target"] = name;
  result["standing"] = standing;
  result["tip_z"] = std::round(z * 1000.0) / 1000.0;
  return {"done", name + " 를 쥐었다"};
}

}  // namespace srf_recycling_ws
