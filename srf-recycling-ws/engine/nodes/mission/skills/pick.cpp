// 3D lockon 마커 pick (depth) (팔 · 그리퍼, 사용자 2026-12-13): lock on 한 형태 마커 (깊이로 잰 3D 상자) 를 본 그대로 MoveIt 로 집는다. 몸은 안 움직인다
//   (다가가기 · 3D lockon 마커 접근이 끝났다고 본다). 깊이 몇 장으로 마커가 다시 재진 뒤 그 가운데를 몸 기준으로 →
//   위 (pre_grasp) 에서 열고 → 내려가 → 닫고 (0.5 s 꽉 문다) → 느리게 들어 → 들고 가는 자세 (그리퍼 닫힘 유지) → 쥐었나 (그리퍼 전류).
//   쥐는 높이 (바닥 기준 → base_link 는 바닥 오프셋을 더한다): 누운 것은 높이의 30 %, 선 것은 윗면 standing_grip_below_m 아래.
//   손목: 선 것은 위에서 (wrist_standing_deg), 누운 것은 wrist_lying_deg. 못 쥐면 손을 펴고 든다
#include <algorithm>
#include <cmath>

#include <chrono>
#include <map>

#include "nodes/mission/mission_manager.hpp"
#include "nodes/model_config.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

// VLA 로 집기 (vla_pilot 의 vla_pick 액션 → SmolVLA 서버): 스크립트 집기와 같은 입력 — 대상 가운데 (base_link, 지금 깊이) · 종류.
//   쥐었으면 (0.5 s 마다 두 번 잇달아) VLA 를 멈추고 조금 들어 올린다. 들고 가는 자세 · 쥠 확인은 부른 쪽 (skill_pick_depth) 이 스크립트와 같이 한다
bool MissionManager::vla_pick(Handle& handle, int generation, const std::string& name, const std::string& category, const srf::msgs::Point& at, std::string& error) {
  // 학습 시범의 시작 자세 (manipulator.json vla_start = teacher.json ready_pose [0, −1.0, 0.3, 0.7]) · 그리퍼 연 채로 — 주행 자세 (cruise, 팔 접음) 에서
  //   넘겼더니 처음 보는 자세라 첫 묶음에 바로 done 을 냈다 (사용자 2026-12-14)
  const auto start = find_pose(poses_, "vla_start") ? pose("vla_start") : pose("cruise");
  srf::msgs::moveit::MoveGroupGoal ready;
  ready.joint_goal = {start[0], start[1], start[2], start[3]};
  ready.grip = pol_.pick.grip_open;
  ready.speed = pol_.pick.arm_fast;
  ready.cartesian = false;
  if (!arm(handle, generation, ready, error)) return false;
  static const std::map<std::string, std::string> kWord{{"can", "can"}, {"pet", "plastic bottle"}, {"paper", "paper box"}};  // vla_demos category_word 중 하나
  const auto word = kWord.find(category);
  srf::Json goal = srf::Json::object();
  goal["task"] = "pick up the " + (word != kWord.end() ? word->second : category.empty() ? std::string("object") : category);
  const std::string chosen = configured_value("vla", "url");  // viz VLA 패널에서 고른 서버 (model.json vla.url), 없으면 정책 파일의 서버
  goal["url"] = chosen.empty() ? pol_.pick.vla.url : chosen;
  srf::Json target = srf::Json::array();
  for (const double v : {at.x, at.y, at.z}) target.push(v);
  goal["target"] = target;  // pick 모델 state 의 target xyz (base_link)
  goal["execute_steps"] = pol_.pick.vla.execute_steps;
  goal["hz"] = pol_.pick.vla.hz;
  goal["timeout_s"] = pol_.pick.vla.timeout_s;
  logger().info("MissionManager: [VLA] %s (%s) 대상 (base_link, 지금 깊이) %.3f, %.3f, %.3f · 모델 %s", name.c_str(), category.c_str(), at.x, at.y, at.z, configured_model("vla").c_str());
  publish_status("running", "pick_depth", name + " VLA 로 집는다");
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::String, srf::msgs::String, srf::msgs::String>> h;
  try {
    h = vla_->send_goal(srf::msgs::String{goal.dump()});
  } catch (const std::exception& e) {
    error = std::string("VLA (vla_pick) 없음: ") + e.what();
    return false;
  }
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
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
    logger().info("MissionManager: [VLA] %s 쥐었다 (%s) → VLA 를 멈추고 들어 올린다", name.c_str(), why.c_str());
    try {
      const auto tip = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
      std::string ignore;
      // 그리퍼는 닫힘으로 고정하고 천천히 — 목표 없음 (-1) 이면 VLA 가 쥐던 명령이 풀려 들다 캔이 빠졌다 (사용자 2026-12-14)
      (void)arm_to(handle, generation, {tip.x, tip.y, tip.z + pol_.pick.pre_grasp_m}, pol_.pick.grip_closed, pol_.pick.arm_sweep * 0.5, ignore);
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
  if (holding(why).value_or(false)) return true;
  error = "VLA 가 끝났는데 쥐지 않았다 (" + why + ")";
  return false;
}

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
    p = {live->center.x, live->center.y, live->center.z}, top = live->height, standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
  } else {
    logger().warn("MissionManager: [pick depth] 지금 깊이에 %s 가 안 잡힌다 — 마커 값으로", name.c_str());
  }
  if (std::any_of(m->properties.begin(), m->properties.end(), [](const auto& kv) { return kv.key == "class" && kv.value == "pet"; }))
    if (const auto pc = pet_center(p)) {  // 투명 페트: 가운데는 YOLO 상자로 (깊이는 끝 조각만)
      logger().info("MissionManager: [pick depth] 페트 가운데를 YOLO 상자로: 몸 앞 (%.3f, %.3f) (깊이와 %+.1f, %+.1f cm)", pc->x, pc->y, (pc->x - p.x) * 100, (pc->y - p.y) * 100);
      p.x = pc->x, p.y = pc->y;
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
  std::string category;
  for (const auto& kv : m->properties)
    if (kv.key == "class") category = kv.value;
  if (category.empty() || category == "box") {  // 마커에 종류가 없다 — 대상 15 cm 안의 YOLO 검출 종류 (VLA 명령은 종류 이름으로 배웠다: "object" 는 처음 보는 말, 사용자 2026-12-14)
    set_watch(true);  // 버튼만 누르면 YOLO 가 꺼져 있다 — 1 s 보고 끈다 (분리수거 · 다른 스킬이 켠 것은 안 끈다)
    sim_sleep(1.0);
    set_watch(false);
    std::lock_guard<std::mutex> lock(mutex_);
    double best = 0.15;
    for (const auto& o : seen_)
      if (o.has_base && o.category != "obstacle")
        if (const double d = std::hypot(o.base.x - p.x, o.base.y - p.y); d < best) best = d, category = o.category;
  }
  // 집기 방식 스위치 (viz VLA 패널 · model.json planner.mode = script | vla → pol_.pick.vla.enabled): 입력은 같다 (대상 가운데 base_link · 종류),
  //   쥔 뒤 (들고 가는 자세 · 쥠 확인 · 종류) 는 같은 코드. VLA 로 attempts 번 못 쥐면 fallback 이면 아래 스크립트 (IK · MoveIt) 집기
  bool held_by_vla = false;
  // 3D lockon 마커 pick(VLA) (args by = "vla", 사용자 2026-12-14): IK 가 나오는 자리인지 먼저 보고 — 안 나오면 그렇다고 끝 (몸은 안 움직인다) —
  //   나오면 VLA 만 (스크립트 집기로 넘어가지 않는다)
  const bool vla_only = args["by"].as_string() == "vla";
  result["by_request"] = vla_only ? "vla" : "policy";
  if (vla_only && !grasp_reaches(p.x, p.y, z, k.pre_grasp_m, prefer, floor_z)) {
    result["target"] = name;
    return {"failed", name + " 몸 앞 (" + std::to_string(static_cast<int>(std::round(p.x * 100))) + ", " + std::to_string(static_cast<int>(std::round(p.y * 100))) +
                          ") cm — IK 가 안 나온다 (먼저 '3D lockon 마커 접근(depth)')"};
  }
  if (vla_only && category.empty()) return {"failed", name + " 종류를 모른다 — VLA 명령 (pick up the can · plastic bottle · paper box) 을 못 만든다 (먼저 '3D lockon 마커 접근(depth)' 로 YOLO 종류를)"};
  if (k.vla.enabled || vla_only) {
    for (int attempt = 1; attempt <= std::max(1, k.vla.attempts) && !held_by_vla; ++attempt) {
      if (attempt > 1) {
        logger().warn("MissionManager: [VLA] %s %d 번째 못 집었다 (%s) → 다시 (%d/%d)", name.c_str(), attempt - 1, error.c_str(), attempt, k.vla.attempts);
        std::string ignore;
        (void)release(handle, generation, ignore);
        error.clear();
        // 다시 하기 전에 지금 깊이로 다시 잰다 — 앞 시도에서 손이 물체를 쳐 옮겼는데 처음 잰 자리를 그대로 줘 8 cm 옆을 짚었다 (사용자 2026-12-14)
        {  // 형태 보기 자세로 물체 쪽을 본다 (놓기는 팔을 주행 자세로 접어 카메라에 물체가 안 든다)
          srf::msgs::moveit::MoveGroupGoal look;
          look.joint_goal = {std::clamp(std::atan2(p.y, p.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad), pose("shape_look")[1], pose("shape_look")[2], pose("shape_look")[3]};
          look.grip = k.grip_open;
          look.speed = pol_.search.look_speed;
          look.cartesian = false;
          std::string why;
          if (!arm(handle, generation, look, why)) logger().warn("MissionManager: [VLA] 형태 보기 자세로 못 갔다: %s", why.c_str());
          sim_sleep(0.5);
        }
        if (const auto live = live_shape(handle, generation, m->pose.position)) {
          const srf::msgs::Point before = p;
          p = {live->center.x, live->center.y, live->center.z}, top = live->height, standing = live->height > live->footprint[1] && live->height > pol_.pick.standing_top_m;
          if (category == "pet")
            if (const auto pc = pet_center(p)) p.x = pc->x, p.y = pc->y;
          logger().info("MissionManager: [VLA] %s 다시 잰 자리 몸 앞 (%.3f, %.3f) — 앞 시도와 (%+.1f, %+.1f) cm", name.c_str(), p.x, p.y, (p.x - before.x) * 100, (p.y - before.y) * 100);
        } else {
          logger().warn("MissionManager: [VLA] %s 지금 깊이에 안 잡힌다 — 그대로", name.c_str());
        }
        const double zz = floor_z + (standing ? std::min(k.standing_max_z_m, std::max(top / 2.0, top - k.standing_grip_below_m)) : std::clamp(top * 0.3, k.lie_z_min_m, k.lie_z_max_m));
        if (!grasp_reaches(p.x, p.y, zz, k.pre_grasp_m, standing ? k.wrist_standing_deg : k.wrist_lying_deg, floor_z)) {
          error = "다시 재 보니 IK 가 안 나오는 자리로 밀렸다 (몸 앞 " + std::to_string(static_cast<int>(std::round(p.x * 100))) + ", " + std::to_string(static_cast<int>(std::round(p.y * 100))) + " cm)";
          break;
        }
      }
      held_by_vla = vla_pick(handle, generation, name, category, p, error);
      if (!alive(handle, generation)) return fail("중지");
    }
    if (!held_by_vla) {
      if (!k.vla.fallback || vla_only) return fail(error);
      logger().warn("MissionManager: [VLA] %s 못 집었다 (%s) → 스크립트 집기 (IK · MoveIt)", name.c_str(), error.c_str());
      std::string ignore;
      (void)release(handle, generation, ignore);
      error.clear();
      if (const auto live = live_shape(handle, generation, m->pose.position)) p = {live->center.x, live->center.y, live->center.z};  // VLA 가 건드렸다 — 다시 잰다
    }
  }
  if (!held_by_vla) {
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
  }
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
  result["by"] = held_by_vla ? "vla" : "script";
  result["holding"] = why;
  if (held && !*held) return fail("빈손 (" + why + ")");
  if (!category.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    held_category_ = category;  // 넣기가 쓴다 (종류를 확인해 마커에 적었으면)
  }
  return {"done", name + " 를 쥐었다"};
}

}  // namespace srf_recycling_ws
