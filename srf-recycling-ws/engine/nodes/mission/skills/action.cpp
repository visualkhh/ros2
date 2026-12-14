// 행동 스킬 (끝이 있는 것, 팔 · 그리퍼 — 바퀴 안 씀): {"skill":"action","name":"push_middle_left"}
//   manipulator.json 의 actions — 단순 동작 (poses) 을 차례로 부른다 (사용자 2026-12-10: 박스 밀쳐내기 등은 간단한 동작을 불러 쓴다)
#include <cmath>
#include <cstdio>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_action(Handle& handle, int generation, const std::string& name, srf::Json& result, const std::function<bool()>& stop) {
  const ArmAction* a = find_action(actions_, name);
  if (!a) {
    std::string have;
    for (const auto& x : actions_) have += (have.empty() ? "" : ", ") + x.name;
    return {"failed", "행동 없음: " + name + " (있는 것: " + (have.empty() ? "없음" : have) + ")"};
  }
  for (const auto& s : a->steps)  // 움직이기 전에 다 있나 — 중간에 멈춰 팔이 내려간 채로 남지 않게
    if (!s.joints && !find_pose(poses_, s.pose)) return {"failed", a->title + ": " + pose_missing(poses_, s.pose)};
  result["action"] = name;
  const double t0 = now();
  const auto took = [&] { result["took_s"] = std::round((now() - t0) * 10.0) / 10.0; };
  for (std::size_t i = 0; i < a->steps.size(); ++i) {
    const auto& s = a->steps[i];
    const ArmPose* p = s.joints ? nullptr : find_pose(poses_, s.pose);  // joints 걸음 = 녹화에서 뽑은 경유 자세
    const std::array<double, 4> q = s.joints ? *s.joints : p->joints;
    const std::string grip = !s.grip.empty() ? s.grip : p ? p->grip : "";
    char j1[32] = "";
    if (s.joint1_deg) std::snprintf(j1, sizeof(j1), " · joint1 %+.0f°", *s.joint1_deg);
    const std::string what = std::to_string(i + 1) + "/" + std::to_string(a->steps.size()) + " " + (p ? p->title : "경유") + j1;
    publish_status("running", "action", a->title + " — " + what);
    srf::msgs::moveit::MoveGroupGoal goal;
    goal.joint_goal = {s.joint1_deg ? *s.joint1_deg * M_PI / 180.0 : q[0], q[1], q[2], q[3]};
    if (grip == "open") goal.grip = pol_.pick.grip_open;
    else if (grip == "close") goal.grip = pol_.pick.grip_closed;
    goal.speed = s.speed == "scan" ? pol_.pick.scan_speed : s.speed == "sweep" ? pol_.pick.arm_sweep : pol_.pick.arm_fast;  // scan: 형태 스캔 — YOLO (pa200) 가 같은 자리를 여러 장 보게 천천히
    goal.cartesian = false;
    std::string error;
    if (!arm(handle, generation, goal, error, stop)) {
      took();
      if (alive(handle, generation) && error == "멈춤") {  // 멈추라 해서 멈췄다 — 실패가 아니다
        result["cut"] = true;
        return {"done", a->title + " — " + what + " 에서 멈췄다"};
      }
      return {alive(handle, generation) ? "failed" : "stopped", a->title + " " + what + ": " + error};
    }
  }
  took();
  return {"done", a->title};
}

}  // namespace srf_recycling_ws
