// 종류 확인 스킬 (팔 · 카메라): {"target": 형태 마커, "n": 물어볼 횟수 (기본 10)} — 선 자리에서 팔을 물체 쪽으로 겨누고 높이 · 좌우를 조금씩 바꿔 가며
//   검출기 (YOLO) 가 낸 종류를 센다 (안 잡힌 번도 센다). 가장 많이 나온 종류가 2 표 이상이고 둘째보다 많으면 그것 — 형태 마커에 class 로 적는다
//   (object_detector/set_shape_class). 상자 (obstacle) 는 box.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <map>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_classify(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  std::string name = args["target"].as_string();  // 비면 가장 가까운 형태 마커
  const int n = args["n"].is_number() ? static_cast<int>(args["n"].as_int()) : 10;
  publish_status("running", "classify", "종류 확인: " + name);
  set_phase("종류 확인", name);
  shape_watch(true);
  set_watch(true);
  struct Off {
    MissionManager& self;
    ~Off() { self.set_watch(false); }
  } off{*this};
  // 마커가 잠깐 없으면 (다가가 선 직후 — 가까워 깊이가 가린다) 부른 쪽이 넘긴 마지막 자리 (x, y) 로 묻는다
  auto s = shape_of(name);
  if (!s && args["x"].is_number() && args["y"].is_number()) {
    Shape last;
    last.name = name;
    last.map = {args["x"].as_double(), args["y"].as_double(), 0.03};
    s = last;
    logger().info("MissionManager: [종류 확인] %s 마커가 잠깐 없다 — 마지막 자리 (%.2f, %.2f) 로 묻는다", name.c_str(), last.map.x, last.map.y);
  }
  if (!s) return {"failed", "형태 마커가 없다: " + name};
  name = s->name;
  static constexpr double kPan[4] = {0.0, 0.12, -0.12, 0.24};  // rad — 높이 셋을 돌고 나면 좌우를 바꾼다
  std::map<std::string, int> votes;
  int miss = 0;
  for (int k = 0; k < n && alive(handle, generation); ++k) {
    // 물체가 화면에 들게 겨누되 (aim_joints) 거리 · 좌우를 조금씩 바꿔 가며 본다
    static constexpr double kStandoff[3] = {0.25, 0.32, 0.20};
    std::string why;
    if (!look_at(handle, generation, s->map, kStandoff[static_cast<std::size_t>(k) % 3], pol_.clear.look_pitch_deg, kPan[(k / 3) % 4], why)) {
      // 겨눌 자세가 없다 (물체가 너무 가깝다 · 옆이다) — 정해진 높이 세 단으로 물체 쪽 (joint1) 을 본다. 안 그러면 10 번 다 건너뛰어 한 번도 못 물었다 ({"안 보임":0})
      const auto b0 = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), s->map);
      const auto& h = pol_.search.look_heights[static_cast<std::size_t>(k) % pol_.search.look_heights.size()];
      srf::msgs::moveit::MoveGroupGoal goal;
      goal.joint_goal = {std::clamp(std::atan2(b0.y, b0.x + kArmYawX) + kPan[(k / 3) % 4], -pol_.search.look_pan_rad, pol_.search.look_pan_rad), h[0], h[1], h[2]};
      goal.grip = pol_.pick.grip_open;
      goal.speed = pol_.search.look_speed;
      goal.cartesian = false;
      if (!arm(handle, generation, goal, why)) continue;
    }
    const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), s->map);
    wait_seen(pol_.search.first_detect_wait_s);  // 새 검출 두 장 (고정 대기 대신)
    std::string seen_class;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      double best = pol_.lockon.near_vote_m;
      for (const auto& o : seen_)
        if (const double d = std::hypot(o.base.x - b.x, o.base.y - b.y); o.has_base && d < best) best = d, seen_class = o.category;
    }
    if (seen_class.empty()) ++miss;
    else ++votes[seen_class == "obstacle" ? "box" : seen_class];
    const auto now_s = shape_of(name).value_or(*s);
    logger().info("MissionManager: [종류 확인] %s %d/%d → %s · 마커 (%.2f, %.2f) %.0f×%.0f×%.0f cm", name.c_str(), k + 1, n, seen_class.empty() ? "안 보임" : seen_class.c_str(), now_s.map.x,
                  now_s.map.y, now_s.size.x * 100, now_s.size.y * 100, now_s.size.z * 100);
    // 한 종류만 3 표 나왔으면 끝 — 10 번 다 묻느라 물체 위에서 팔을 이리저리 돌리며 오래 서 있었다 (사용자 2026-12-13: 두리번거리지 말고 바로 집어라)
    if (votes.size() == 1 && votes.begin()->second >= 3) break;
  }
  std::string klass;
  int top = 0, second = 0;
  auto tally = srf::Json::object();
  for (const auto& [c, v] : votes) {
    tally[c] = v;
    if (v > top) second = top, top = v, klass = c;
    else if (v > second) second = v;
  }
  tally["안 보임"] = miss;
  result["votes"] = tally;
  if (!alive(handle, generation)) return {"stopped", "종류 확인: 중지"};  // 팔은 본 자세 그대로 — 집기가 이어서 (주행 자세로 접지 않는다)
  if (top < 2 || top <= second) return {"failed", name + " 종류를 못 정했다 (" + tally.dump() + ")"};
  (void)call_service<srf::msgs::String, srf::msgs::String>("object_detector/set_shape_class", srf::msgs::String{"{\"name\":\"" + name + "\",\"class\":\"" + klass + "\"}"});
  result["class"] = klass;
  logger().info("MissionManager: [종류 확인] %s = %s (%d/%d 표, %s)", name.c_str(), klass.c_str(), top, n, tally.dump().c_str());
  return {"done", name + " = " + klass + " (" + std::to_string(top) + "/" + std::to_string(n) + ")"};
}

}  // namespace srf_recycling_ws
