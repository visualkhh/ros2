// 잡기 확인 (계속, 자원 없음 — 다른 스킬과 같이 켜 둔다) · 넣기 (끝이 있는 것, 팔 · 바퀴 · 그리퍼 · 카메라) — 사용자 2026-12-10
//   잡기 확인: 1 s 마다 holding() (그리퍼 전류 · 벌림) 으로 잡음 / 빈손 / 모름 + 그리퍼 mm + 쥔 것의 종류 (held_category_)
//   넣기: {"skill":"place", "category"?} — 그 종류 회수통으로 가서 넣는다 (deliver). 종류가 없으면 지금 쥔 것 (줍기 · 분리수거가 쥔 종류)
#include <set>
#include <chrono>
#include <cmath>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/nodes/map/map_marker.hpp"

namespace srf_recycling_ws {

srf::msgs::String MissionManager::grip_check(Handle& handle) {
  srf::Json result = srf::Json::object();
  result["command"] = "grip_check";
  if (const auto why = skills_.start("grip_check", now()); !why.empty()) {
    skills_.reject("grip_check", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] 잡기 확인 시작");
  grip_check_stop_ = false;
  publish_skills();
  for (int tick = 0; !grip_check_stop_ && !handle.is_cancel_requested() && !closing_; ++tick) {
    if (tick % 10 == 0) {
      std::string why;
      const auto held = holding(why);
      std::string category;
      double grip = std::nan("");
      {
        std::lock_guard<std::mutex> lock(mutex_);
        category = held_category_;
        if (joints_) grip = (*joints_)[4];
      }
      const std::string state = !held ? "모름" : *held ? "잡음" : "빈손";
      srf::Json out = srf::Json::object();
      out["state"] = state;
      out["holding"] = held ? srf::Json(*held) : srf::Json();
      if (!std::isnan(grip)) out["grip_mm"] = std::round(grip * 10000.0) / 10.0;
      out["category"] = category;
      skills_.detail("grip_check", state + (held && *held && !category.empty() ? " (" + category + ")" : "") + " · " + why);
      skills_.result("grip_check", std::move(out));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  result["ok"] = true;
  result["state"] = "stopped";
  result["detail"] = "잡기 확인: 중지";
  const double took = skills_.finish("grip_check", "중지", result, now());
  logger().info("MissionManager: [스킬] 잡기 확인 → 중지 (%.1f s)", took);
  publish_skills();
  return srf::msgs::String{result.dump()};
}

MissionManager::SkillEnd MissionManager::skill_place(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  std::string category = args["category"].as_string();
  if (category.empty()) {
    std::lock_guard<std::mutex> lock(mutex_);
    category = held_category_;
  }
  if (category.empty()) return {"failed", "무엇을 쥐었는지 모른다 — category (can · pet · paper) 를 주거나 줍기로 먼저 집는다"};
  publish_status("running", "place", category + " 회수통으로");
  set_phase("넣기", category);
  result["category"] = category;
  const double t0 = now();
  std::string error;
  const bool ok = deliver(handle, generation, category, error);
  result["took_s"] = std::round((now() - t0) * 10.0) / 10.0;
  if (!ok && alive(handle, generation) && error.find("떨어뜨렸다") != std::string::npos) {
    // 들고 가다 떨어뜨렸다 — 형태 스캔으로 떨어진 것을 다시 찍는다 (사용자 2026-12-13: 옛 둘러보기 · 탐색 점 말고)
    logger().warn("MissionManager: [넣기] %s → 형태 스캔으로 다시 찍는다", error.c_str());
    srf::Json scan = srf::Json::object();
    const auto e = skill_shape_scan(handle, generation, scan);
    result["rescan"] = scan;
    return {alive(handle, generation) ? "failed" : "stopped", error + " → 형태 스캔: " + e.detail};
  }
  if (!ok) return {alive(handle, generation) ? "failed" : "stopped", error};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    held_category_.clear();
  }
  // 통 밖에 떨어졌나 (사용자 2026-12-14 — 놓은 손끝은 통 위였는데 캔이 턱에 맞아 통 앞 바닥으로 튕겨 나갔고, 넣은 줄 알았다):
  //   1 s 뒤 그 종류 회수통 둘레 35 cm 안 · 통 구역 밖에 새로 생긴 형태 마커가 있으면 못 넣은 것 — 분리수거가 그것을 다시 집는다
  std::set<std::string> before;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers)
      if (m.name.rfind("shape_", 0) == 0) before.insert(m.name);
  }
  shape_watch(true);
  sim_sleep(1.0);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& z : markers_.zones) {
      if (z.kind != "bin") continue;
      if (const auto it = std::find_if(z.properties.begin(), z.properties.end(), [](const auto& kv) { return kv.key == "category"; }); it == z.properties.end() || it->value != category) continue;
      for (const auto& m : markers_.markers) {
        const auto& q = m.pose.position;
        if (m.name.rfind("shape_", 0) != 0 || before.count(m.name) || srf::nodes::zone_contains(z, q.x, q.y)) continue;
        if (std::hypot(q.x - z.pose.position.x, q.y - z.pose.position.y) > std::max(z.size.x, z.size.y) / 2 + 0.35) continue;
        logger().warn("MissionManager: [넣기] %s 회수통 밖 (%.2f, %.2f) 에 새 형태 마커 %s — 통 밖에 떨어졌다", z.name.c_str(), q.x, q.y, m.name.c_str());
        result["fell_outside"] = m.name;
        return {"failed", category + " 이 통 밖에 떨어졌다 (" + m.name + ")"};
      }
    }
  }
  return {"done", category + " 회수통에 넣었다"};
}

}  // namespace srf_recycling_ws
