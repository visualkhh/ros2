// 오브젝트 형태 스캔 스킬 (끝이 있는 것, 팔 · 카메라): 선 자리에서 앞의 형태 마커 (shape_*) 하나를 골라, 팔로 그쪽을 여러 높이 · 좌우 각도에서 보며
//   깊이를 누적시킨다 (object_detector shape_loop 가 지도 격자에 점을 모아 크기 · 방향을 다시 잰다). 끝나면 주행 자세. 몸은 안 움직인다
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_shape_scan(Handle& handle, int generation, srf::Json& result) {
  publish_status("running", "shape_scan", "오브젝트 형태 스캔");
  set_phase("형태 스캔");
  const bool had_shape_detect = skills_.running("shape_detect");
  const auto shape_watch = [&](bool on) {
    try {
      (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", srf::msgs::SetBoolRequest{on});
    } catch (const std::exception& e) {
      logger().warn("MissionManager: 형태 감지 %s 실패: %s", on ? "켜기" : "끄기", e.what());
    }
  };
  shape_watch(true);  // 이미 켜져 있으면 그대로
  const auto done = [&](SkillEnd end) {
    if (!had_shape_detect) shape_watch(false);
    return end;
  };

  // 1) 가까운 형태 마커 (몸 앞 1.2 m 안) — 켠 직후면 첫 마커가 올라올 때까지 3 s 기다린다
  std::string target;
  srf::msgs::Point where{};  // base_link
  for (int k = 0; k < 30 && alive(handle, generation) && target.empty(); ++k) {
    srf::msgs::Transform base_from_map;
    try {
      base_from_map = srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform);
    } catch (const std::exception&) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }
    srf::msgs::MapMarkers markers;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      markers = markers_;
    }
    double nearest = 1.2;
    for (const auto& m : markers.markers) {
      if (m.name.rfind("shape_", 0) != 0) continue;
      const auto b = srf::tfmath::apply(base_from_map, m.pose.position);
      const double d = std::hypot(b.x, b.y);
      if (b.x > 0.0 && d < nearest) nearest = d, target = m.name, where = b;
    }
    if (target.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!alive(handle, generation)) return done({"stopped", "형태 스캔: 중지"});
  if (target.empty()) return done({"failed", "형태 스캔: 앞 1.2 m 에 형태 마커가 없다 (깊이로 덩어리가 안 잡힌다)"});
  result["target"] = target;

  // 2) 그 물체 쪽 (joint1) 을 가운데로, 높이 셋 × 좌우 다섯 각도로 본다. 못 가는 자세는 건너뛴다
  const double aim = std::clamp(std::atan2(where.y, where.x + kArmYawX), -pol_.search.look_pan_rad, pol_.search.look_pan_rad);
  const std::array<double, 5> offsets{0.0, 0.45, -0.45, 0.9, -0.9};  // rad (~26° · 52°)
  int shots = 0;
  std::string error;
  for (const auto& h : pol_.search.look_heights) {
    for (const double off : offsets) {
      srf::msgs::moveit::MoveGroupGoal goal;
      goal.joint_goal = {std::clamp(aim + off, -pol_.search.look_pan_rad, pol_.search.look_pan_rad), h[0], h[1], h[2]};
      goal.grip = pol_.pick.grip_open;
      goal.speed = pol_.search.look_speed;
      goal.cartesian = false;
      if (!arm(handle, generation, goal, error)) {
        if (!alive(handle, generation)) return done({"stopped", "형태 스캔: 중지"});
        error.clear();  // 못 가는 자세 — 건너뛴다
        continue;
      }
      ++shots;
      std::this_thread::sleep_for(std::chrono::duration<double>(0.6));  // 깊이 몇 장이 모인다 (벽시계)
    }
  }
  std::string ignore;
  (void)arm_pose(handle, generation, {}, "cruise", ignore);  // 주행 자세로

  // 3) 결과: 그 마커의 형태 (누적된 것)
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  for (const auto& m : markers.markers) {
    if (m.name != target) continue;
    auto j = srf::Json::object();
    j["scale"] = srf::Json::array();
    for (const double v : {m.scale.x, m.scale.y, m.scale.z}) j["scale"].push(std::round(v * 1000.0) / 1000.0);
    for (const auto& kv : m.properties)
      if (kv.key == "views" || kv.key == "top" || kv.key == "seen" || kv.key == "pose") j[kv.key] = kv.value;
    result["shape"] = j;
  }
  result["shots"] = shots;
  if (shots == 0) return done({"failed", "형태 스캔: 갈 수 있는 팔 자세가 없다"});
  return done({"done", "형태 스캔: " + target + " — " + std::to_string(shots) + " 자세"});
}

}  // namespace srf_recycling_ws
