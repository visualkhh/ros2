// 오브젝트 형태 스캔 스킬 (끝이 있는 것, 팔 · 카메라): 선 자리에서 깊이로 덩어리가 잡힌 곳 (형태 마커 shape_*) 마다 팔을 그쪽으로 겨눠
//   여러 높이 · 좌우 각도에서 보며 깊이를 누적시킨다 (object_detector shape_loop 가 지도 격자에 점을 모아 크기 · 방향을 다시 잰다).
//   곳은 joint1 각도 순으로 (팔이 덜 움직이게). 이미 여러 방향 · 위에서 본 곳은 건너뛴다. 끝나면 주행 자세. 몸은 안 움직인다
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

void MissionManager::shape_watch(bool on) {
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", srf::msgs::SetBoolRequest{on});
    shape_watch_on_ = on;
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 형태 감지 %s 실패: %s", on ? "켜기" : "끄기", e.what());
  }
}

MissionManager::SkillEnd MissionManager::skill_shape_scan(Handle& handle, int generation, srf::Json& result) {
  publish_status("running", "shape_scan", "오브젝트 형태 스캔");
  set_phase("형태 스캔");
  const bool had_shape_watch = shape_watch_on_;  // 이미 켜져 있으면 (형태 감지 · 분리수거) 끝나도 그대로 — 끄면 마커가 다 지워진다
  shape_watch(true);
  const auto done = [&](SkillEnd end) {
    if (!had_shape_watch) shape_watch(false);
    return end;
  };
  const double pan = pol_.search.look_pan_rad;
  const auto prop = [](const srf::msgs::MapMarker& m, const char* key) {
    for (const auto& kv : m.properties)
      if (kv.key == key) return kv.value;
    return std::string();
  };
  struct Spot {
    std::string name;
    double aim = 0.0;  // joint1 (rad)
  };
  // 1) 곳들: 형태 마커 중 1.2 m 안, joint1 이 닿는 방향. 켠 직후면 첫 마커가 올라올 때까지 3 s 기다린다
  std::vector<Spot> spots;
  for (int k = 0; k < 30 && alive(handle, generation) && spots.empty(); ++k) {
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
    for (const auto& m : markers.markers) {
      if (m.name.rfind("shape_", 0) != 0) continue;
      if (std::atoi(prop(m, "views").c_str()) >= 5 && prop(m, "top") == "yes") continue;  // 이미 여러 방향 · 위에서 봤다
      const auto b = srf::tfmath::apply(base_from_map, m.pose.position);
      const double aim = std::atan2(b.y, b.x + kArmYawX);
      if (std::hypot(b.x, b.y) < 1.2 && std::abs(aim) <= pan) spots.push_back({m.name, aim});
    }
    if (spots.empty()) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  if (!alive(handle, generation)) return done({"stopped", "형태 스캔: 중지"});
  if (spots.empty()) return done({"failed", "형태 스캔: 스캔할 곳이 없다 (1.2 m 안에 깊이로 잡힌 덩어리가 없거나 이미 다 봤다)"});
  std::sort(spots.begin(), spots.end(), [](const Spot& a, const Spot& b) { return a.aim < b.aim; });

  // 2) 곳마다: 그쪽 (joint1) 을 가운데로, 높이 셋 × 좌우 다섯 각도. 못 가는 자세는 건너뛴다
  const std::array<double, 5> offsets{0.0, 0.45, -0.45, 0.9, -0.9};  // rad (~26° · 52°)
  int shots = 0;
  std::string error;
  auto scanned = srf::Json::array();
  for (const auto& spot : spots) {
    int here = 0;
    for (const auto& h : pol_.search.look_heights) {
      for (const double off : offsets) {
        srf::msgs::moveit::MoveGroupGoal goal;
        goal.joint_goal = {std::clamp(spot.aim + off, -pan, pan), h[0], h[1], h[2]};
        goal.grip = pol_.pick.grip_open;
        goal.speed = pol_.search.look_speed;
        goal.cartesian = false;
        if (!arm(handle, generation, goal, error)) {
          if (!alive(handle, generation)) return done({"stopped", "형태 스캔: 중지"});
          error.clear();  // 못 가는 자세 — 건너뛴다
          continue;
        }
        ++shots, ++here;
        std::this_thread::sleep_for(std::chrono::duration<double>(0.6));  // 깊이 몇 장이 모인다 (벽시계)
      }
    }
    scanned.push(spot.name);
    logger().info("MissionManager: [형태 스캔] %s — %d 자세", spot.name.c_str(), here);
  }
  std::string ignore;
  (void)arm_pose(handle, generation, {}, "cruise", ignore);  // 주행 자세로

  // 3) 결과: 스캔한 곳마다 지금 형태 (누적된 것)
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  auto shapes = srf::Json::array();
  for (const auto& m : markers.markers) {
    if (m.name.rfind("shape_", 0) != 0) continue;
    auto j = srf::Json::object();
    j["name"] = m.name;
    j["scale"] = srf::Json::array();
    for (const double v : {m.scale.x, m.scale.y, m.scale.z}) j["scale"].push(std::round(v * 1000.0) / 1000.0);
    for (const char* key : {"views", "top", "seen", "pose"}) j[key] = prop(m, key);
    shapes.push(j);
  }
  result["spots"] = scanned;
  result["shapes"] = shapes;
  result["shots"] = shots;
  if (shots == 0) return done({"failed", "형태 스캔: 갈 수 있는 팔 자세가 없다"});
  return done({"done", "형태 스캔: " + std::to_string(spots.size()) + " 곳 · " + std::to_string(shots) + " 자세"});
}

}  // namespace srf_recycling_ws
