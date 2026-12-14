// 오브젝트 형태 스캔 스킬 (끝이 있는 것, 팔 · 카메라): 형태 감지 (깊이로 3D 마킹) 를 켜고 팔 행동 shape_scan (artifacts/configs/poses/manipulator.json) 을 한다 —
//   스캔 자세 (joint2 0° · joint3 −90° · joint4 90°, 그리퍼 닫음) 에서 joint1 을 180° → −180° 한 바퀴, joint4 117° 로 바꿔 −180° → 180° 한 바퀴 (사용자 2026-12-13).
//   그동안 object_detector shape_loop 가 지도 격자에 깊이 점을 모아 shape_* 마커를 만든다. 끝나면 찍힌 형태 마커를 결과로. 형태 감지는 켠 채로 둔다 (마커가 남아 다음 단계가 쓴다)
#include <cmath>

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

MissionManager::SkillEnd MissionManager::skill_shape_scan(Handle& handle, int generation, srf::Json& result, const std::function<bool()>& stop) {
  publish_status("running", "shape_scan", "오브젝트 형태 스캔");
  set_phase("형태 스캔");
  shape_watch(true);  // 끝나도 켠 채로 둔다 — 끄면 찍은 마커가 다 지워져 다음 접근이 대상을 못 찾았다 (사용자 2026-12-13)
  set_watch(true);    // YOLO 도 — 형태 마커에 종류 표가 모인다 (depth 설정 require_yolo 면 표가 있어야 마커가 나온다, 2026-12-14)
  srf::Json action = srf::Json::object();
  const auto e = skill_action(handle, generation, "shape_scan", action, stop);
  result["cut"] = action["cut"].as_bool(false);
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
    j["x"] = std::round(m.pose.position.x * 1000.0) / 1000.0;
    j["y"] = std::round(m.pose.position.y * 1000.0) / 1000.0;
    j["scale"] = srf::Json::array();
    for (const double v : {m.scale.x, m.scale.y, m.scale.z}) j["scale"].push(std::round(v * 1000.0) / 1000.0);
    for (const auto& kv : m.properties)
      if (kv.key == "pose" || kv.key == "views" || kv.key == "seen") j[kv.key] = kv.value;
    shapes.push(j);
  }
  result["action"] = action;
  result["shapes"] = shapes;
  logger().info("MissionManager: [형태 스캔] 행동 %s (%s) — 형태 마커 %zu 개", e.state.c_str(), e.detail.c_str(), shapes.as_array().size());
  if (e.state != "done") return {e.state, "형태 스캔: " + e.detail};
  return {"done", "형태 스캔: 형태 마커 " + std::to_string(shapes.as_array().size()) + " 개"};
}

}  // namespace srf_recycling_ws
