// 둘러보기 스킬 (끝이 있는 것, 바퀴 · 팔 · 그리퍼 · 카메라): 선 자리에서 검출을 켜고 look_around() (팔 세 높이로 joint1 을 끝에서 끝까지 —
//   못 간 자세가 있으면 몸 반 바퀴) 로 둘러본 뒤 주행 자세로. 결과: 그동안 새로 생긴 물체 마커 (object_detector)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

std::vector<srf::msgs::MapMarker> new_markers(const srf::msgs::MapMarkers& before, const srf::msgs::MapMarkers& after, double same_m) {
  std::vector<srf::msgs::MapMarker> out;
  for (const auto& m : after.markers) {
    if (m.owner != "object_detector") continue;
    // 이름이 같거나 same_m 안에 전부터 있던 것은 새것이 아니다 — 검출 트랙이 다시 잡히면 같은 물체가 새 이름 (can_1 → pet_5) 으로 왔다 (시뮬 seed 42)
    const bool had = std::any_of(before.markers.begin(), before.markers.end(), [&](const srf::msgs::MapMarker& b) {
      return b.owner == "object_detector" && (b.name == m.name || std::hypot(b.pose.position.x - m.pose.position.x, b.pose.position.y - m.pose.position.y) < same_m);
    });
    if (!had) out.push_back(m);
  }
  return out;
}

MissionManager::SkillEnd MissionManager::skill_look_around(Handle& handle, int generation, srf::Json& result) {
  publish_status("running", "look_around", "제자리 둘러보기");
  set_phase("둘러보기");
  const auto snapshot = [&] {
    std::lock_guard<std::mutex> lock(mutex_);
    return markers_;
  };
  const auto before = snapshot();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    wanted_.clear();  // 찾는 종류 없음 — look_around() 가 무엇이 보여도 멈추지 않고 끝까지 본다 (분리수거는 시작할 때 다시 채운다)
    found_.reset();
  }
  set_watch(true);
  const double t0 = now();
  std::string error;
  const auto d = look_around(handle, generation, error);
  // shortcut: 마지막 영상의 검출이 마커가 될 시간을 벽시계로 기다린다 (검출기는 배속을 모른다) — 검출기가 "다 처리했다" 를 알리면 그것으로
  if (d != Drive::Stopped) std::this_thread::sleep_for(std::chrono::duration<double>(pol_.search.first_detect_wait_s));
  set_watch(false);
  const auto after = snapshot();
  auto list = srf::Json::array();
  for (const auto& m : new_markers(before, after)) {
    auto j = srf::Json::object();
    j["name"] = m.name;
    for (const auto& kv : m.properties)
      if (kv.key == "category") j["category"] = kv.value;
    j["x"] = std::round(m.pose.position.x * 1000.0) / 1000.0;
    j["y"] = std::round(m.pose.position.y * 1000.0) / 1000.0;
    list.push(j);
  }
  const auto count = [](const srf::msgs::MapMarkers& k) {
    std::int64_t n = 0;
    for (const auto& m : k.markers) n += m.owner == "object_detector";
    return n;
  };
  result["new_markers"] = list;
  result["before"] = count(before);
  result["after"] = count(after);
  result["took_s"] = std::round((now() - t0) * 10.0) / 10.0;
  if (d == Drive::Stopped) return {"stopped", "둘러보기: 중지"};
  if (d == Drive::Failed) return {"failed", "둘러보기: " + error};
  return {"done", "둘러봤다 — 새 마커 " + std::to_string(list.as_array().size()) + "개"};
}

}  // namespace srf_recycling_ws
