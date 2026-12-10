// 줍기 스킬 (끝이 있는 것, 팔 · 바퀴 · 그리퍼 · 카메라): {"skill":"pick", "target": 트랙 id · 마커 이름 · "" (+ 에 가장 가까운 것)}
//   대상은 다가가기와 같이 고르고 (skill_target), 집기 (pick — 다가가 lock on · 집기 준비 자세 · 쥐고 cruise 높이로 든다) 로 쥔 채 끝낸다 (놓지 않는다)
#include <cmath>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_pick(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  const std::string target = args["target"].is_number() ? std::to_string(args["target"].as_int()) : args["target"].as_string();
  publish_status("running", "pick", "줍기" + (target.empty() ? std::string() : ": " + target));
  set_phase("줍기", target);
  set_watch(true);
  struct Leave {
    MissionManager& self;
    ~Leave() {
      self.set_watch(false);
      self.lock_stand_x_ = 0.0;
      self.show_target(std::nullopt);
    }
  } leave{*this};
  const double t0 = now();
  result["target"] = target;
  Target t;
  std::int64_t id = -1;
  std::string error;
  if (!skill_target(handle, generation, target, t, id, error)) return {alive(handle, generation) ? "failed" : "stopped", error};
  result["category"] = t.category;
  result["track"] = id;
  const bool ok = pick(handle, generation, t, error);
  result["took_s"] = std::round((now() - t0) * 10.0) / 10.0;
  if (!ok) return {alive(handle, generation) ? "failed" : "stopped", error};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    held_category_ = eyed_category_.empty() ? t.category : eyed_category_;  // 넣기 · 잡기 확인이 쓴다
  }
  return {"done", t.name + " 를 쥐었다"};
}

}  // namespace srf_recycling_ws
