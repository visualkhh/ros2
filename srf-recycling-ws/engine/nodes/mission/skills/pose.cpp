// 자세 스킬 (끝이 있는 것, 팔 · 그리퍼): {"skill":"pose","name":"stow"} → artifacts/configs/poses/manipulator.json 의 그 자세로.
//   켜질 때 · OpenCR 가 다시 켜질 때 수납 (boot_) 도 이 스킬로
#include <cmath>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

MissionManager::SkillEnd MissionManager::skill_pose(Handle& handle, int generation, const std::string& name, srf::Json& result) {
  const ArmPose* p = find_pose(poses_, name);
  if (!p) return {"failed", pose_missing(poses_, name)};
  publish_status("running", "pose", p->title + " (" + name + ") 자세로");
  const double t0 = now();
  std::string error;
  const bool ok = arm_pose(handle, generation, {}, name, error);
  std::optional<std::array<double, 5>> q;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    q = joints_;
  }
  const auto list = [](const auto& v, std::size_t n) {
    auto a = srf::Json::array();
    for (std::size_t i = 0; i < n; ++i) a.push(std::round(v[i] * 10000.0) / 10000.0);
    return a;
  };
  result["pose"] = name;
  result["target"] = list(p->joints, 4);
  if (q) result["actual"] = list(*q, 4);
  result["took_s"] = std::round((now() - t0) * 10.0) / 10.0;
  if (!ok) return {alive(handle, generation) ? "failed" : "stopped", p->title + " 자세로 못 갔다: " + error};
  return {"done", p->title + " 자세"};
}

}  // namespace srf_recycling_ws
