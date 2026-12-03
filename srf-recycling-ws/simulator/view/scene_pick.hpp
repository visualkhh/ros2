#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <vector>

#include "render/scene_renderer.hpp"

namespace srf_recycling_ws::sim {

// 진실 화면 (GPU·CPU 둘 다) 에서 Ctrl+마우스로 물품·장애물 상자를 집어 옮기는 데 쓰는 계산.
// 물체는 렌더 인스턴스의 id 로 안다: 물품 1.., 장애물 상자 10000 + 순번 (RecyclingWorld::kObstacleIdBase).
struct SceneHit {
  bool obstacle = false;
  int id = 0;     // 물품 번호 (장애물이면 순번)
  double x = 0.0, y = 0.0, z = 0.0;  // 물체 자리 (z = 바닥에서 아래면 높이)
};

// 월드 점 → 화면 화소 (카메라 앞이 아니면 nullopt)
inline std::optional<std::pair<double, double>> project_point(const render::Camera& camera, const render::Vec3& world) {
  const render::Vec3 p = camera.world_from_optical.inverse().apply(world);
  if (p.z <= camera.near) return std::nullopt;
  return std::pair<double, double>{camera.fx * p.x / p.z + camera.cx, camera.fy * p.y / p.z + camera.cy};
}

// 화소 → 바닥(z=0) 위의 월드 점 (하늘을 보면 nullopt)
inline std::optional<std::pair<double, double>> ground_point(const render::Camera& camera, double px, double py) {
  const render::Vec3 d = camera.world_from_optical.rotate({(px - camera.cx) / camera.fx, (py - camera.cy) / camera.fy, 1.0});
  const render::Vec3 o = camera.world_from_optical.t;
  if (d.z >= -1e-6) return std::nullopt;
  const double t = -o.z / d.z;
  return std::pair<double, double>{o.x + d.x * t, o.y + d.y * t};
}

// 클릭한 화소 가까이 보이는 물체 (가장 가까운 것). 한 물체가 여러 부품 (몸통·뚜껑·라벨) 으로 그려지니 같은 id 의 부품 자리를 평균해
// 물체 가운데로 삼는다 (누운 캔은 첫 부품이 한쪽 끝이라 그것만 보면 몸통을 눌러도 멀다). 화면 거리는 그 가운데를 투영해 잰다.
inline std::optional<SceneHit> pick_object(const std::vector<render::Instance>& instances, const render::Camera& camera,
                                           double px, double py) {
  constexpr int kObstacleIdBase = 10000;
  struct Sum {
    double x = 0.0, y = 0.0, z = 0.0, z_min = 1e9;
    int n = 0;
  };
  std::vector<std::pair<int, Sum>> sums;
  for (const auto& instance : instances) {
    if (instance.id < 1) continue;
    auto it = std::find_if(sums.begin(), sums.end(), [&](const auto& s) { return s.first == instance.id; });
    if (it == sums.end()) {
      sums.emplace_back(instance.id, Sum{});
      it = sums.end() - 1;
    }
    it->second.x += instance.pose.t.x;
    it->second.y += instance.pose.t.y;
    it->second.z += instance.pose.t.z;
    it->second.z_min = std::min(it->second.z_min, instance.pose.t.z);
    ++it->second.n;
  }
  std::optional<SceneHit> best;
  double best_distance = 1e9;
  for (const auto& [id, sum] : sums) {
    const bool obstacle = id >= kObstacleIdBase;
    const double cx = sum.x / sum.n, cy = sum.y / sum.n, cz = sum.z / sum.n;
    const auto screen = project_point(camera, {cx, cy, obstacle ? 0.10 : std::max(cz, 0.03)});
    if (!screen) continue;
    const double d = std::hypot(screen->first - px, screen->second - py);
    const double limit = obstacle ? 55.0 : 36.0;
    if (d < limit && d < best_distance) {
      best_distance = d;
      best = SceneHit{obstacle, obstacle ? id - kObstacleIdBase : id, cx, cy, std::max(0.0, sum.z_min)};
    }
  }
  return best;
}

// 시뮬레이터에 보내는 편집 JSON. extra 는 ",\"x\":1.0" 처럼 앞에 쉼표가 붙은 나머지 필드.
inline std::string edit_json(const std::string& action, const SceneHit& hit, const std::string& extra = {}) {
  return std::string("{\"action\":\"") + action + "\",\"kind\":\"" + (hit.obstacle ? "obstacle" : "item") + "\",\"" +
         (hit.obstacle ? "index" : "id") + "\":" + std::to_string(hit.id) + extra + "}";
}
inline std::string field(const char* name, double value) { return std::string(",\"") + name + "\":" + std::to_string(value); }

// 위아래 끌기: 물체 자리의 1 m 높이가 화면에서 몇 화소인지로 화면 위로 끈 만큼을 높이로 바꾼다
inline double pixels_per_meter_up(const render::Camera& camera, double x, double y, double z) {
  const auto a = project_point(camera, {x, y, z}), b = project_point(camera, {x, y, z + 1.0});
  return a && b ? std::max(1.0, std::abs(a->second - b->second)) : 300.0;
}

}  // namespace srf_recycling_ws::sim
