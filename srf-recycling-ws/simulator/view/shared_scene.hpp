#pragma once

#include <mutex>
#include <vector>

#include "render/scene_renderer.hpp"

namespace srf_recycling_ws::sim {

// 시뮬레이션 스레드가 채우고(30Hz) 화면 스레드가 복사해 그린다. 메시는 불변이라 복사가 싸다.
struct SharedScene {
  std::mutex mutex;
  std::vector<render::Instance> instances;
  double next_wall = 0.0;  // 실시간 기준 — 배속과 무관하게 화면 갱신은 60Hz로 제한
};

}  // namespace srf_recycling_ws::sim
