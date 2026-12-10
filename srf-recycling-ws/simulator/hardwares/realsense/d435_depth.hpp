#pragma once
// 실기 D435 흉내 (시뮬 카메라 simulator_realsense 와 학습 데이터 dataset 도구가 같이 쓴다):
// color 화각 69° · depth 는 왼쪽 IR 자리 (camera_depth_optical_frame) · 화각 87° · 640x360 · Min-Z 보다 가깝거나 Max-Z 보다 멀면 0 · 가우스 잡음
#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include "render/gpu_renderer.hpp"
#include "render/scene_renderer.hpp"

namespace srf_recycling_ws::sim::d435 {

constexpr double kPi = 3.14159265358979323846;
constexpr double kColorHorizontalFov = 69.0 * kPi / 180.0;  // D435 color (69.4° × 42.5°)
constexpr double kDepthHorizontalFov = 87.0 * kPi / 180.0;  // D435 depth (87° × 58°) — 왼쪽 IR 센서 기준
// 깊이 최소 거리 (Min-Z): 848x480 에서 약 16.8 cm, 가로 해상도에 비례 (Intel D4xx 튜닝 가이드) → 640x360 약 12.7 cm. 그보다 가까우면 0 (값 없음)
constexpr double kDepthMinZ = 0.168 * 640.0 / 848.0;
constexpr double kDepthMaxZ = 10.0;
constexpr int kDepthWidth = 640, kDepthHeight = 360;  // 실기 D435 depth 스트림과 같은 크기 (color 와 같은 16:9, 2026-12-10)
constexpr double kDepthSigma = 0.005;                 // 깊이 잡음 표준편차 (m)

// world_from_optical: 로봇 메시의 camera_depth_optical_frame 자세
inline render::Camera depth_camera(const render::Pose& world_from_optical) {
  render::Camera camera;
  camera.width = kDepthWidth;
  camera.height = kDepthHeight;
  camera.set_fov(kDepthHorizontalFov);
  camera.world_from_optical = world_from_optical;
  return camera;
}

// depth 만 따로 그린다 (슈퍼샘플·화소 잡음 없이) → 16비트 mm (0 = 없음). rng 가 있으면 sigma (m) 가우스 잡음
inline std::vector<std::uint16_t> render_depth(const render::Camera& camera, const std::vector<render::Instance>& instances,
                                               const render::Lighting& lighting, render::RenderOptions options, std::mt19937* rng,
                                               double sigma = kDepthSigma) {
  options.supersample = 1;
  options.noise = 0.0F;
  options.ids = false;
  render::Frame frame;
  render::render_camera(camera, instances, lighting, frame, options);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::vector<std::uint16_t> out(frame.depth_mm.size());
  for (std::size_t i = 0; i < frame.depth_mm.size(); ++i) {
    double millimeters = frame.depth_mm[i];
    if (millimeters < kDepthMinZ * 1000.0 || millimeters > kDepthMaxZ * 1000.0) millimeters = 0.0;
    if (millimeters > 0.0 && rng != nullptr) millimeters = std::clamp(millimeters + normal(*rng) * sigma * 1000.0, 1.0, 65535.0);
    out[i] = static_cast<std::uint16_t>(millimeters);
  }
  return out;
}

}  // namespace srf_recycling_ws::sim::d435
