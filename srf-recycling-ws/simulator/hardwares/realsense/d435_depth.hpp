#pragma once
// 실기 D435 흉내 (시뮬 카메라 simulator_realsense 와 학습 데이터 dataset 도구가 같이 쓴다):
// color · depth 내부값 = 실기 D435 공장 보정값 · depth 는 왼쪽 IR 자리 (camera_depth_optical_frame) · 640x360 · Min-Z 보다 가깝거나 Max-Z 보다 멀면 0 · 가우스 잡음
#include <algorithm>
#include <cstdint>
#include <random>
#include <vector>

#include "hardwares/realsense/align_depth.hpp"
#include "render/gpu_renderer.hpp"
#include "render/scene_renderer.hpp"

namespace srf_recycling_ws::sim::d435 {

constexpr double kPi = 3.14159265358979323846;
// 실기 pak D435 (serial 261822074109) 640x360 공장 보정값 — rs2 get_intrinsics (2026-12-14). color 70.4° × 43.3° · depth 89.9° × 58.6°.
//   중심점도 화면 가운데가 아니다 (color +5.5 px 오른쪽). 엔진 CameraModel 의 화각 (engine/nodes/detect/perception.hpp) 과 같은 값이다
struct Intrinsics {
  double fx, fy, cx, cy;
};
constexpr Intrinsics kColor640x360{453.971, 453.901, 325.513, 180.969};
constexpr Intrinsics kDepth640x360{320.580, 320.580, 318.867, 178.861};

// camera.width · height 를 정한 뒤 부른다 (640x360 이 아니면 비율대로 늘린다)
inline void set_intrinsics(render::Camera& camera, const Intrinsics& k) {
  const double sx = camera.width / 640.0, sy = camera.height / 360.0;
  camera.fx = k.fx * sx, camera.fy = k.fy * sy, camera.cx = k.cx * sx, camera.cy = k.cy * sy;
}
// 깊이 최소 거리 (Min-Z): 실기 pak D435 640x360 에서 나온 가장 가까운 값 14.2 cm (2026-12-14, 0.1 백분위). 그보다 가까우면 0 (값 없음)
constexpr double kDepthMinZ = 0.142;
constexpr double kDepthMaxZ = 10.0;
constexpr int kDepthWidth = 640, kDepthHeight = 360;  // 실기 D435 depth 스트림과 같은 크기 (color 와 같은 16:9, 2026-12-10)
// 깊이 잡음 표준편차 (m) — 1 m 에서의 값. 실기 D435 스테레오 깊이 오차는 거리² 에 비례한다 (σ ≈ z² · 서브픽셀 0.08 / (fx · 기선 50 mm): 1 m 5 mm · 30 cm 0.5 mm).
//   예전엔 거리와 상관없이 5 mm 라 가까운 물체가 실기보다 거칠고 먼 바닥은 실기보다 고왔다 (사용자 2026-12-14)
constexpr double kDepthSigma = 0.005;
// world_from_optical: 로봇 메시의 camera_depth_optical_frame 자세
inline render::Camera depth_camera(const render::Pose& world_from_optical) {
  render::Camera camera;
  camera.width = kDepthWidth;
  camera.height = kDepthHeight;
  set_intrinsics(camera, kDepth640x360);
  camera.world_from_optical = world_from_optical;
  return camera;
}

// depth 만 따로 그린다 (슈퍼샘플·화소 잡음 없이) → 16비트 mm (0 = 없음). rng 가 있으면 가우스 잡음 σ = sigma (1 m 에서, m) · 거리²
inline std::vector<std::uint16_t> render_depth(const render::Camera& camera, const std::vector<render::Instance>& instances,
                                               const render::Lighting& lighting, render::RenderOptions options, std::mt19937* rng,
                                               double sigma = kDepthSigma) {
  options.supersample = 1;
  options.noise = 0.0F;
  options.ids = false;
  render::Frame frame;
  render::render_camera(camera, instances, lighting, frame, options);
  std::normal_distribution<double> normal(0.0, 1.0);
  std::vector<double> raw(frame.depth_mm.begin(), frame.depth_mm.end());
  srf_recycling_ws::stereo_shadow(raw, camera.width, camera.height, camera.fx);
  std::vector<std::uint16_t> out(raw.size());
  for (std::size_t i = 0; i < raw.size(); ++i) {
    double millimeters = raw[i];
    if (millimeters < kDepthMinZ * 1000.0 || millimeters > kDepthMaxZ * 1000.0) millimeters = 0.0;
    if (millimeters > 0.0 && rng != nullptr) {
      const double z = millimeters / 1000.0;  // m
      millimeters = std::clamp(millimeters + normal(*rng) * sigma * z * z * 1000.0, 1.0, 65535.0);  // σ(z) = σ(1 m) · z²
    }
    out[i] = static_cast<std::uint16_t>(millimeters);
  }
  return out;
}

}  // namespace srf_recycling_ws::sim::d435
