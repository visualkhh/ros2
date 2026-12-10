#pragma once
// depth → color 정렬 (ROS realsense aligned_depth_to_color · librealsense align 과 같은 방식, 순수 함수 — 엔진 노드 · 시뮬 dataset 도구가 같이 쓴다):
// depth 픽셀의 두 모서리 (u±0.5, v±0.5) 를 그 깊이로 3D → color_from_depth → color 내부값으로 투영해 두 모서리를 반올림한 사각형을 (양 끝 포함) 채운다.
// 양 끝을 다 넣어 이웃 depth 픽셀과 한 칸씩 겹친다 (librealsense 와 같다) — 반 열린 구간이면 잡음으로 생긴 0.1 px 틈이 세로 줄 구멍이 된다.
// 같은 color 픽셀에 여러 점이 오면 가까운 것, 빈 곳은 0 (구멍 메우기 없음). 값은 depth 원래 값 (mm, librealsense 처럼).
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace srf_recycling_ws {

struct CameraIntrinsics {
  int width = 0, height = 0;
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
};

// color_from_depth: p_color = r · p_depth + t (r 행 우선 3x3, t m)
struct CameraExtrinsics {
  double r[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  double t[3] = {0, 0, 0};
};

inline std::vector<std::uint16_t> align_depth_to_color(const std::vector<std::uint16_t>& depth_mm, const CameraIntrinsics& depth,
                                                       const CameraIntrinsics& color, const CameraExtrinsics& color_from_depth) {
  std::vector<std::uint16_t> out(static_cast<std::size_t>(color.width) * static_cast<std::size_t>(color.height), 0);
  const auto& r = color_from_depth.r;
  const auto& t = color_from_depth.t;
  const auto project = [&](double u, double v, double z, double& px, double& py) {
    const double x = (u - depth.cx) / depth.fx * z, y = (v - depth.cy) / depth.fy * z;
    const double cz = r[6] * x + r[7] * y + r[8] * z + t[2];
    if (cz <= 1e-6) return false;
    px = color.fx * (r[0] * x + r[1] * y + r[2] * z + t[0]) / cz + color.cx;
    py = color.fy * (r[3] * x + r[4] * y + r[5] * z + t[1]) / cz + color.cy;
    return true;
  };
  for (int v = 0; v < depth.height; ++v) {
    for (int u = 0; u < depth.width; ++u) {
      const std::uint16_t mm = depth_mm[static_cast<std::size_t>(v) * static_cast<std::size_t>(depth.width) + static_cast<std::size_t>(u)];
      if (mm == 0) continue;
      double ax = 0, ay = 0, bx = 0, by = 0;
      if (!project(u - 0.5, v - 0.5, mm / 1000.0, ax, ay) || !project(u + 0.5, v + 0.5, mm / 1000.0, bx, by)) continue;
      const int x0 = std::max(0, static_cast<int>(std::floor(std::min(ax, bx) + 0.5)));
      const int y0 = std::max(0, static_cast<int>(std::floor(std::min(ay, by) + 0.5)));
      const int x1 = std::min(color.width - 1, static_cast<int>(std::floor(std::max(ax, bx) + 0.5)));
      const int y1 = std::min(color.height - 1, static_cast<int>(std::floor(std::max(ay, by) + 0.5)));
      for (int y = y0; y <= y1; ++y) {
        for (int x = x0; x <= x1; ++x) {
          auto& cell = out[static_cast<std::size_t>(y) * static_cast<std::size_t>(color.width) + static_cast<std::size_t>(x)];
          cell = cell == 0 ? mm : std::min(cell, mm);
        }
      }
    }
  }
  return out;
}

}  // namespace srf_recycling_ws
