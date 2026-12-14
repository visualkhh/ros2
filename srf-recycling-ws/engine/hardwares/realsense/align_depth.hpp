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

// 시뮬 깊이를 실기 D435 처럼 (시뮬 d435_depth.hpp render_depth 가 쓴다)
constexpr double kStereoBaseline = 0.050;  // 왼쪽 IR ↔ 오른쪽 IR (D435 50 mm, 오른쪽 IR 은 광학 +x)

// 오른쪽 IR 에 안 보이는 점은 스테레오로 못 재 0 이 된다 (실기 2026-12-14 깊이: 그리퍼 · 가까운 물체 왼쪽에 넓은 그림자, 화면 왼쪽 띠).
// 한 줄씩 오른쪽 IR 화소 u_r = u − fx·B/z 로 옮겨 오른쪽 IR 의 z 버퍼를 만들고 (이어진 면은 사이를 채운다), 그보다 먼 점 · u_r < 0 은 0.
// Min-Z 보다 가까워 값이 안 나오는 것 (그리퍼) 도 가리므로 Min-Z 거르기 전에 부른다
inline void stereo_shadow(std::vector<double>& mm, int width, int height, double fx) {
  std::vector<double> ur(static_cast<std::size_t>(width)), right(static_cast<std::size_t>(width));
  for (int v = 0; v < height; ++v) {
    double* row = mm.data() + static_cast<std::size_t>(v) * static_cast<std::size_t>(width);
    std::fill(right.begin(), right.end(), 1e18);
    for (int u = 0; u < width; ++u) ur[u] = row[u] > 0.0 ? u - fx * kStereoBaseline / (row[u] / 1000.0) : 0.0;
    const auto splat = [&](double a, double b, double z) {
      for (int r = std::max(0, static_cast<int>(std::ceil(a))); r <= std::min(width - 1, static_cast<int>(std::floor(b))); ++r) right[r] = std::min(right[r], z);
    };
    for (int u = 0; u < width; ++u) {
      if (row[u] <= 0.0) continue;
      splat(ur[u] - 0.5, ur[u] + 0.5, row[u]);
      // 이웃 사이 (비스듬한 면 · 오른쪽 IR 에만 보이는 틈) 는 먼 쪽 깊이로 채운다 — 먼 쪽보다 뒤의 점만 가리므로 거짓 그림자가 없다
      if (u + 1 < width && row[u + 1] > 0.0) splat(std::min(ur[u], ur[u + 1]), std::max(ur[u], ur[u + 1]), std::max(row[u], row[u + 1]));
    }
    for (int u = 0; u < width; ++u) {
      if (row[u] <= 0.0) continue;
      const long r = std::lround(ur[u]);
      if (r < 0 || (r < width && row[u] > right[r] * 1.02 + 5.0)) row[u] = 0.0;
    }
  }
}

}  // namespace srf_recycling_ws
