// depth → color 정렬 (align_depth_to_color)
#include "hardwares/realsense/align_depth.hpp"
#include "test_framework.hpp"

using srf_recycling_ws::align_depth_to_color;
using srf_recycling_ws::CameraExtrinsics;
using srf_recycling_ws::CameraIntrinsics;
using srf_recycling_ws::stereo_shadow;

SRF_TEST(align_depth_identity_fills_without_holes) {
  const CameraIntrinsics k{4, 3, 2.0, 2.0, 1.5, 1.0};
  const std::vector<std::uint16_t> depth(12, 700);
  CHECK(align_depth_to_color(depth, k, k, CameraExtrinsics{}) == depth);
}

SRF_TEST(align_depth_shift_nearest_and_holes) {
  // 같은 내부값, color 가 depth 보다 0.1 m 왼쪽 (t.x = +0.1): z 1 m 점은 fx·0.1/1 = 2 px 오른쪽으로
  const CameraIntrinsics k{6, 1, 20.0, 20.0, 2.5, 0.0};
  CameraExtrinsics e;
  e.t[0] = 0.1;
  const auto out = align_depth_to_color({1000, 0, 0, 0, 0, 0}, k, k, e);
  CHECK_EQ(0, out[0]);  // 빈 곳은 0
  CHECK_EQ(1000, out[2]);
  CHECK_EQ(1000, out[3]);  // 모서리 반올림 양 끝 포함 (librealsense 처럼 한 칸 겹친다)
  CHECK_EQ(0, out[5]);
  // 두 점이 같은 픽셀로: 가까운 것 (z 0.5 m 는 4 px, z 1 m 는 2 px 옮겨 둘 다 4 번)
  const auto near = align_depth_to_color({500, 0, 1000, 0, 0, 0}, k, k, e);
  CHECK_EQ(500, near[4]);
  // 카메라 뒤 · 화면 밖은 버린다
  e.t[2] = -2.0;
  CHECK_EQ(0, align_depth_to_color({1000, 0, 0, 0, 0, 0}, k, k, e)[2]);
}

SRF_TEST(stereo_shadow_left_of_near_object_and_left_band) {
  // fx 100, B 0.05: 1 m → 5 px, 0.1 m → 50 px 시차. 0.1 m 물체 (u 60~69) 가 1 m 바닥을 가린다
  std::vector<double> row(100, 1000.0);
  for (int u = 60; u < 70; ++u) row[static_cast<std::size_t>(u)] = 100.0;
  stereo_shadow(row, 100, 1, 100.0);
  CHECK_EQ(0.0, row[2]);      // 왼쪽 띠: u_r = 2 − 5 < 0
  CHECK_EQ(1000.0, row[14]);  // u_r 9: 물체 (오른쪽 IR 10~19) 바로 옆, 보인다
  CHECK_EQ(0.0, row[15]);     // 그림자: u 15~24 (u_r 10~19) 는 오른쪽 IR 에서 물체 뒤
  CHECK_EQ(0.0, row[24]);
  CHECK_EQ(1000.0, row[25]);
  CHECK_EQ(1000.0, row[50]);  // 물체 왼쪽이라도 오른쪽 IR 에 보이면 그대로
  CHECK_EQ(100.0, row[65]);   // 물체 자신은 남는다
  CHECK_EQ(1000.0, row[80]);  // 물체 오른쪽은 그대로
}
