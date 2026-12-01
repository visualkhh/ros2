#include <string>
#include <vector>

#include "nodes/vlm/vlm.hpp"
#include "test_framework.hpp"

// VLM 맥락 한 줄은 학습(ml/vlm/vqa.py context_line)과 글자까지 같아야 한다 — ml/vlm/test_vqa.py 와 같은 값
SRF_TEST(vlm_marker_context_matches_training_format) {
  using srf_recycling_ws::MarkerBox;
  using srf_recycling_ws::norm_coord;
  const auto box = [](int x0, int y0, int x1, int y1) {
    return std::array<int, 4>{norm_coord(x0, 640), norm_coord(y0, 480), norm_coord(x1, 640), norm_coord(y1, 480)};
  };
  const std::string ctx = srf_recycling_ws::marker_context(
      {MarkerBox{"work_mat", "pick", box(72, 260, 411, 431)}, MarkerBox{"bin_can", "drop", box(500, 100, 600, 200)}});
  CHECK_EQ(std::string("Map markers in view: bin_can (drop) [781,208,938,417]; work_mat (pick) [113,542,642,898]."), ctx);
  CHECK_EQ(std::string("Map markers in view: none."), srf_recycling_ws::marker_context({}));
}

// 투영: 카메라 앞 1 m 바닥의 마커는 화면 아래쪽 가운데, 뒤에 있으면 안 보인다
SRF_TEST(vlm_project_marker) {
  srf::msgs::MapMarker m;
  m.name = "bin_can";
  m.kind = "drop";
  m.pose.position = {0.0, 0.0, 0.1};
  m.pose.orientation.w = 1.0;
  m.scale = {0.24, 0.24, 0.1};
  // optical: x 오른쪽, y 아래, z 앞. map 원점이 카메라 앞 1 m, 0.3 m 아래
  srf::msgs::Transform t;
  t.translation = {0.0, 0.3, 1.0};
  t.rotation = {0.7071067811865476, 0.0, 0.0, 0.7071067811865476};  // map z(위) → optical -y
  const auto px = srf_recycling_ws::project_marker(m, t, 465.6, 465.6, 320, 240, 640, 480);
  CHECK(px.has_value());
  if (px) {
    CHECK((*px)[0] < 320 && (*px)[2] > 320);  // 가운데를 걸친다
    CHECK((*px)[1] > 240);                    // 카메라보다 아래
  }
  t.translation = {0.0, 0.3, -1.0};  // 뒤
  CHECK(!srf_recycling_ws::project_marker(m, t, 465.6, 465.6, 320, 240, 640, 480).has_value());
}

// 깊이로 물체 찾기: 바닥 평면 위에 놓인 상자(물품)를 합성 깊이에서 찾아 중심 3D 를 돌려준다.
//   bbox 가 한참 빗나가도 (덩어리와 겹치기만 하면) 덩어리 중심을 잡고, 아무것도 없으면 nullopt.
SRF_TEST(vlm_find_object_snaps_to_depth_blob) {
  using namespace srf_recycling_ws;
  constexpr int W = 424, H = 240;
  const double fx = 300.0, fy = 300.0, cx = W / 2.0, cy = H / 2.0;
  // 카메라: base_link 에서 앞 0.10 m, 높이 0.25 m, 수평 시선 (optical z = base x, optical x = -base y, optical y = -base z)
  srf::msgs::Transform base_from_optical;
  base_from_optical.translation = {0.10, 0.0, 0.25};
  // 회전: optical → base (z→x, x→-y, y→-z) 를 쿼터니언으로: R = [[0,0,1],[-1,0,0],[0,-1,0]]
  base_from_optical.rotation = {-0.5, 0.5, -0.5, 0.5};
  const auto point_of = [&](double bx, double by, double bz) {  // base_link 점 → 화소/깊이
    const double ox = -(by), oy = -(bz - 0.25), oz = bx - 0.10;
    return std::array<double, 3>{cx + fx * ox / oz, cy + fy * oy / oz, oz};
  };
  // 합성 깊이: 바닥 (base z=-0.01) 과 물체 (앞 1.00 m, 좌우 0.05 m, 반지름 0.035 m 원통, 높이 0.12 m 서 있다)
  std::vector<std::uint16_t> depth(static_cast<std::size_t>(W) * H, 0);
  const double target_x = 1.00, target_y = 0.05, radius = 0.035, height = 0.12;
  for (int y = 0; y < H; ++y) {
    for (int x = 0; x < W; ++x) {
      const double rx = (x - cx) / fx, ry = (y - cy) / fy;  // 광학 광선 (z=1)
      // 바닥: base z = -0.01 → 광선이 아래로 향할 때
      // base 좌표 광선 방향 d = (1, -rx, -ry), 시작 (0.10, 0, 0.25)
      const double dz = -ry;
      double t_floor = dz < -1e-6 ? (-0.01 - 0.25) / dz : 1e9;  // 광선 거리 (x 방향 성분이 1 이므로 optical z 와 같다)
      double t = t_floor;
      // 원통 (수직축 base (target_x, target_y)): xy 평면에서 광선-원 교차
      const double ax = 1.0, ay = -rx;
      const double ox = 0.10 - target_x, oy = 0.0 - target_y;
      const double a = ax * ax + ay * ay, b = 2 * (ox * ax + oy * ay), c = ox * ox + oy * oy - radius * radius;
      const double disc = b * b - 4 * a * c;
      if (disc >= 0) {
        const double t_hit = (-b - std::sqrt(disc)) / (2 * a);
        const double z_hit = 0.25 + dz * t_hit;
        if (t_hit > 0 && z_hit >= -0.01 && z_hit <= -0.01 + height && t_hit < t) t = t_hit;
      }
      if (t < 1e8) depth[static_cast<std::size_t>(y) * W + x] = static_cast<std::uint16_t>(std::lround(t * 1000.0));
    }
  }
  DepthCamera camera;
  camera.fx = fx;
  camera.fy = fy;
  camera.cx = cx;
  camera.cy = cy;
  camera.width = W;
  camera.height = H;
  const auto pix = point_of(target_x, target_y, 0.05);
  // 1) bbox 가 물체 위에 있을 때
  const std::array<int, 4> good{static_cast<int>(pix[0]) - 8, static_cast<int>(pix[1]) - 20, static_cast<int>(pix[0]) + 8, static_cast<int>(pix[1]) + 20};
  const auto found = find_object(depth, camera, base_from_optical, good, -0.010, radius);
  CHECK(found.has_value());
  if (found) {
    CHECK_NEAR(target_x, found->center.x, 0.02);  // 중심 오차 2 cm 안
    CHECK_NEAR(target_y, found->center.y, 0.02);
    CHECK_NEAR(-0.01 + height / 2, found->center.z, 0.03);
  }
  // 2) bbox 가 물체에서 옆으로 한참 (폭의 절반) 빗나가 걸쳐만 있어도 같은 물체
  std::array<int, 4> off = good;
  off[0] += 14;
  off[2] += 14;
  const auto snapped = find_object(depth, camera, base_from_optical, off, -0.010, radius);
  CHECK(snapped.has_value());
  if (snapped) CHECK_NEAR(target_x, snapped->center.x, 0.02);
  // 2-1) bbox 가 물체와 겹치지도 않지만 가까이 있으면 가장 가까운 덩어리
  std::array<int, 4> miss = good;
  miss[0] += 50;
  miss[2] += 50;
  const auto nearest = find_object(depth, camera, base_from_optical, miss, -0.010, radius);
  CHECK(nearest.has_value());
  if (nearest) CHECK_NEAR(target_x, nearest->center.x, 0.02);
  // 3) 아무것도 없는 곳 → nullopt (바닥만)
  const std::array<int, 4> empty{10, 20, 40, 50};
  CHECK(!find_object(depth, camera, base_from_optical, empty, -0.010, radius).has_value());
}
