// object_detector 검출기 답 읽기 · 깊이 → 3D (object_detector/perception)
#include <cmath>
#include <cstdint>
#include <vector>

#include "nodes/object_detector/perception.hpp"
#include "srf/tf/math.hpp"
#include "test_framework.hpp"


SRF_TEST(object_detector_parses_detector_reply) {
  using namespace srf_recycling_ws::detector;
  std::string error;
  const auto seen = parse_detect_reply(
      R"({"ok":true,"objects":[{"category":"can","label":"coca_cola_250ml","bbox":[10,20,110,220]},{"category":"bin","label":"pet","bbox":[0,0,0,0]}],)"
      R"("tags":[{"id":32,"center":[500,400],"bbox":[450,350,550,450]}]})",
      error);
  CHECK(seen.has_value());
  CHECK_EQ(std::size_t{1}, seen->objects.size());  // 넓이 0 인 상자는 버린다
  CHECK_EQ(std::string("coca_cola_250ml"), seen->objects[0].label);
  CHECK_NEAR(200.0, seen->objects[0].height(), 1e-9);
  CHECK_EQ(std::size_t{1}, seen->tags.size());
  CHECK_EQ(32, seen->tags[0].id);
  CHECK(!parse_detect_reply(R"({"ok":false,"error":"x"})", error));
  CHECK(!parse_detect_reply("not json", error));
}

// 깊이 → 3D: 바닥 위 상자 하나가 있는 합성 깊이 (카메라가 바닥을 수직으로 내려다본다)
SRF_TEST(object_detector_locates_object_on_floor_from_depth) {
  using namespace srf_recycling_ws::detector;
  Frame frame;
  constexpr int w = 64, h = 48;
  frame.model.color_hfov_deg = 60.0;
  frame.model.depth_hfov_deg = 60.0;
  frame.model.depth_vfov_deg = 2.0 * std::atan(std::tan(30.0 * M_PI / 180.0) * h / w) * 180.0 / M_PI;
  frame.color.width = w;
  frame.color.height = h;
  frame.color.encoding = "rgb8";
  frame.depth.width = w;
  frame.depth.height = h;
  frame.depth.encoding = "16UC1";
  frame.depth.step = w * 2;
  frame.depth.data.assign(static_cast<std::size_t>(w * h * 2), 0);
  // 카메라: base_link (0.3, 0, 0.5) 에서 바로 아래를 본다. 광학 z(앞) = -base z, 광학 x(오른쪽) = -base y, 광학 y(아래) = -base x
  frame.base_from_camera.translation = {0.3, 0.0, 0.5};
  frame.base_from_camera.rotation = srf::tfmath::from_rpy(M_PI, 0.0, -M_PI / 2.0);
  const auto set = [&](int x, int y, int mm) {
    const std::size_t at = static_cast<std::size_t>(y * w + x) * 2;
    frame.depth.data[at] = static_cast<std::uint8_t>(mm & 0xFF);
    frame.depth.data[at + 1] = static_cast<std::uint8_t>(mm >> 8);
  };
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) set(x, y, 510);  // 바닥 (base_link z = -0.01)
  }
  for (int y = 20; y < 28; ++y) {
    for (int x = 28; x < 36; ++x) set(x, y, 450);  // 6 cm 높이 물체, 화면 가운데
  }
  const auto at = locate_object(frame, {28.0 * 1000 / w, 20.0 * 1000 / h, 36.0 * 1000 / w, 28.0 * 1000 / h}, 0.0);
  CHECK(at.has_value());
  CHECK_NEAR(0.3, at->x, 0.02);
  CHECK_NEAR(0.0, at->y, 0.02);
  CHECK(at->z > 0.0 && at->z < 0.06);
  // 바로 위에서 보면 보이는 면이 윗면이다 → 반지름을 수평으로 더하지 않는다 (옆에서 볼 때만 앞면 → 중심)
  const auto above = locate_object(frame, {28.0 * 1000 / w, 20.0 * 1000 / h, 36.0 * 1000 / w, 28.0 * 1000 / h}, 0.033);
  CHECK(above.has_value());
  CHECK_NEAR(0.3, above->x, 0.01);
  CHECK_NEAR(0.0, above->y, 0.01);
}

// base_link 점 → 영상 좌표: 위 합성 카메라(0.3,0,0.5 에서 바로 아래)의 바로 아래 점은 화면 가운데, +y(왼쪽)는 화면 왼쪽
SRF_TEST(object_detector_projects_base_point_to_image) {
  using namespace srf_recycling_ws::detector;
  Frame frame;
  frame.color.width = 640;
  frame.color.height = 360;
  frame.model.color_hfov_deg = 69.0;
  frame.base_from_camera.translation = {0.3, 0.0, 0.5};
  frame.base_from_camera.rotation = srf::tfmath::from_rpy(M_PI, 0.0, -M_PI / 2.0);
  const auto center = project(frame, {0.3, 0.0, 0.0});
  CHECK(center.has_value());
  CHECK_NEAR(500.0, (*center)[0], 1e-6);
  CHECK_NEAR(500.0, (*center)[1], 1e-6);
  const auto left = project(frame, {0.3, 0.1, 0.0});
  CHECK((*left)[0] < 500.0);
  CHECK(!project(frame, {0.3, 0.0, 0.9}));  // 카메라 위(뒤)
  // 거꾸로: 화면 점 → 바닥 점 (가운데 = 바로 아래, 왼쪽 점 = +y)
  const auto floor = floor_point(frame, 500.0, 500.0);
  CHECK(floor.has_value());
  CHECK_NEAR(0.3, floor->x, 1e-6);
  CHECK_NEAR(0.0, floor->y, 1e-6);
  const auto back = floor_point(frame, (*left)[0], (*left)[1]);
  CHECK_NEAR(0.1, back->y, 1e-6);
}

// 깊이 덩어리의 긴 축: 누운 물체(앞뒤로 긴 덩어리)는 길쭉하고, 방향이 x 축(0°)에 가깝다
SRF_TEST(object_detector_shape_gives_long_axis) {
  using namespace srf_recycling_ws::detector;
  Frame frame;
  constexpr int w = 64, h = 48;
  frame.model.color_hfov_deg = 60.0;
  frame.model.depth_hfov_deg = 60.0;
  frame.model.depth_vfov_deg = 2.0 * std::atan(std::tan(30.0 * M_PI / 180.0) * h / w) * 180.0 / M_PI;
  frame.color.width = w;
  frame.color.height = h;
  frame.depth.width = w;
  frame.depth.height = h;
  frame.depth.encoding = "16UC1";
  frame.depth.step = w * 2;
  frame.depth.data.assign(static_cast<std::size_t>(w * h * 2), 0);
  frame.base_from_camera.translation = {0.3, 0.0, 0.5};
  frame.base_from_camera.rotation = srf::tfmath::from_rpy(M_PI, 0.0, -M_PI / 2.0);  // 바로 아래, 화면 위 = base +x
  const auto set = [&](int x, int y, int mm) {
    const std::size_t at = static_cast<std::size_t>(y * w + x) * 2;
    frame.depth.data[at] = static_cast<std::uint8_t>(mm & 0xFF);
    frame.depth.data[at + 1] = static_cast<std::uint8_t>(mm >> 8);
  };
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) set(x, y, 510);
  }
  for (int y = 12; y < 36; ++y) {
    for (int x = 29; x < 35; ++x) set(x, y, 460);  // 화면 세로로 긴 덩어리 = base x 방향으로 긴 물체
  }
  const auto shape = locate_shape(frame, {29.0 * 1000 / w, 12.0 * 1000 / h, 35.0 * 1000 / w, 36.0 * 1000 / h}, 0.0);
  CHECK(shape.has_value());
  CHECK(shape->elongation > 2.0);
  CHECK(std::abs(std::sin(shape->axis_yaw)) < 0.2);  // 0° (또는 180°) 가까이
}