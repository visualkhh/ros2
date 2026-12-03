// 진실 화면 Ctrl+드래그: 월드 점을 화면에 투영하고, 그 화소를 바닥으로 되돌리고, 클릭한 물체를 고르는 계산.
#include <cmath>

#include "render/scene_renderer.hpp"
#include "view/scene_pick.hpp"

#include "test_framework.hpp"

using namespace srf_recycling_ws::sim;

namespace {
render::Camera orbit_camera() {
  render::Camera camera;
  camera.width = 800;
  camera.height = 600;
  camera.set_fov(60.0 * 3.14159265358979 / 180.0);
  camera.world_from_optical = render::Pose::scale_free_look({-1.5, -1.5, 1.8}, {0.0, 0.0, 0.1});
  return camera;
}
}  // namespace

SRF_TEST(scene_edit_ground_point_round_trips_through_projection) {
  const auto camera = orbit_camera();
  const auto pixel = project_point(camera, {0.4, 0.2, 0.0});
  CHECK(pixel.has_value());
  const auto ground = ground_point(camera, pixel->first, pixel->second);
  CHECK(ground.has_value());
  CHECK(std::abs(ground->first - 0.4) < 1e-6 && std::abs(ground->second - 0.2) < 1e-6);
  CHECK(!ground_point(camera, 400.0, -5000.0).has_value());  // 하늘은 바닥이 아니다
}

SRF_TEST(scene_edit_picks_nearest_object_under_cursor) {
  const auto camera = orbit_camera();
  render::Instance item, other, box;
  item.id = 3;      item.pose.t = {0.4, 0.2, 0.0};
  other.id = 4;     other.pose.t = {0.9, -0.3, 0.0};
  box.id = 10001;   box.pose.t = {-0.2, 0.6, 0.0};
  const std::vector<render::Instance> instances{item, other, box};

  auto at = project_point(camera, {0.4, 0.2, 0.06});
  auto hit = pick_object(instances, camera, at->first + 3, at->second - 2);
  CHECK(hit && !hit->obstacle && hit->id == 3);
  at = project_point(camera, {-0.2, 0.6, 0.10});
  hit = pick_object(instances, camera, at->first, at->second);
  CHECK(hit && hit->obstacle && hit->id == 1);  // 장애물은 순번 (10001 → 1)
  CHECK(!pick_object(instances, camera, 5.0, 5.0).has_value());  // 아무것도 없는 곳
}

// 누운 물품: 한 물체가 여러 부품이고 첫 부품이 끝에 있어도, 몸통 가운데를 누르면 그 물체가 잡힌다
SRF_TEST(scene_edit_picks_multi_part_item_by_its_center) {
  const auto camera = orbit_camera();
  render::Instance end_cap, body, other_end;
  end_cap.id = 5;   end_cap.pose.t = {0.30, 0.2, 0.03};   // 누운 캔의 한쪽 끝 부품이 첫 인스턴스
  body.id = 5;      body.pose.t = {0.40, 0.2, 0.03};
  other_end.id = 5; other_end.pose.t = {0.50, 0.2, 0.03};
  const auto center = project_point(camera, {0.40, 0.2, 0.03});
  const auto hit = pick_object({end_cap, body, other_end}, camera, center->first, center->second);
  CHECK(hit && hit->id == 5 && std::abs(hit->x - 0.40) < 1e-9);
}
