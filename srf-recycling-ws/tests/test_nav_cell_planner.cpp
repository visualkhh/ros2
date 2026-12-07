// nav_cell_planner: 셀·게이트로 길 찾기 · 탐색 경로 (셀 목록, 되풀이)
#include "nodes/nav/nav_cell_planner.hpp"
#include "test_framework.hpp"

namespace {

srf::msgs::MapZone box(const char* name, const char* kind, double x0, double y0, double x1, double y1) {
  srf::msgs::MapZone z;
  z.name = name;
  z.kind = kind;
  z.shape = "box";
  z.pose.position = {(x0 + x1) / 2, (y0 + y1) / 2, 0.0};
  z.size = {x1 - x0, y1 - y0, 0.0};
  return z;
}

// 셀 셋이 한 줄: A(0~1) | B(1~2) | C(2~3), 높이 0~1. 게이트 A|B 는 x=1, B|C 는 x=2 (y 0.4~0.6)
srf::msgs::MapMarkers row_of_three() {
  srf::msgs::MapMarkers m;
  // g_bc 는 선 게이트 (path 두 점) — 일부러 C 쪽에서 B 쪽으로 그었다 (방향은 상관없다)
  srf::msgs::MapZone line;
  line.name = "g_bc";
  line.kind = "gate";
  line.shape = "path";
  line.polygon = {{2.1, 0.5, 0.0}, {1.9, 0.5, 0.0}};
  line.pose.position = {2.0, 0.5, 0.0};
  m.zones = {box("A", "cell", 0, 0, 1, 1), box("B", "cell", 1, 0, 2, 1), box("C", "cell", 2, 0, 3, 1), box("g_ab", "gate", 0.9, 0.4, 1.1, 0.6), line};
  return m;
}

}  // namespace

SRF_TEST(nav_cell_route_goes_and_comes_back_through_gates) {
  using namespace srf_recycling_ws;
  const auto m = row_of_three();
  std::string error;
  // A → B → C → B → A (되풀이): 가운데마다 + 사이 게이트마다 웨이포인트
  const auto route = plan_route(m, {0.5, 0.5, 0.0}, {{0.5, 0.5, 0.0}, {1.5, 0.5, 0.0}, {2.5, 0.5, 0.0}, {1.5, 0.5, 0.0}, {0.5, 0.5, 0.0}}, error);
  CHECK(route.has_value());
  CHECK_EQ(5u, route->cells.size());  // A B C B A
  CHECK_EQ(std::string("C"), route->cells[2]);
  CHECK_EQ(4u, route->gates.size());   // g_ab g_bc g_bc g_ab
  CHECK_EQ(std::string("g_bc"), route->gates[2]);
  CHECK_EQ(13u, route->waypoints.size());  // 셀 가운데 5 + 게이트 4번 x 두 끝
  CHECK_EQ(route->waypoints.size(), route->names.size());
  // A, g_ab(A 쪽 0.9), g_ab(B 쪽 1.1), B, g_bc(B 쪽 1.9), g_bc(C 쪽 2.1), C
  CHECK_NEAR(0.9, route->waypoints[1].x, 1e-9);
  CHECK_NEAR(1.1, route->waypoints[2].x, 1e-9);
  CHECK_EQ(std::string("g_ab"), route->names[2]);
  CHECK_NEAR(1.9, route->waypoints[4].x, 1e-9);
  CHECK_NEAR(2.1, route->waypoints[5].x, 1e-9);
  CHECK_NEAR(2.5, route->waypoints[6].x, 1e-9);
  CHECK_EQ(std::string("3"), route->names[6]);  // 탐색 자리 번호
  // 돌아올 때는 반대 순서: C → g_bc(2.1, 1.9) → B → g_ab(1.1, 0.9) → A
  CHECK_NEAR(2.1, route->waypoints[7].x, 1e-9);
  CHECK_NEAR(1.9, route->waypoints[8].x, 1e-9);
  CHECK_NEAR(1.1, route->waypoints[10].x, 1e-9);
  CHECK_NEAR(0.9, route->waypoints[11].x, 1e-9);
  // 없는 셀 · 이어지지 않은 셀
  CHECK(!plan_route(m, {0.5, 0.5, 0.0}, {{5.0, 5.0, 0.0}}, error).has_value());  // 셀 밖
  auto cut = m;
  cut.zones.pop_back();  // g_bc 없앰
  CHECK(!plan_route(cut, {0.5, 0.5, 0.0}, {{2.5, 0.5, 0.0}}, error).has_value());
}
