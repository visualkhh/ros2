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
  m.zones = {box("A", "cell", 0, 0, 1, 1), box("B", "cell", 1, 0, 2, 1), box("C", "cell", 2, 0, 3, 1),
             box("g_ab", "gate", 0.9, 0.4, 1.1, 0.6), box("g_bc", "gate", 1.9, 0.4, 2.1, 0.6)};
  return m;
}

}  // namespace

SRF_TEST(nav_cell_route_goes_and_comes_back_through_gates) {
  using namespace srf_recycling_ws;
  const auto m = row_of_three();
  std::string error;
  // A → B → C → B → A (되풀이): 가운데마다 + 사이 게이트마다 웨이포인트
  const auto route = plan_cell_route(m, {0.5, 0.5, 0.0}, {"A", "B", "C", "B", "A"}, error);
  CHECK(route.has_value());
  CHECK_EQ(5u, route->cells.size());  // A B C B A
  CHECK_EQ(std::string("C"), route->cells[2]);
  CHECK_EQ(4u, route->gates.size());   // g_ab g_bc g_bc g_ab
  CHECK_EQ(std::string("g_bc"), route->gates[2]);
  CHECK_EQ(9u, route->waypoints.size());  // 가운데 5 (A 는 이미 거기라 같은 셀 1개) + 게이트 4
  CHECK_NEAR(2.5, route->waypoints[4].x, 1e-9);  // A, g_ab, B, g_bc, C
  CHECK_EQ(route->waypoints.size(), route->names.size());
  CHECK_EQ(std::string("g_ab"), route->names[1]);
  CHECK_EQ(std::string("C"), route->names[4]);
  // 없는 셀 · 이어지지 않은 셀
  CHECK(!plan_cell_route(m, {0.5, 0.5, 0.0}, {"A", "Z"}, error).has_value());
  auto cut = m;
  cut.zones.pop_back();  // g_bc 없앰
  CHECK(!plan_cell_route(cut, {0.5, 0.5, 0.0}, {"A", "C"}, error).has_value());
}
