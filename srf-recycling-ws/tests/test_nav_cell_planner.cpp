// nav_cell_planner: 셀·게이트로 길 찾기
#include "nodes/nav_cell_planner/nav_cell_planner.hpp"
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

}  // namespace

// 셀 셋이 ㄱ 자: A(0~1,0~1) | B(1~2,0~1) 아래로 C(1~2,-1~0). 게이트 A|B 는 y 0.4~0.6, B|C 는 x 1.4~1.6
SRF_TEST(nav_cell_planner_goes_through_gates) {
  using namespace srf_recycling_ws;
  srf::msgs::MapMarkers m;
  m.zones = {box("A", "cell", 0, 0, 1, 1), box("B", "cell", 1, 0, 2, 1), box("C", "cell", 1, -1, 2, 0),
             box("g_ab", "gate", 0.9, 0.4, 1.1, 0.6), box("g_bc", "gate", 1.4, -0.1, 1.6, 0.1)};
  std::string error;
  const auto plan = plan_cells(m, {0.2, 0.8, 0.0}, {1.5, -0.5, 1.0}, error);
  CHECK(plan.has_value());
  CHECK_EQ(3u, plan->cells.size());
  CHECK_EQ(std::string("A"), plan->cells[0]);
  CHECK_EQ(std::string("C"), plan->cells[2]);
  CHECK_EQ(2u, plan->gates.size());
  CHECK_EQ(std::string("g_ab"), plan->gates[0]);
  CHECK_EQ(3u, plan->waypoints.size());  // 게이트 둘 + 목표
  CHECK_NEAR(1.0, plan->waypoints[0].x, 1e-9);
  CHECK_NEAR(1.0, plan->waypoints[2].theta, 1e-9);  // 목표 방향 그대로
  // 같은 셀이면 목표 하나
  const auto same = plan_cells(m, {0.2, 0.2, 0.0}, {0.8, 0.8, 0.0}, error);
  CHECK(same.has_value() && same->waypoints.size() == 1u);
  // 게이트가 없으면 못 간다
  m.zones.pop_back();
  CHECK(!plan_cells(m, {0.2, 0.8, 0.0}, {1.5, -0.5, 0.0}, error).has_value());
  CHECK(!plan_cells(m, {5, 5, 0.0}, {1.5, -0.5, 0.0}, error).has_value());  // 셀 밖
}
