// mission: 분리수거 탭 명령 문장 → 명령 (분리수거해 · 중지하고 처음위치로)
#include "nodes/mission/mission_manager.hpp"
#include "test_framework.hpp"

SRF_TEST(mission_parse_command) {
  using srf_recycling_ws::parse_command;
  CHECK_EQ(std::string("recycle"), parse_command("분리수거해").value_or(""));
  CHECK_EQ(std::string("home"), parse_command("중지하고 처음위치로").value_or(""));
  CHECK_EQ(std::string("home"), parse_command("처음 위치로").value_or(""));
  CHECK_EQ(std::string("recycle"), parse_command("캔 분리수거해").value_or(""));  // 종류는 나누지 않는다
  CHECK(!parse_command("안녕").has_value());
}

SRF_TEST(mission_search_route_and_seen) {
  using namespace srf_recycling_ws;
  srf::msgs::MapMarkers m;
  for (const char* name : {"search_10", "search_2", "search_1", "robot_home"}) {
    srf::msgs::MapMarker k;
    k.name = name;
    k.kind = std::string(name) == "robot_home" ? "home" : "search";
    k.pose.position.x = std::string(name) == "search_10" ? 10.0 : std::string(name) == "search_2" ? 2.0 : 1.0;
    k.pose.orientation.w = 1.0;
    m.markers.push_back(k);
  }
  const auto route = search_route(m);  // 번호 순 (10 은 2 뒤), 다른 마커는 뺀다
  CHECK_EQ(3u, route.size());
  CHECK_NEAR(1.0, route[0].x, 1e-9);
  CHECK_NEAR(2.0, route[1].x, 1e-9);
  CHECK_NEAR(10.0, route[2].x, 1e-9);
  CHECK(search_route(srf::msgs::MapMarkers{}).empty());
  // 찾는 종류 중 가장 큰 상자. 박스·회수통·이미 넣은 종류는 뺀다
  const auto seen = srf::Json::parse(R"({"objects":[{"category":"box","bbox":[0,0,900,900]},{"category":"can","bbox":[0,0,100,100]},)"
                                     R"({"category":"pet","bbox":[0,0,200,200]}]})");
  CHECK(seen.has_value());
  CHECK_EQ(std::string("pet"), seen_wanted(*seen, {"can", "pet", "paper"}).value_or(""));
  CHECK_EQ(std::string("can"), seen_wanted(*seen, {"can", "paper"}).value_or(""));
  CHECK(!seen_wanted(*seen, {"paper"}).has_value());
}
