// mission: 분리수거 탭 명령 문장 → 명령 (분리수거해 · 중지하고 처음위치로)
#include "nodes/mission/mission.hpp"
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
  srf::msgs::MapZone z;
  z.name = "search_route";
  z.properties = {{"cells", "cell_1,cell_2,,cell_1"}};
  m.zones.push_back(z);
  const auto route = search_route(m);
  CHECK_EQ(3u, route.size());
  CHECK_EQ(std::string("cell_1"), route[2]);
  CHECK(search_route(srf::msgs::MapMarkers{}).empty());
  // 찾는 종류 중 가장 큰 상자. 박스·회수통·이미 넣은 종류는 뺀다
  const auto seen = srf::Json::parse(R"({"objects":[{"category":"box","bbox":[0,0,900,900]},{"category":"can","bbox":[0,0,100,100]},)"
                                     R"({"category":"pet","bbox":[0,0,200,200]}]})");
  CHECK(seen.has_value());
  CHECK_EQ(std::string("pet"), seen_wanted(*seen, {"can", "pet", "paper"}).value_or(""));
  CHECK_EQ(std::string("can"), seen_wanted(*seen, {"can", "paper"}).value_or(""));
  CHECK(!seen_wanted(*seen, {"paper"}).has_value());
}
