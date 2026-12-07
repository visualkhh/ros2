// 미션 명령 문장 → 명령 (viz 분리수거 탭 버튼 문장)
#include "nodes/recycler/mission.hpp"
#include "test_framework.hpp"

SRF_TEST(mission_parse_command) {
  using srf_recycling_ws::parse_command;
  CHECK_EQ(std::string("all"), parse_command("분리수거해").value_or(""));
  CHECK_EQ(std::string("can"), parse_command("캔 분리수거해").value_or(""));
  CHECK_EQ(std::string("paper"), parse_command("종이 분리수거해").value_or(""));
  CHECK_EQ(std::string("pet"), parse_command("페트 분리수거해").value_or(""));
  CHECK_EQ(std::string("home"), parse_command("처음위치로").value_or(""));
  CHECK_EQ(std::string("can"), parse_command("CAN").value_or(""));
  CHECK(!parse_command("캔이랑 종이 분리수거해").has_value());  // 두 종류는 모른다
  CHECK(!parse_command("안녕").has_value());
}
