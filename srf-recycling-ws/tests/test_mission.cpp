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
