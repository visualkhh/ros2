// vla_pilot: 서버 요청 (multipart) · 답 (행동 묶음) · 앞 라이다 (학습 데이터와 같게)
#include <cmath>

#include "nodes/server_health.hpp"
#include "nodes/vla/vla_pilot.hpp"
#include "test_framework.hpp"

SRF_TEST(vla_reply_parse) {
  using namespace srf_recycling_ws;
  std::string error;
  const auto ok = parse_vla_reply(R"({"actions": [[0.1, -0.2, 0, -1, 0.3, 0.7, 0.019, 0], [0, 0, 0, 0, 0, 0, 0, 1]], "ms": 300})", error);
  CHECK(ok.has_value());
  CHECK_EQ(2u, ok->size());
  CHECK_NEAR(-0.2, (*ok)[0][1], 1e-9);
  CHECK_NEAR(1.0, (*ok)[1][7], 1e-9);
  CHECK(!parse_vla_reply(R"({"error": "ValueError: state"})", error));
  CHECK_EQ(std::string("ValueError: state"), error);
  CHECK(!parse_vla_reply(R"({"actions": [[1, 2, 3]]})", error));
  CHECK(!parse_vla_reply("not json", error));
}

SRF_TEST(vla_request_parts) {
  using namespace srf_recycling_ws;
  srf::msgs::Image color, pi, depth;
  color.encoding = "rgb8", color.width = 2, color.height = 1, color.data = {1, 2, 3, 4, 5, 6};
  pi.encoding = "jpeg", pi.data = {0xff, 0xd8};
  depth.encoding = "16UC1", depth.width = 1, depth.height = 1, depth.data = {0x10, 0x27};
  const auto r = vla_request("pick up the can", std::vector<double>(13, 0.5), color, pi, depth);
  CHECK(r.content_type.find("boundary=") != std::string::npos);
  for (const char* name : {"name=\"info\"", "name=\"realsense\"", "name=\"pi\"", "name=\"depth\"", "\"task\":\"pick up the can\"", "\"encoding\":\"16UC1\""})
    CHECK(r.body.find(name) != std::string::npos);
}

SRF_TEST(server_base_url) {
  CHECK_EQ(std::string("http://pa200.local:8766"), srf_recycling_ws::server_base("http://pa200.local:8766/act"));
  CHECK_EQ(std::string("http://127.0.0.1:8768"), srf_recycling_ws::server_base("http://127.0.0.1:8768"));
}

SRF_TEST(vla_front_window) {
  srf::msgs::LaserScan scan;
  scan.angle_min = -3.14159265358979323846, scan.angle_increment = 2.0 * 3.14159265358979323846 / 360.0;
  scan.ranges.assign(360, 5.0F);
  scan.ranges[180] = 0.4F;  // 앞 (0°)
  scan.ranges[180 + 30] = 0.2F;  // 30° — ±20° 밖
  CHECK_NEAR(0.4, srf_recycling_ws::vla_front_m(scan), 1e-6);
  scan.ranges[180] = std::numeric_limits<float>::infinity();
  CHECK_NEAR(3.0, srf_recycling_ws::vla_front_m(scan), 1e-6);  // 3 m 까지 (학습 데이터와 같게)
}
