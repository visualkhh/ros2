// vla_pilot: 서버 요청 (multipart) · 답 (행동 묶음) · 앞 라이다 (학습 데이터와 같게)
#include <cmath>

#include "nodes/server_health.hpp"
#include "nodes/vla/vla_pilot.hpp"
#include "nodes/vla/vla_task.hpp"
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
  const auto r = vla_request("pick up the can", std::vector<double>(13, 0.5), color, &pi, depth);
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

// pick 꼴 (to_lerobot FORMATS["pick"]): state 9 · pi 없는 요청 → 서버 답 6 개 (또는 8 개로 채운 것) → 행동 (v · w 0) 왕복
SRF_TEST(vla_pick_roundtrip) {
  using namespace srf_recycling_ws;
  const std::array<double, 10> joints{0.1, -1.0, 0.3, 0.7, 0.019, 0.05, 0.05, 0.05, 0.05, 0.45};
  const auto state = vla_pick_state(joints, {0.1, 0.0, 0.0, 0.0}, {0.22, -0.03, 0.05});
  CHECK_EQ(9u, state.size());
  CHECK_NEAR(0.0, state[0], 1e-9);    // offset 을 뺀 joint1
  CHECK_NEAR(0.019, state[4], 1e-9);  // 그리퍼
  CHECK_NEAR(0.45, state[5], 1e-9);   // 그리퍼 전류
  CHECK_NEAR(0.05, state[8], 1e-9);   // 대상 z
  srf::msgs::Image color, depth;
  color.encoding = "rgb8", color.width = 1, color.height = 1, color.data = {1, 2, 3};
  depth.encoding = "16UC1", depth.width = 1, depth.height = 1, depth.data = {0x10, 0x27};
  const auto r = vla_request(vla_pick_task("pet"), state, color, nullptr, depth);
  CHECK(r.body.find("name=\"pi\"") == std::string::npos);
  CHECK(r.body.find("\"pi\":") == std::string::npos);
  CHECK(r.body.find("\"task\":\"pick up the plastic bottle\"") != std::string::npos);
  std::string error;
  const auto six = parse_vla_reply(R"({"actions": [[0.1, -1.0, 0.3, 0.7, 0.019, 0], [0.1, -0.9, 0.3, 0.7, -0.005, 1]]})", error);
  CHECK(six.has_value());
  CHECK_NEAR(0.0, (*six)[0][0], 1e-9);  // v
  CHECK_NEAR(0.0, (*six)[0][1], 1e-9);  // w
  CHECK_NEAR(0.1, (*six)[0][2], 1e-9);  // j1
  CHECK_NEAR(-0.005, (*six)[1][6], 1e-9);
  CHECK_NEAR(1.0, (*six)[1][7], 1e-9);  // done
  const auto eight = parse_vla_reply(R"({"actions": [[0, 0, 0.1, -1.0, 0.3, 0.7, 0.019, 0]]})", error);  // serve_smolvla 가 v · w 0 으로 채운 것
  CHECK(eight.has_value());
  CHECK_NEAR(0.019, (*eight)[0][6], 1e-9);
}

// 모델 꼴: tools/vla_server.py 는 loaded[] 에 모델마다, 옛 serve_smolvla 는 맨 위 format
SRF_TEST(vla_model_format_from_health) {
  using srf_recycling_ws::vla_model_format;
  const auto h = srf::Json::parse(R"({"ok": true, "loaded": [{"name": "smolvla-v10/020000", "format": "v10"}, {"name": "smolvla-pick-v1/015000", "format": "pick"}]})");
  CHECK_EQ(std::string("pick"), vla_model_format(*h, "smolvla-pick-v1/015000"));
  CHECK_EQ(std::string("v10"), vla_model_format(*h, "smolvla-v10/020000"));
  CHECK_EQ(std::string(""), vla_model_format(*h, "smolvla-pick-v1/002000"));  // 아직 안 올라옴
  CHECK_EQ(std::string("pick"), vla_model_format(*srf::Json::parse(R"({"ok": true, "format": "pick"})"), ""));
}

// 지시문: 학습 시범 (vla_demos episodes.jsonl instruction) 과 엔진이 보내는 문장이 글자까지 같다
SRF_TEST(vla_task_sentences) {
  using srf_recycling_ws::vla_pick_task;
  CHECK_EQ(std::string("pick up the can"), vla_pick_task("can"));
  CHECK_EQ(std::string("pick up the plastic bottle"), vla_pick_task("pet"));
  CHECK_EQ(std::string("pick up the paper box"), vla_pick_task("paper"));
}

// pick depth: raw depth 를 color 크기로 정렬 (같은 자리 · 같은 화각이면 값이 그대로)
SRF_TEST(vla_aligned_depth_size) {
  srf_recycling_ws::detector::Frame frame;
  frame.model = {90.0, 90.0, 2.0 * std::atan(0.5) * 180.0 / 3.14159265358979323846};  // 깊이 세로 화각 → d_fy = c_fx
  frame.color.encoding = "rgb8", frame.color.width = 8, frame.color.height = 4, frame.color.data.assign(8 * 4 * 3, 0);
  frame.depth.encoding = "16UC1", frame.depth.width = 8, frame.depth.height = 4, frame.depth.step = 16;
  for (int i = 0; i < 32; ++i) frame.depth.data.push_back(0xe8), frame.depth.data.push_back(0x03);  // 1000 mm
  frame.base_from_camera.rotation.w = 1.0;
  const auto out = srf_recycling_ws::vla_aligned_depth(frame);
  CHECK(out.has_value());
  CHECK_EQ(std::string("16UC1"), out->encoding);
  CHECK_EQ(8u, out->width);
  CHECK_EQ(4u, out->height);
  CHECK_EQ(64u, out->data.size());
  CHECK_EQ(1000, out->data[2 * (2 * 8 + 4)] | (out->data[2 * (2 * 8 + 4) + 1] << 8));
  frame.depth.encoding = "rgb8";
  CHECK(!srf_recycling_ws::vla_aligned_depth(frame).has_value());
}
