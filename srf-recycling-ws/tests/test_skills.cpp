// 스킬 틀: 자원 겹치면 거부 · 상태 전이 · 계속 도는 스킬 중지 · 팔 자세 파일
#include "nodes/mission/skills/skills.hpp"
#include "test_framework.hpp"

SRF_TEST(skills_resource_reject_and_states) {
  using namespace srf_recycling_ws;
  SkillBoard b;
  CHECK_EQ(std::string("대기"), b.json(0.0)["skills"].as_array()[0]["state"].as_string());
  CHECK(b.start("clear", 1.0).empty());
  CHECK(b.running("clear"));
  // 팔을 쓰는 다른 스킬은 거부 — 이유에 자원 · 쥔 스킬
  CHECK_EQ(std::string("팔을 치우기가 쓰는 중"), b.start("track", 1.5));
  CHECK_EQ(std::string("치우기는 이미 사용중"), b.start("clear", 1.5));
  CHECK(!b.running("track"));
  // 카메라만 쓰는 감지는 같이 돈다
  CHECK(b.start("detect", 2.0).empty());
  auto j = b.json(2.0);
  CHECK_EQ(std::string("치우기"), j["resources"]["팔"].as_string());
  CHECK(!j["resources"].contains("카메라"));
  CHECK_EQ(std::string("clear"), b.holder("바퀴"));
  // 끝 → 자원이 풀려 트래킹이 돈다
  srf::Json r = srf::Json::object();
  r["ok"] = true;
  CHECK_NEAR(3.2, b.finish("clear", "완료", r, 4.2), 1e-9);
  CHECK(!b.running("clear"));
  CHECK(b.holder("팔").empty());
  CHECK(b.start("track", 5.0).empty());
  j = b.json(5.0);
  for (const auto& s : j["skills"].as_array()) {
    if (s["name"].as_string() == "clear") {
      CHECK_EQ(std::string("완료"), s["state"].as_string());
      CHECK(s["result"]["ok"].as_bool());
    }
    if (s["name"].as_string() == "pose") {
      CHECK_EQ(std::string("팔을 트래킹이 쓰는 중"), s["blocked"].as_string());
    }
  }
}

SRF_TEST(skills_continuous_stop) {
  using namespace srf_recycling_ws;
  SkillBoard b;
  CHECK(find_skill("detect")->continuous);
  CHECK(!find_skill("clear")->continuous);
  CHECK(b.start("detect", 0.0).empty());
  CHECK(b.start("track", 0.0).empty());
  b.result("track", srf::Json("cup"));
  CHECK(b.camera_busy("detect"));  // 감지를 멈춰도 트래킹이 카메라를 쓴다
  b.finish("detect", "중지", srf::Json::object(), 1.0);
  CHECK(!b.running("detect"));
  CHECK(b.running("track"));
  b.finish("track", "중지", srf::Json::object(), 2.0);
  CHECK(!b.camera_busy("detect"));
  CHECK(!b.start("nope", 0.0).empty());  // 모르는 스킬
  // 기억: 자원이 없어 팔 · 바퀴를 쓰는 스킬과 같이 돈다
  CHECK(b.start("clear", 3.0).empty());
  CHECK(b.start("remember", 3.0).empty());
  CHECK(!find_skill("remember")->continuous);
}

SRF_TEST(skills_arm_poses_file) {
  using namespace srf_recycling_ws;
  std::string error;
  const auto poses = load_arm_poses(error);  // artifacts/configs/poses/manipulator.json
  CHECK(error.empty());
  CHECK(find_pose(poses, "stow") != nullptr);
  CHECK(find_pose(poses, "cruise") != nullptr);
  CHECK_EQ(std::string("open"), find_pose(poses, "stow")->grip);
  CHECK_EQ(std::string("자세 없음: x (있는 것: a)"), pose_missing(parse_arm_poses(R"({"poses":{"a":{"joints":[0,0,0,0]}}})", error), "x"));
  error.clear();
  CHECK(parse_arm_poses(R"({"poses":{"bad":{"joints":[0,0]}}})", error).empty());
  CHECK(!error.empty());
}
