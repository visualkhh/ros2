// 스킬 틀: 자원 겹치면 거부 · 상태 전이 · 계속 도는 스킬 중지 · 팔 자세 파일
#include "nodes/mission/skills/skills.hpp"
#include "nodes/mission/mission_manager.hpp"
#include "test_framework.hpp"

#include <cmath>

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
  CHECK(find_skill("shape_detect")->continuous);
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
  CHECK_EQ(std::string("close"), find_pose(poses, "stow")->grip);   // 수납은 닫고 주행은 연다 (사용자 2026-12-10)
  CHECK_EQ(std::string("open"), find_pose(poses, "cruise")->grip);
  CHECK_EQ(std::string("자세 없음: x (있는 것: a)"), pose_missing(parse_arm_poses(R"({"poses":{"a":{"joints":[0,0,0,0]}}})", error), "x"));
  error.clear();
  CHECK(parse_arm_poses(R"({"poses":{"bad":{"joints":[0,0]}}})", error).empty());
  CHECK(!error.empty());
  // 팔 행동 = 자세를 차례로 (joint1_deg · speed)
  error.clear();
  const auto actions = parse_arm_actions(R"({"actions":{"sweep":{"title":"쓸기","steps":[{"pose":"a","joint1_deg":-40},{"pose":"a","joint1_deg":40,"speed":"sweep"}]},"bad":{"steps":[{"pose":"a","speed":"warp"}]}}})", error);
  CHECK(!error.empty());  // bad 의 speed
  CHECK_EQ(std::size_t(1), actions.size());
  CHECK_EQ(std::size_t(2), find_action(actions, "sweep")->steps.size());
  CHECK_EQ(-40.0, *find_action(actions, "sweep")->steps[0].joint1_deg);
  CHECK_EQ(std::string("sweep"), find_action(actions, "sweep")->steps[1].speed);
  CHECK(find_action(actions, "bad") == nullptr);
  // joints 걸음 (녹화에서 뽑은 경유 자세 — 자세 이름 없이)
  error.clear();
  const auto via = parse_arm_actions(R"({"actions":{"pull":{"steps":[{"joints":[0.1,1.2,-1.0,0.5],"grip":"close","speed":"sweep"}]}}})", error);
  CHECK(error.empty());
  CHECK(find_action(via, "pull")->steps[0].joints.has_value());
  CHECK_NEAR(1.2, (*find_action(via, "pull")->steps[0].joints)[1], 1e-12);
  CHECK_EQ(std::string("close"), find_action(via, "pull")->steps[0].grip);
  error.clear();
  CHECK(find_action(load_arm_actions(error), "push_middle_left") != nullptr);
  CHECK(error.empty());
  CHECK(find_skill("action") != nullptr);
  CHECK(find_skill("pick") != nullptr);
  CHECK(find_skill("grip_check") != nullptr && find_skill("grip_check")->continuous && find_skill("grip_check")->uses.empty());
  CHECK(find_skill("place") != nullptr);
  CHECK_EQ(std::size_t(2), find_skill("pick")->uses.size());  // 팔 · 그리퍼 — 몸은 안 움직인다 (다가가기가 선 뒤)  // 팔 · 바퀴 · 그리퍼 · 카메라
}

SRF_TEST(skills_goto_goal_and_conflicts) {
  using namespace srf_recycling_ws;
  srf::msgs::MapMarkers markers;
  srf::msgs::MapMarker home;
  home.name = "robot_home";
  home.pose.position = {1.0, 2.0, 0.0};
  home.pose.orientation = {0.0, 0.0, std::sin(0.25), std::cos(0.25)};  // yaw 0.5
  markers.markers.push_back(home);
  const srf::msgs::Pose2D from{0.0, 0.0, 0.0};
  std::string error;
  auto g = goto_goal(*srf::Json::parse(R"({"skill":"goto","marker":"robot_home"})"), markers, from, error);
  CHECK(g.has_value());
  CHECK_NEAR(1.0, g->x, 1e-9);
  CHECK_NEAR(0.5, g->theta, 1e-9);
  g = goto_goal(*srf::Json::parse(R"({"x":0,"y":2})"), markers, from, error);  // 방향 없으면 가는 쪽 (+y = 90°)
  CHECK(g.has_value());
  CHECK_NEAR(1.5707963, g->theta, 1e-6);
  g = goto_goal(*srf::Json::parse(R"({"x":0,"y":2,"yaw":-1})"), markers, from, error);
  CHECK_NEAR(-1.0, g->theta, 1e-9);
  CHECK(!goto_goal(*srf::Json::parse(R"({"marker":"nope"})"), markers, from, error));
  CHECK_EQ(std::string("마커 없음: nope"), error);
  CHECK(!goto_goal(*srf::Json::parse(R"({"x":1})"), markers, from, error));
  // 이동은 바퀴 · 팔 (drive 가 막은 것을 팔로 치운다) — 트래킹 · 둘러보기와 같이 못 돈다, 감지와는 돈다
  SkillBoard b;
  CHECK(b.start("goto", 0.0).empty());
  CHECK_EQ(std::string("팔을 이동이 쓰는 중"), b.start("look_around", 0.0));
  CHECK(!b.start("track", 0.0).empty());
  CHECK(b.start("detect", 0.0).empty());
}

SRF_TEST(skills_look_around_new_markers) {
  using namespace srf_recycling_ws;
  srf::msgs::MapMarkers before, after;
  srf::msgs::MapMarker a, b, c, d;
  a.name = "can_1", a.owner = "object_detector";
  b.name = "pet_2", b.owner = "object_detector", b.pose.position = {1.0, 0.0, 0.0};
  c.name = "search_1";  // 사람이 찍은 것은 안 센다
  d.name = "pet_5", d.owner = "object_detector", d.pose.position = {0.05, 0.05, 0.0};  // can_1 자리에 새 이름 — 같은 물체
  before.markers = {a};
  after.markers = {b, c, d};
  const auto fresh = new_markers(before, after);
  CHECK_EQ(std::size_t{1}, fresh.size());
  CHECK_EQ(std::string("pet_2"), fresh[0].name);
}
