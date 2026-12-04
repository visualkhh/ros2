// ai 공용: 어휘 검사 · step 프롬프트 · step 답 읽기 · 규칙 정책 (노드 없이 순수 함수)
#include <string>

#include "nodes/ai/step_policy.hpp"
#include "nodes/ai/vocabulary.hpp"
#include "srf/util/json.hpp"
#include "test_framework.hpp"

namespace {

srf::Json J(const char* text) { return srf::Json::parse(text).value_or(srf::Json()); }

std::string first_step(const srf::Json& steps) { return steps.as_array().at(0)["step"].as_string(); }

}  // namespace

SRF_TEST(ai_vocabulary_checks_names_args_and_enums) {
  using srf_recycling_ws::ai::check_task;
  using srf_recycling_ws::ai::check_step;
  CHECK(!check_task(J(R"({"task":"sort","target":"can"})")));
  CHECK(check_task(J(R"({"task":"sort"})")).has_value());                      // 필수 target 빠짐
  CHECK(check_task(J(R"({"task":"sort","target":"glass"})")).has_value());     // enum 밖
  CHECK(check_task(J(R"({"task":"fly"})")).has_value());                       // 어휘 밖
  CHECK(check_task(J(R"({"task":"drive","direction":"forward","meters":"1"})")).has_value());  // 타입
  CHECK(!check_task(J(R"({"task":"press","button":"supply"})")));
  CHECK(!check_task(J(R"({"task":"reply","text":"안녕"})")));
  CHECK(!check_step(J(R"({"step":"pick","category":"can","bbox":[1,2,30,40]})")));
  CHECK(check_step(J(R"({"step":"pick","category":"can","bbox":[30,2,1,40]})")).has_value());  // x1<x0
  CHECK(check_step(J(R"({"step":"fail","reason":"tired"})")).has_value());
}

SRF_TEST(ai_vla_instruction_matches_demo_data_text) {
  using srf_recycling_ws::ai::vla_instruction;
  // simulator/tools/vla_demos.cpp 의 지시문과 같아야 한다
  CHECK_EQ(std::string("pick up the PET bottle"), vla_instruction(J(R"({"step":"pick","category":"pet"})")));
  CHECK_EQ(std::string("put the can in the can bin"), vla_instruction(J(R"({"step":"place","bin":"bin_can"})")));
  CHECK_EQ(std::string("press the empty bins button"), vla_instruction(J(R"({"step":"press","button":"empty"})")));
}

SRF_TEST(ai_parse_steps_accepts_object_or_array_and_rejects_bad_steps) {
  std::string error;
  auto steps = srf_recycling_ws::ai::parse_steps(R"({"steps":[{"step":"navigate","marker":"work_mat_approach"}]})", error);
  CHECK(steps.has_value());
  steps = srf_recycling_ws::ai::parse_steps("```json\n[{\"step\":\"done\"}]\n```", error);
  CHECK(steps.has_value());
  CHECK(!srf_recycling_ws::ai::parse_steps(R"({"steps":[{"step":"jump"}]})", error).has_value());
  CHECK(srf_recycling_ws::ai::parse_steps(R"([{"step":"drive","meters":0.3}])", error).has_value());  // 규칙이 바닥 물체로 다가가는 step
  CHECK(!srf_recycling_ws::ai::parse_steps("I think pick the can", error).has_value());
}

SRF_TEST(ai_step_prompt_is_stable_text) {
  const srf::Json task = J(R"({"task":"sort","target":"can"})");
  const srf::Json history = J(R"([{"step":{"step":"navigate","marker":"work_mat_approach"},"ok":true}])");
  const srf::Json obs = J(R"({"near":"work_mat_approach","bins":{"bin_can":{"capacity":5}}})");
  const std::string text = srf_recycling_ws::ai::step_prompt(task, history, obs);
  // 학습 데이터와 글자가 같아야 하므로 모양을 고정한다
  CHECK_EQ(std::string("Task: sort target=can\n"
                       "Steps: navigate(marker) pick(category,bbox) place(bin) press(button) turn(degrees) "
                       "wait(seconds,reason) done(reason) fail(reason)\n"
                       "Robot: near=work_mat_approach holding=none\n"
                       "Bins: bin_can 0/5\n"
                       "History:\n- navigate marker=work_mat_approach: ok\n"
                       "What are the next steps? Reply in JSON."),
           text);
}

SRF_TEST(ai_rule_sort_cycle) {
  using srf_recycling_ws::ai::rule_steps;
  const srf::Json task = J(R"({"task":"sort","target":"can"})");
  // 1) 아무것도 안 보이면 다시 본다 (매트 같은 정해진 자리는 없다)
  srf::Json obs = srf::Json::object();
  obs["near"] = "";
  obs["bins"] = J(R"({"bin_can":{"capacity":5}})");
  CHECK_EQ(std::string("wait"), first_step(rule_steps(task, srf::Json::array(), obs)));
  // 1-1) 바닥의 캔이 멀면: 옆이면 먼저 돌고, 정면이면 다가간다 (물체 앞 0.24 m 까지)
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,500],"base_xyz":[1.0,1.0,0.03]}])");
  srf::Json steps = rule_steps(task, srf::Json::array(), obs);
  CHECK_EQ(std::string("turn"), first_step(steps));
  CHECK_NEAR(45.0, steps.as_array()[0]["degrees"].as_double(), 1e-9);
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,500],"base_xyz":[1.0,0.0,0.03]}])");
  steps = rule_steps(task, srf::Json::array(), obs);
  CHECK_EQ(std::string("drive"), first_step(steps));
  CHECK_NEAR(0.76, steps.as_array()[0]["meters"].as_double(), 1e-9);
  // 0.7 m 안인데 Pi 로만 보이면 팔을 내려 손목 카메라로 본다 (한 번), 손목 카메라가 본 것이면 그대로 다가간다
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,500],"base_xyz":[0.5,0.0,0.03]}])");
  CHECK_EQ(std::string("look"), first_step(rule_steps(task, srf::Json::array(), obs)));
  CHECK_EQ(std::string("drive"), first_step(rule_steps(task, J(R"([{"step":{"step":"look","pose":"floor"},"ok":true}])"), obs)));
  // 지금 영상엔 없고 지도에 기억된 것: 멀면 다가가고, 팔 닿는 데서도 안 보이면 집지 않고 다시 본다
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,0,0],"base_xyz":[1.0,0.0,0.03],"camera":"map"}])");
  CHECK_EQ(std::string("drive"), first_step(rule_steps(task, srf::Json::array(), obs)));
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,0,0],"base_xyz":[0.2,0.0,0.03],"camera":"map"}])");
  CHECK_EQ(std::string("look"), first_step(rule_steps(task, srf::Json::array(), obs)));
  CHECK_EQ(std::string("wait"), first_step(rule_steps(task, J(R"([{"step":{"step":"look","pose":"floor"},"ok":true}])"), obs)));
  obs["objects"] = J(R"([{"category":"can","bbox":[0,400,10,600],"base_xyz":[0.5,0.0,0.03],"camera":"RealSense"}])");
  CHECK_EQ(std::string("drive"), first_step(rule_steps(task, srf::Json::array(), obs)));
  // 손목 화면 아래쪽에 있으면 다가가기 전에 손목을 숙여 가운데로 (계속 보며 간다)
  obs["objects"] = J(R"([{"category":"can","bbox":[0,800,10,1000],"base_xyz":[0.5,0.0,0.03],"camera":"RealSense"}])");
  steps = rule_steps(task, srf::Json::array(), obs);
  CHECK_EQ(std::string("look"), first_step(steps));
  CHECK(steps.as_array()[0]["degrees"].as_double() > 10.0);
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,500]}])");  // 거리를 모르면 bbox 가 왼쪽 끝 → 왼쪽으로 돈다
  CHECK_EQ(std::string("turn"), first_step(rule_steps(task, srf::Json::array(), obs)));
  obs["objects"] = J(R"([{"category":"can","bbox":[490,0,510,500]}])");  // 정면인데 거리를 모르면 조금 다가간다
  CHECK_EQ(std::string("drive"), first_step(rule_steps(task, srf::Json::array(), obs)));
  // 2) 팔 닿는 거리: 아래쪽(가까운) 캔을 집고, 바구니로, 넣기
  obs["objects"] = J(R"([{"category":"pet","bbox":[0,0,10,900],"base_xyz":[0.2,0,0.03]},{"category":"can","bbox":[0,0,10,500],"base_xyz":[0.2,0,0.03]},{"category":"can","bbox":[0,0,10,700],"base_xyz":[0.2,0,0.03]}])");
  steps = rule_steps(task, srf::Json::array(), obs);
  CHECK_EQ(std::string("pick"), first_step(steps));
  CHECK_NEAR(700.0, steps.as_array()[0]["bbox"].as_array()[3].as_double(), 1e-9);
  CHECK_EQ(std::string("place"), steps.as_array()[2]["step"].as_string());
  // 3) 집었다 (이력) → 바구니로 이동, 바구니 앞이면 넣기
  const srf::Json history = J(R"([{"step":{"step":"pick","category":"can","bbox":[0,0,10,700]},"ok":true}])");
  steps = rule_steps(task, history, obs);
  CHECK_EQ(std::string("bin_can_approach"), steps.as_array()[0]["marker"].as_string());
  obs["near"] = "bin_can_approach";
  CHECK_EQ(std::string("place"), first_step(rule_steps(task, history, obs)));
  // 3-1) Nav2 는 마커에서 0.35 m 보다 떨어져 서기도 한다: 방금 그 마커로 이동이 성공했으면 도착한 것 (또 이동하지 않는다)
  srf::Json arrived_history = history;
  arrived_history.push(J(R"({"step":{"step":"navigate","marker":"bin_can_approach"},"ok":true})"));
  obs["near"] = "";
  CHECK_EQ(std::string("place"), first_step(rule_steps(task, arrived_history, obs)));
  obs["near"] = "bin_can_approach";
  // 4) 진실값이 "안 쥐었다" 면 이력보다 그것 → 다시 집는다
  obs["holding"] = "";
  CHECK_EQ(std::string("pick"), first_step(rule_steps(task, history, obs)));
}

SRF_TEST(ai_rule_sort_absent_bin_full_and_retries) {
  using srf_recycling_ws::ai::rule_steps;
  srf::Json obs = J(R"({"near":"work_mat_approach","bins":{"bin_can":{"capacity":2}},"objects":[]})");
  const srf::Json task = J(R"({"task":"sort","target":"can"})");
  // 없으면 두 번 다시 보고 끝
  CHECK_EQ(std::string("wait"), first_step(rule_steps(task, srf::Json::array(), obs)));
  const srf::Json looked = J(R"([{"step":{"step":"wait","seconds":0.5,"reason":"look_again"},"ok":true},
                                 {"step":{"step":"wait","seconds":0.5,"reason":"look_again"},"ok":true},
                                 {"step":{"step":"wait","seconds":0.5,"reason":"look_again"},"ok":true}])");
  const srf::Json& went = looked;
  srf::Json steps = rule_steps(task, went, obs);
  CHECK_EQ(std::string("absent"), steps.as_array()[0]["reason"].as_string());  // explore 가 없으면 바로 없다
  obs["explore"] = true;
  steps = rule_steps(task, went, obs);
  CHECK_EQ(std::string("turn"), first_step(steps));  // 시야에 없으면 제자리에서 돌며 찾는다 (좌우 번갈아)
  srf::Json turned = went;
  for (int i = 0; i < 4; ++i) {  // 좌우 번갈아 네 번 (0 → +72 → +144 → -72 → -144)
    turned.push(J(R"({"step":{"step":"turn","degrees":72},"ok":true})"));
    turned.push(looked.as_array()[0]);
    turned.push(looked.as_array()[1]);
    turned.push(looked.as_array()[2]);
  }
  steps = rule_steps(task, turned, obs);
  CHECK_EQ(std::string("absent"), steps.as_array()[0]["reason"].as_string());
  // 바구니가 차면: 기본은 실패(bin_full), request_empty 면 호출 패널로
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,700],"base_xyz":[0.2,0,0.03]}])");
  const srf::Json full = J(R"([{"step":{"step":"place","bin":"bin_can"},"ok":true},{"step":{"step":"place","bin":"bin_can"},"ok":true}])");
  steps = rule_steps(task, full, obs);
  CHECK_EQ(std::string("bin_full"), steps.as_array()[0]["reason"].as_string());
  steps = rule_steps(J(R"({"task":"sort","target":"can","when_bin_full":"request_empty"})"), full, obs);
  CHECK_EQ(std::string("call_panel_approach"), steps.as_array()[0]["marker"].as_string());
  // 비우기를 누른 뒤엔 다시 0 → 집는다
  srf::Json emptied = full;
  emptied.push(J(R"({"step":{"step":"press","button":"empty"},"ok":true})"));
  CHECK_EQ(std::string("pick"), first_step(rule_steps(task, emptied, obs)));
  // 집기가 세 번 연달아 실패하면 task 실패
  const srf::Json misses = J(R"([{"step":{"step":"pick","category":"can","bbox":[0,0,10,700]},"ok":false},
                                 {"step":{"step":"pick","category":"can","bbox":[0,0,10,700]},"ok":false},
                                 {"step":{"step":"pick","category":"can","bbox":[0,0,10,700]},"ok":false}])");
  CHECK_EQ(std::string("pick_failed"), rule_steps(task, misses, obs).as_array()[0]["reason"].as_string());
}

SRF_TEST(ai_rule_press_goes_to_panel_then_done) {
  using srf_recycling_ws::ai::rule_steps;
  const srf::Json task = J(R"({"task":"press","button":"supply"})");
  srf::Json steps = rule_steps(task, srf::Json::array(), J(R"({"near":""})"));
  CHECK_EQ(std::string("call_panel_approach"), steps.as_array()[0]["marker"].as_string());
  CHECK_EQ(std::string("supply"), steps.as_array()[1]["button"].as_string());
  const srf::Json pressed = J(R"([{"step":{"step":"press","button":"supply"},"ok":true}])");
  CHECK_EQ(std::string("done"), first_step(rule_steps(task, pressed, J(R"({"near":"call_panel_approach"})"))));
}

SRF_TEST(ai_resources_decide_what_can_run_together) {
  const auto use = [](const char* json) { return srf_recycling_ws::ai::resources(srf::Json::parse(json).value_or(srf::Json())); };
  using srf_recycling_ws::ai::conflicts;
  const auto sort = use(R"({"task":"sort","target":"can"})");
  const auto go = use(R"({"task":"go_to","place":"work_mat"})");
  const auto beep = use(R"({"task":"buzzer","melody":"beep"})");
  const auto fold = use(R"({"task":"arm_preset","preset":"stow"})");
  const auto reply = use(R"({"task":"reply","text":"hi"})");
  CHECK(!conflicts(sort, beep));    // 분리수거하며 노래는 된다
  CHECK(!conflicts(go, beep));      // 이동하면서 비프음
  CHECK(!conflicts(sort, reply));   // 말로 답하는 것은 아무것과도 안 겹친다
  CHECK(conflicts(sort, go));       // 둘 다 바퀴·팔
  CHECK(conflicts(go, fold));       // 이동 중에 팔을 움직이면 안 된다 (라이다를 가린다)
  CHECK(conflicts(use(R"({"task":"stop"})"), beep));  // stop 은 전부와 겹친다 → 모두 멈춘다
  CHECK(conflicts(use(R"({"task":"뭔지모름"})"), reply) == false);  // 자원이 없는 것과는 안 겹친다
  CHECK(conflicts(use(R"({"task":"뭔지모름"})"), beep));            // 모르는 이름은 안전한 쪽(전부)
}

SRF_TEST(ai_inconsistent_rejects_steps_that_contradict_state) {
  using srf_recycling_ws::ai::inconsistent;
  srf::Json obs = srf::Json::object();
  obs["near"] = "work_mat_approach";
  const srf::Json holding_pet = J(R"([{"step":{"step":"pick","category":"pet","bbox":[0,0,10,700]},"ok":true}])");
  // 매트는 없다: 옛 모델이 배운 매트 이동은 모순
  CHECK(inconsistent(J(R"({"step":"navigate","marker":"work_mat_approach"})"), srf::Json::array(), obs).has_value());
  // 쥐고 있는데 wait · pick · 다른 바구니 · 이동 없이 place → 모순
  CHECK(inconsistent(J(R"({"step":"wait","seconds":0.5,"reason":"look_again"})"), holding_pet, obs).has_value());
  CHECK(inconsistent(J(R"({"step":"pick","category":"can","bbox":[0,0,10,700]})"), holding_pet, obs).has_value());
  CHECK(inconsistent(J(R"({"step":"place","bin":"bin_paper"})"), holding_pet, obs).has_value());
  CHECK(inconsistent(J(R"({"step":"place","bin":"bin_pet"})"), holding_pet, obs).has_value());  // 바구니 앞이 아님
  // 맞는 것: 바구니로 이동, 도착 뒤 같은 바구니 place
  CHECK(!inconsistent(J(R"({"step":"navigate","marker":"bin_pet_approach"})"), holding_pet, obs).has_value());
  obs["near"] = "bin_pet_approach";
  CHECK(!inconsistent(J(R"({"step":"place","bin":"bin_pet"})"), holding_pet, obs).has_value());
  // 안 쥐었는데 바구니로 이동 → 모순 (집은 뒤에만 바구니로 간다)
  CHECK(inconsistent(J(R"({"step":"navigate","marker":"bin_can_approach"})"), srf::Json::array(), obs).has_value());
  // 안 쥐었는데 place → 모순, pick 은 괜찮다
  const srf::Json empty = srf::Json::array();
  CHECK(inconsistent(J(R"({"step":"place","bin":"bin_pet"})"), empty, obs).has_value());
  CHECK(!inconsistent(J(R"({"step":"pick","category":"pet","bbox":[0,0,10,700]})"), empty, obs).has_value());
}

// 대상 고르기: ① 라이다에 걸린 (길을 막는) 물체 먼저 ② 같은 그룹에서는 화면 아래 (로봇에 가까운) 것 먼저
SRF_TEST(ai_rule_picks_lidar_blockers_first_then_nearest_to_robot) {
  using srf_recycling_ws::ai::rule_steps;
  const srf::Json task = J(R"({"task":"sort","target":"all"})");
  srf::Json obs = srf::Json::object();
  obs["near"] = "work_mat_approach";
  obs["bins"] = J(R"({"bin_can":{"capacity":5},"bin_pet":{"capacity":5}})");
  const auto picked_bbox_bottom = [&](const char* objects) {
    obs["objects"] = J(objects);
    return rule_steps(task, srf::Json::array(), obs).as_array()[0]["bbox"].as_array()[3].as_double();
  };
  // ① 화면 아래 (가깝다) 인 물체가 있어도, 라이다에 걸린 물체가 먼저
  CHECK_NEAR(300.0, picked_bbox_bottom(
      R"([{"category":"can","bbox":[0,0,10,900],"base_xyz":[0.2,0,0.03],"lidar":false},{"category":"can","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03],"lidar":true}])"), 1e-9);
  // ② 둘 다 걸렸으면 화면 아래 (로봇에 가까운) 것
  CHECK_NEAR(700.0, picked_bbox_bottom(
      R"([{"category":"can","bbox":[0,0,10,700],"base_xyz":[0.2,0,0.03],"lidar":true},{"category":"can","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03],"lidar":true}])"), 1e-9);
  // 둘 다 안 걸렸어도 같은 기준
  CHECK_NEAR(900.0, picked_bbox_bottom(
      R"([{"category":"pet","bbox":[0,0,10,900],"base_xyz":[0.2,0,0.03]},{"category":"pet","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03]}])"), 1e-9);
  // lidar 값이 없으면 (검출기만 쓰는 구성) 예전처럼 화면 아래
  CHECK_NEAR(900.0, picked_bbox_bottom(R"([{"category":"can","bbox":[0,0,10,900],"base_xyz":[0.2,0,0.03]},{"category":"can","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03]}])"), 1e-9);
}

// 이미 회수통 안에 있는 물체 (in_bin) 는 대상이 아니다 — 라이다에 걸려도 (가장 먼저 집힐 조건이어도) 다시 집지 않는다
SRF_TEST(ai_rule_never_picks_object_already_in_bin) {
  using srf_recycling_ws::ai::rule_steps;
  const srf::Json task = J(R"({"task":"sort","target":"all"})");
  srf::Json obs = srf::Json::object();
  obs["near"] = "work_mat_approach";
  obs["bins"] = J(R"({"bin_can":{"capacity":5}})");
  // 통 안의 캔 (bin_distance 0.1, lidar) 과 통 밖의 캔: 통 밖의 것을 고른다
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03],"lidar":true,"in_bin":true},{"category":"can","bbox":[0,0,10,900],"base_xyz":[0.2,0,0.03],"lidar":false,"in_bin":false}])");
  srf::Json steps = rule_steps(task, srf::Json::array(), obs);
  CHECK_EQ(std::string("pick"), first_step(steps));
  CHECK_NEAR(900.0, steps.as_array()[0]["bbox"].as_array()[3].as_double(), 1e-9);
  // 보이는 대상이 전부 통 안이면 집을 것이 없다 (집지 않고 보는 쪽으로)
  obs["objects"] = J(R"([{"category":"can","bbox":[0,0,10,300],"base_xyz":[0.2,0,0.03],"lidar":true,"in_bin":true}])");
  CHECK(first_step(rule_steps(task, srf::Json::array(), obs)) != std::string("pick"));
}
