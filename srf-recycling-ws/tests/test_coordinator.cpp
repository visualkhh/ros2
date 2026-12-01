// coordinator 흐름 시험: prompt_input → coordinator → llm/plan → vlm/step → vla/execute · Nav · 그 밖의 노드.
// 대역은 진짜 노드와 1:1 (같은 노드·서비스·액션 이름). vlm 대역은 진짜 규칙 정책(ai::rule_steps)으로 작은 세계를 흉내 낸다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nodes/ai/step_policy.hpp"
#include "nodes/coordinator/coordinator.hpp"
#include "nodes/prompt_input/prompt_input.hpp"
#include "srf/action.hpp"
#include "srf/context.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/msgs/nav2_srv.hpp"
#include "srf/node.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/scheduler/scheduler.hpp"
#include "srf/util/json.hpp"
#include "test_framework.hpp"

namespace {

using StringServer = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
using NavServer = srf::ActionServer<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                    srf::msgs::nav2::NavigateToPoseResult>;

srf::Json J(const std::string& text) { return srf::Json::parse(text).value_or(srf::Json()); }

// llm 대역: llm/plan 이 준비된 task 목록을 차례로 (마지막 것은 계속) 돌려주고 goal 을 기록한다
struct FakeLlm : srf::Node {
  std::mutex mutex;
  std::deque<std::string> answers;
  std::vector<srf::Json> goals;
  std::unique_ptr<StringServer> server;
  explicit FakeLlm(srf::Context& c, std::string tasks) : Node(c, "llm") {
    answers.push_back(std::move(tasks));
    server = std::make_unique<StringServer>(c, "llm/plan", [this](auto& handle) {
      handle.publish_feedback(srf::msgs::String{R"({"stage":"thinking"})"});
      std::lock_guard<std::mutex> lock(mutex);
      goals.push_back(J(handle.goal().data));
      const std::string tasks = answers.front();
      if (answers.size() > 1) answers.pop_front();
      return srf::msgs::String{R"({"ok":true,"model":"fake","tasks":)" + tasks + "}"};
    });
  }
  void set(std::string tasks) {
    std::lock_guard<std::mutex> lock(mutex);
    answers = {std::move(tasks)};
  }
};

// vlm 대역: vlm/step = 진짜 규칙 정책 + 작은 세계 (매트 위 물품 목록, 마지막으로 간 마커, 바구니 크기).
//   scripted 가 있으면 그 결과를 먼저 그대로 돌려준다 (모델이 이상한 답을 낸 경우).
struct FakeVlm : srf::Node {
  std::mutex mutex;
  std::vector<std::string> items;
  int capacity = 5;
  std::deque<std::string> scripted;
  std::vector<srf::Json> goals;
  std::unique_ptr<StringServer> server;
  FakeVlm(srf::Context& c, std::vector<std::string> on_mat) : Node(c, "vlm"), items(std::move(on_mat)) {
    server = std::make_unique<StringServer>(c, "vlm/step", [this](auto& handle) {
      std::lock_guard<std::mutex> lock(mutex);
      const srf::Json goal = J(handle.goal().data);
      goals.push_back(goal);
      if (!scripted.empty()) {
        const std::string out = scripted.front();
        scripted.pop_front();
        return srf::msgs::String{out};
      }
      srf::Json obs = srf::Json::object();
      obs["near"] = "";
      std::vector<std::string> left = items;
      for (const auto& h : goal["history"].as_array()) {
        if (!h["ok"].as_bool()) continue;
        const auto& s = h["step"];
        if (s["step"].as_string() == "navigate") obs["near"] = s["marker"];
        if (s["step"].as_string() == "pick") {
          const auto it = std::find(left.begin(), left.end(), s["category"].as_string());
          if (it != left.end()) left.erase(it);
        }
      }
      obs["objects"] = srf::Json::array();
      for (std::size_t i = 0; i < left.size(); ++i) {
        srf::Json o = srf::Json::object();
        o["category"] = left[i];
        o["bbox"] = J("[0,0,10," + std::to_string(500 + i) + "]");
        obs["objects"].push(o);
      }
      for (const char* bin : {"bin_can", "bin_pet", "bin_paper"}) obs["bins"][bin]["capacity"] = capacity;
      srf::Json steps = srf_recycling_ws::ai::rule_steps(goal["task"], goal["history"], obs);
      srf::Json fixed = srf::Json::array();
      for (std::size_t i = 0; i < steps.as_array().size(); ++i) {
        srf::Json s = steps.as_array()[i];
        if (i == 0 && s["step"].as_string() == "pick") s["target_xyz"] = J("[0.2,0.0,0.03]");
        fixed.push(std::move(s));
      }
      srf::Json out = srf::Json::object();
      out["ok"] = true;
      out["source"] = "rule";
      out["steps"] = fixed;
      return srf::msgs::String{out.dump()};
    });
  }
};

// vla 대역: vla/execute goal 을 기록하고 성공 (fail_next 만큼 실패)
struct FakeVla : srf::Node {
  std::mutex mutex;
  std::vector<srf::Json> goals;
  int fail_next = 0;
  std::unique_ptr<StringServer> server;
  explicit FakeVla(srf::Context& c) : Node(c, "vla") {
    server = std::make_unique<StringServer>(c, "vla/execute", [this](auto& handle) {
      bool fail = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(J(handle.goal().data));
        if (fail_next > 0) {
          --fail_next;
          fail = true;
        }
      }
      handle.publish_feedback(srf::msgs::String{R"({"step":0})"});
      return srf::msgs::String{fail ? R"({"ok":false,"error":"injected"})" : R"({"ok":true})"};
    });
  }
  std::vector<std::string> kinds() {
    std::lock_guard<std::mutex> lock(mutex);
    std::vector<std::string> out;
    for (const auto& g : goals) {
      const auto& s = g["step"];
      out.push_back(s["step"].as_string() + (s["step"].as_string() == "press" ? ":" + s["button"].as_string() : ""));
    }
    return out;
  }
};

// bt_navigator 대역: navigate_to_pose 의 x 를 기록하고 성공
struct FakeNav : srf::Node {
  std::mutex mutex;
  std::vector<double> xs;
  std::unique_ptr<NavServer> server;
  explicit FakeNav(srf::Context& c) : Node(c, "bt_navigator") {
    server = std::make_unique<NavServer>(c, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION, [this](auto& handle) {
      std::lock_guard<std::mutex> lock(mutex);
      xs.push_back(handle.goal().pose.pose.position.x);
      return srf::msgs::nav2::NavigateToPoseResult{};
    });
  }
};

// robot_status 대역: buzzer/melody 를 기록
struct FakeBuzzer : srf::Node {
  std::mutex mutex;
  std::vector<std::string> melodies;
  explicit FakeBuzzer(srf::Context& c) : Node(c, "robot_status") {
    create_service<srf::msgs::String, srf::msgs::TriggerResponse>("buzzer/melody", [this](const srf::msgs::String& m) {
      std::lock_guard<std::mutex> lock(mutex);
      melodies.push_back(m.data);
      return srf::msgs::TriggerResponse{true, "ok"};
    });
  }
  bool played(const std::string& melody) {
    std::lock_guard<std::mutex> lock(mutex);
    return std::find(melodies.begin(), melodies.end(), melody) != melodies.end();
  }
};

// map_catalog 대역: set_slam_mode · save_map 을 기록
struct FakeMapCatalog : srf::Node {
  std::mutex mutex;
  std::vector<std::string> modes;
  std::vector<std::string> saved;
  explicit FakeMapCatalog(srf::Context& c) : Node(c, "map_catalog") {
    create_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
        "map_catalog/save_map", [this](const srf::msgs::nav2::SaveMapRequest& r) {
          std::lock_guard<std::mutex> lock(mutex);
          saved.push_back(r.map_url);
          srf::msgs::nav2::SaveMapResponse response;
          response.result = true;
          return response;
        });
    create_service<srf::msgs::String, srf::msgs::Bool>("map_catalog/set_slam_mode", [this](const srf::msgs::String& r) {
      std::lock_guard<std::mutex> lock(mutex);
      modes.push_back(r.data);
      return srf::msgs::Bool{true};
    });
  }
};

// explore 대역: ticks × 0.1초 돌다가 끝 (프론티어가 없어짐 = 닫힌 공간)
struct FakeExplorer : srf::Node {
  std::unique_ptr<StringServer> server;
  std::atomic<bool> cancelled{false};
  explicit FakeExplorer(srf::Context& c, int ticks = 15) : Node(c, "explore") {
    server = std::make_unique<StringServer>(c, "explore", [this, ticks](auto& handle) {
      for (int i = 0; i < ticks; ++i) {
        if (handle.is_cancel_requested()) {
          cancelled = true;
          return srf::msgs::String{R"({"ok":false,"reason":"cancelled"})"};
        }
        handle.publish_feedback(srf::msgs::String{R"({"frontiers":3})"});
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      return srf::msgs::String{R"({"ok":true,"reason":"complete","goals":2})"};
    });
  }
};

// vlm 대역 (탐사용): vlm/detect 가 캔(조금씩 다른 위치로 여러 번)과 페트를 본다
struct FakeVlmDetect : srf::Node {
  std::atomic<int> calls{0};
  std::unique_ptr<StringServer> server;
  explicit FakeVlmDetect(srf::Context& c) : Node(c, "vlm") {
    server = std::make_unique<StringServer>(c, "vlm/detect", [this](auto&) {
      const int n = calls++;
      const double jitter = 0.05 * (n % 3);
      srf::Json out = srf::Json::object();
      out["objects"] = srf::Json::array();
      out["objects"].push(J(R"({"category":"can","label":"cola","map_xyz":[)" + std::to_string(2.0 + jitter) + R"(,1.0,0.05]})"));
      if (n > 0) out["objects"].push(J(R"({"category":"pet","label":"water","map_xyz":[4.0,3.0,0.1]})"));
      return srf::msgs::String{out.dump()};
    });
  }
};

// nav_behavior 대역: 노드 하나에 action 두 개 (nav/hide, nav/approach)
struct FakeNavBehavior : srf::Node {
  std::unique_ptr<StringServer> hide, approach;
  std::atomic<bool> cancelled{false};
  std::atomic<int> feedbacks{0};
  std::atomic<int> ticks;
  FakeNavBehavior(srf::Context& c, int t) : Node(c, "nav_behavior"), ticks(t) {
    const auto run = [this](auto& handle) {
      for (int i = 0; i < ticks.load(); ++i) {
        if (handle.is_cancel_requested()) {
          cancelled = true;
          return srf::msgs::String{R"({"ok":false,"error":"cancelled"})"};
        }
        handle.publish_feedback(srf::msgs::String{R"({"stage":"navigating","remaining":1.0})"});
        ++feedbacks;
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
      }
      return srf::msgs::String{R"({"ok":true})"};
    };
    hide = std::make_unique<StringServer>(c, "nav/hide", run);
    approach = std::make_unique<StringServer>(c, "nav/approach", run);
  }
};

// 분리수거 셀 마커: 매트 접근(x=1) · 바구니 접근(캔 2, 페트 3) · 호출 패널 접근(4) · 버튼 · 캔 바구니(capacity)
srf::msgs::MapMarkers cell_markers() {
  srf::msgs::MapMarkers m;
  m.header.frame_id = "map";
  for (const auto& [name, x] : std::vector<std::pair<std::string, double>>{
           {"work_mat_approach", 1.0}, {"bin_can_approach", 2.0}, {"bin_pet_approach", 3.0}, {"call_panel_approach", 4.0},
           {"button_supply", 4.3}, {"button_empty", 4.3}}) {
    srf::msgs::MapMarker marker;
    marker.name = name;
    marker.kind = "waypoint";
    marker.pose.position.x = x;
    marker.pose.orientation.w = 1.0;
    m.markers.push_back(marker);
  }
  return m;
}

void publish_robot_at(srf::Node& node, double x, double y) {
  srf::msgs::TFMessage tf;
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {x, y, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  node.publish("tf_static", tf, srf::QOS_LATCHED);
}

bool is_final(const std::string& stage) { return stage == "done" || stage == "failed" || stage == "cancelled"; }

// prompt/submit 후 prompt/status 에서 끝(done/failed/cancelled)이 올 때까지
srf::Json run_prompt(srf::Context& context, const std::string& text) {
  static std::atomic<int> calls{0};
  srf::Node client(context, "test_client_" + std::to_string(calls++));
  std::mutex mutex;
  srf::Json final_status;
  auto sub = client.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    const srf::Json status = J(m.data);
    if (!is_final(status["stage"].as_string())) return;
    std::lock_guard<std::mutex> lock(mutex);
    final_status = status;
  });
  const auto accepted = context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{text});
  CHECK((accepted.data.find("\"accepted\":true") != std::string::npos));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(15);
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!final_status.is_null()) return final_status;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return {};
}

srf::Json preview(srf::Context& context, const std::string& text) {
  return J(context.services().call<srf::msgs::String, srf::msgs::String>("prompt/preview", srf::msgs::String{text}).data);
}

struct Cell {
  srf::Context context;
  srf::Node map{context, "map_marker"};
  FakeNav nav{context};
  FakeVla vla{context};
  FakeBuzzer buzzer{context};
  Cell() { map.publish<srf::msgs::MapMarkers>("map_markers", cell_markers(), srf::QOS_LATCHED); }
};

}  // namespace

SRF_TEST(coordinator_sort_runs_vlm_steps_until_absent) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, {"can", "pet", "can"});
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 분리수거해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  const auto& task = status["job"]["tasks"].as_array().at(0);
  CHECK_EQ(std::string("done"), task["state"].as_string());
  CHECK_EQ(std::int64_t{2}, task["detail"]["placed"]["bin_can"].as_int());
  CHECK_EQ(std::string("absent"), task["detail"]["reason"].as_string());
  // 매트 → 집기 → 캔 바구니 → 넣기 (×2) → 매트 (다시 두 번 봐도 없음)
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "pick", "place"}));
  {
    std::lock_guard<std::mutex> lock(cell.nav.mutex);
    CHECK((cell.nav.xs == std::vector<double>{1.0, 2.0, 1.0, 2.0, 1.0}));
  }
  // VLA 에는 step 과 학습 데이터와 같은 지시문, pick 에는 3D 위치
  const srf::Json first = cell.vla.goals.front();
  CHECK_EQ(std::string("pick up the can"), first["instruction"].as_string());
  CHECK_EQ(std::size_t{3}, first["step"]["target_xyz"].as_array().size());
  // job 기록: step 마다 상태
  bool all_done = true;
  for (const auto& s : task["steps"].as_array()) all_done = all_done && s["state"].as_string() == "done";
  CHECK(all_done);
  CHECK_EQ(std::string("done"), task["steps"].as_array().back()["step"]["step"].as_string());
}

SRF_TEST(coordinator_runs_tasks_in_order) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can","where":"here"},{"task":"press","button":"supply"}])");
  FakeVlm vlm(cell.context, {"can", "can"});
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣고 리필 요청해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  // where=here: 매트로 가지 않고 하나만 → 그다음 호출 패널에서 리필 버튼
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "press:supply"}));
  std::lock_guard<std::mutex> lock(cell.nav.mutex);
  CHECK((cell.nav.xs == std::vector<double>{2.0, 4.0}));
}

SRF_TEST(coordinator_sort_presses_empty_when_bin_full) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can","when_bin_full":"request_empty"}])");
  FakeVlm vlm(cell.context, {"can", "can"});
  vlm.capacity = 1;
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  CHECK_EQ(std::string("done"), run_prompt(cell.context, "분리수거하다 통이 차면 치워 달라고 해")["stage"].as_string());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "press:empty", "pick", "place"}));
}

SRF_TEST(coordinator_sort_fails_and_alarms_when_bin_full_by_default) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"},{"task":"buzzer","melody":"success"}])");
  FakeVlm vlm(cell.context, {"can", "can"});
  vlm.capacity = 1;
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 넣고 노래해");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());
  CHECK(status["error"].as_string().find("bin_full") != std::string::npos);
  CHECK_EQ(std::string("skipped"), status["job"]["tasks"].as_array().at(1)["state"].as_string());  // 뒤 task 는 안 한다
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place"}));
  CHECK(cell.buzzer.played("alarm"));      // 사람을 부른다
  CHECK(!cell.buzzer.played("success"));
}

SRF_TEST(coordinator_failed_pick_is_retried_from_fresh_observation) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can","where":"here"}])");
  FakeVlm vlm(cell.context, {"can"});
  cell.vla.fail_next = 1;
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣어");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "pick", "place"}));
  // 두 번째 vlm/step 은 실패한 pick 을 이력으로 받았다
  std::lock_guard<std::mutex> lock(vlm.mutex);
  CHECK(!vlm.goals.at(1)["history"].as_array().at(0)["ok"].as_bool(true));
}

SRF_TEST(coordinator_rejects_step_outside_vocabulary) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, {"can"});
  vlm.scripted.push_back(R"({"ok":true,"source":"model","steps":[{"step":"jump","height":2}]})");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 넣어");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());
  CHECK(status["error"].as_string().find("jump") != std::string::npos);
  CHECK(cell.vla.kinds().empty());
}

SRF_TEST(coordinator_asks_llm_again_with_reason_then_runs) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"go_to","place":"주방"}])");  // 지도에 없는 장소 (지어냄)
  llm.answers.push_back(R"([{"task":"go_to","place":"work_mat_approach"}])");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  CHECK_EQ(std::string("done"), run_prompt(cell.context, "주방으로 가")["stage"].as_string());
  {
    std::lock_guard<std::mutex> lock(llm.mutex);
    CHECK_EQ(std::size_t{2}, llm.goals.size());
    CHECK(llm.goals[1]["rejected"]["reason"].as_string().find("모르는 장소: 주방") != std::string::npos);
    CHECK(llm.goals[1]["rejected"]["reason"].as_string().find("work_mat_approach") != std::string::npos);  // 아는 장소를 알려 준다
  }
  std::lock_guard<std::mutex> lock(cell.nav.mutex);
  CHECK((cell.nav.xs == std::vector<double>{1.0}));
}

SRF_TEST(coordinator_gives_up_after_second_bad_plan) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"drive","meters":2}])");  // direction 이 없다 (두 번 다)
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "2미터");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());
  CHECK(status["error"].as_string().find("direction") != std::string::npos);
  const srf::Json shown = preview(cell.context, "2미터");
  CHECK(!shown["ok"].as_bool(true));
}

SRF_TEST(coordinator_passes_recent_jobs_to_llm_and_answers_reply) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"buzzer","melody":"beep"}])");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  CHECK_EQ(std::string("done"), run_prompt(cell.context, "삐 해")["stage"].as_string());
  llm.set(R"([{"task":"reply","text":"방금 삐 소리를 냈어요."}])");
  const srf::Json status = run_prompt(cell.context, "방금 뭐 했어?");
  CHECK_EQ(std::string("방금 삐 소리를 냈어요."), status["answer"].as_string());
  std::lock_guard<std::mutex> lock(llm.mutex);
  const auto& history = llm.goals.back()["history"].as_array();
  CHECK_EQ(std::size_t{1}, history.size());
  CHECK_EQ(std::string("삐 해"), history.at(0)["text"].as_string());
  CHECK_EQ(std::string("buzzer melody=beep"), history.at(0)["tasks"].as_array().at(0)["task"].as_string());
}

SRF_TEST(coordinator_preview_plans_without_running) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"all"},{"task":"press","button":"supply"}])");
  FakeVlm vlm(cell.context, {"can"});
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const srf::Json shown = preview(cell.context, "분리수거하고 리필 요청해");
  CHECK(shown["ok"].as_bool());
  CHECK_EQ(std::size_t{2}, shown["tasks"].as_array().size());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK(cell.vla.kinds().empty());
}

SRF_TEST(coordinator_explore_maps_and_marks_what_vlm_sees) {
  srf::Context context;
  FakeBuzzer buzzer(context);
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.3}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const srf::Json status = run_prompt(context, "주변을 둘러보며 환경을 조사해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  const auto& detail = status["job"]["tasks"].as_array().at(0)["detail"];
  CHECK_EQ(std::string("complete"), detail["explore"]["reason"].as_string());
  {
    std::lock_guard<std::mutex> lock(catalog.mutex);
    CHECK((catalog.modes == std::vector<std::string>{"mapping"}));
    CHECK_EQ(std::size_t{1}, catalog.saved.size());  // 닫힌 공간 → 자동 저장
  }
  // 캔은 여러 번 봤어도 마커 하나 (가까운 같은 종류는 합친다), 페트는 따로
  const auto all = markers.markers();
  CHECK_EQ(std::size_t{2}, all.markers.size());
  const auto* can = srf::nodes::find_marker(all, "seen_can_1");
  CHECK(can != nullptr && srf::nodes::find_marker(all, "seen_pet_2") != nullptr);
  if (can != nullptr) {
    CHECK(srf::nodes::marker_property_number(can->properties, "seen").value_or(0) >= 2);
    CHECK(can->pose.position.x > 1.99 && can->pose.position.x < 2.11);  // 본 위치들의 평균
  }
  CHECK(buzzer.played("success"));
}

SRF_TEST(coordinator_remember_place_then_go_to) {
  srf::Context context;
  srf::Node world(context, "world");
  publish_robot_at(world, 1.5, -2.0);
  FakeLlm llm(context, R"([{"task":"remember_place","name":"dock"}])");
  FakeNav nav(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::mutex mutex;
  srf::Json job;
  srf::Node viewer(context, "viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("coordinator/job", [&](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    job = J(m.data);
  }, srf::QOS_LATCHED);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  CHECK_EQ(std::string("done"), run_prompt(context, "여기를 dock 으로 기억해")["stage"].as_string());
  const auto remembered = markers.markers();
  const auto* dock = srf::nodes::find_marker(remembered, "dock");
  CHECK(dock != nullptr);
  if (dock != nullptr) CHECK_NEAR(1.5, dock->pose.position.x, 1e-9);
  llm.set(R"([{"task":"go_to","place":"dock"}])");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // coordinator 가 map_markers 를 받게
  CHECK_EQ(std::string("done"), run_prompt(context, "dock 으로 가")["stage"].as_string());
  {
    std::lock_guard<std::mutex> lock(nav.mutex);
    CHECK((nav.xs == std::vector<double>{1.5}));
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK_EQ(std::string("done"), job["state"].as_string());
  CHECK_EQ(std::string("go_to place=dock"), job["tasks"].as_array().at(0)["text"].as_string());
}

SRF_TEST(coordinator_remember_start_position_keeps_one_start) {
  srf::Context context;
  srf::Node world(context, "world");
  publish_robot_at(world, 0.5, 0.7);
  FakeLlm llm(context, R"([{"task":"remember_place","name":"","role":"start"}])");
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::msgs::MapMarkers existing;
  srf::msgs::MapMarker home;
  home.name = "robot_home";
  home.kind = "home";
  home.pose.orientation.w = 1.0;
  home.properties = {{"role", "start"}};
  existing.markers.push_back(home);
  markers.upsert(existing);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK_EQ(std::string("done"), run_prompt(context, "지금 위치를 초기 위치로 기억해")["stage"].as_string());
  const auto all = markers.markers();
  const auto* start = srf::nodes::find_marker(all, "start");
  const auto* old = srf::nodes::find_marker(all, "robot_home");
  CHECK(start != nullptr && old != nullptr);
  if (start != nullptr && old != nullptr) {
    CHECK_EQ(std::string("start"), srf::nodes::marker_property(start->properties, "role").value_or(""));
    CHECK(!srf::nodes::marker_property(old->properties, "role").has_value());  // 출발 위치는 하나
  }
}

SRF_TEST(coordinator_new_job_preempts_running_job) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);  // 10초 탐사
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"});
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  llm.set(R"([{"task":"save_map","name":"half"}])");
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"지금까지 한 거 저장해"});
  bool saved = false;
  for (int i = 0; i < 100 && !saved; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::lock_guard<std::mutex> lock(catalog.mutex);
    saved = std::find(catalog.saved.begin(), catalog.saved.end(), "half") != catalog.saved.end();
  }
  CHECK(saved);
  CHECK(explorer.cancelled.load());  // 하던 탐사는 취소됐다
}

SRF_TEST(coordinator_cancel_stops_current_job_only) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::atomic<bool> saw_cancelled{false}, saw_failed{false};
  srf::Node viewer(context, "cancel_viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    const std::string stage = J(m.data)["stage"].as_string();
    if (stage == "cancelled") saw_cancelled.store(true);
    if (stage == "failed") saw_failed.store(true);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"});
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  for (int i = 0; i < 60 && !explorer.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(explorer.cancelled.load());
  for (int i = 0; i < 40 && !saw_cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(saw_cancelled.load() && !saw_failed.load());  // 취소는 실패가 아니다
  CHECK((!context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  // 취소·비상 정지 뒤에도 다음 계획은 된다
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/stop", {}).success));
  CHECK(preview(context, "탐사해")["ok"].as_bool());
}

SRF_TEST(coordinator_stop_during_drive_reports_cancelled) {
  srf::Context context;
  srf::Node world(context, "world");
  FakeLlm llm(context, R"([{"task":"drive","direction":"forward","meters":2}])");
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::atomic<bool> saw_cancelled{false};
  srf::Node viewer(context, "drive_viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    if (J(m.data)["stage"].as_string() == "cancelled") saw_cancelled.store(true);
  });
  // odom 이 있어야 주행을 시작한다. 조금씩 움직이는 로봇 (막힘 판정에 걸리지 않게)
  std::atomic<double> x{0.0};
  auto odom_timer = world.create_timer(0.05, [&] {
    srf::msgs::Odometry odom;
    odom.pose.pose.orientation.w = 1.0;
    x.store(x.load() + 0.01);
    odom.pose.pose.position.x = x.load();
    world.publish("odom", odom);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"앞으로 2미터 가"});
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/stop", {}).success));
  for (int i = 0; i < 40 && !saw_cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(saw_cancelled.load());
}

SRF_TEST(coordinator_hide_is_action_with_feedback_and_cancel) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"hide"}])");
  FakeNavBehavior behavior(context, 5);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK_EQ(std::string("done"), run_prompt(context, "숨어")["stage"].as_string());
  CHECK(behavior.feedbacks.load() >= 3);
  behavior.ticks = 100;
  llm.set(R"([{"task":"approach"}])");
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"앞에 붙어"});
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  for (int i = 0; i < 40 && !behavior.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(behavior.cancelled.load());
}

SRF_TEST(coordinator_schedule_tasks_register_list_and_run) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"schedule_add","name":"daily_beep","when":"0 9 * * *","command":"삐 소리 내"}])");
  FakeBuzzer buzzer(context);
  srf::nodes::Scheduler scheduler(context, "scheduler", {{"tick_period", 0.0}});
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  srf::Json done = run_prompt(context, "매일 아침 9시에 삐 소리 내");
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK(done["answer"].as_string().find("daily_beep: 0 9 * * *") != std::string::npos);
  // "10분 뒤에 ..." → @in 10m 을 coordinator 가 @at 시각으로
  llm.set(R"([{"task":"schedule_add","name":"later","when":"@in 10m","command":"삐 소리 내"}])");
  (void)run_prompt(context, "10분 뒤에 삐 소리 내");
  const auto jobs = scheduler.call("list", srf::Json::object())["jobs"].as_array();
  CHECK_EQ(std::size_t{2}, jobs.size());
  CHECK(jobs.size() == 2 && jobs[1]["cron"].as_string().rfind("@at 20", 0) == 0);
  llm.set(R"([{"task":"schedule_list"}])");
  CHECK(run_prompt(context, "스케줄 뭐 있어?")["answer"].as_string().find("later: @at") != std::string::npos);
  llm.set(R"([{"task":"schedule_remove","name":"nope"}])");
  CHECK_EQ(std::string("failed"), run_prompt(context, "nope 지워")["stage"].as_string());
  // 강제 실행: scheduler → coordinator/task (action) → 그 문장을 계획·실행 → 결과가 기록에
  llm.set(R"([{"task":"buzzer","melody":"beep"}])");
  srf::Json run = srf::Json::object();
  run["name"] = "daily_beep";
  CHECK(scheduler.call("run", run)["ok"].as_bool());
  std::string state;
  for (int i = 0; i < 100; ++i) {
    scheduler.tick(std::time(nullptr));
    const auto runs = scheduler.call("history", run)["runs"].as_array();
    state = runs.empty() ? "" : runs.front()["state"].as_string();
    if (state != "running") break;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  CHECK_EQ(std::string("done"), state);
  CHECK(buzzer.played("beep"));
}
