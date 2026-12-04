// coordinator 흐름 시험: prompt_input → coordinator → llm/plan → vlm/step → vla/execute · Nav · 그 밖의 노드.
// 대역은 진짜 노드와 1:1 (같은 노드·서비스·액션 이름). vlm 대역은 진짜 규칙 정책(ai::rule_steps)으로 작은 세계를 흉내 낸다.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nodes/ai/step_policy.hpp"
#include "nodes/coordinator/coordinator.hpp"
#include "nodes/object_marker/object_marker.hpp"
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

// 작은 세계 (시뮬레이터 진실값 흉내): 매트 위 물품, 바구니 채움, 쥔 것. vla 대역이 바꾸고 vlm 대역이 본다.
struct World {
  std::mutex mutex;
  std::vector<std::string> items;
  std::map<std::string, int> bins;
  std::string held;
  int capacity = 5;
};

// vlm 대역: vlm/step = 진짜 규칙 정책(ai::rule_steps) + 세계 관측 (가까운 마커는 마지막으로 성공한 이동).
//   scripted 가 있으면 그 결과를 먼저 그대로 돌려준다 (모델이 이상한 답·오류를 낸 경우).
struct FakeVlm : srf::Node {
  std::mutex mutex;
  World& world;
  std::deque<std::string> scripted;
  std::vector<srf::Json> goals;
  std::unique_ptr<StringServer> server;
  FakeVlm(srf::Context& c, World& w) : Node(c, "vlm"), world(w) {
    server = std::make_unique<StringServer>(c, "vlm/step", [this](auto& handle) {
      const srf::Json goal = J(handle.goal().data);
      {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(goal);
        if (!scripted.empty()) {
          const std::string out = scripted.front();
          scripted.pop_front();
          return srf::msgs::String{out};
        }
      }
      srf::Json obs = srf::Json::object();
      obs["near"] = "";
      for (const auto& h : goal["history"].as_array()) {
        if (h["ok"].as_bool() && h["step"]["step"].as_string() == "navigate") obs["near"] = h["step"]["marker"];
      }
      obs["objects"] = srf::Json::array();
      {
        std::lock_guard<std::mutex> lock(world.mutex);
        for (std::size_t i = 0; i < world.items.size(); ++i) {
          srf::Json o = srf::Json::object();
          o["category"] = world.items[i];
          o["bbox"] = J("[0,0,10," + std::to_string(500 + i) + "]");
          o["base_xyz"] = J("[0.2,0.0,0.03]");  // 팔 닿는 거리 바로 앞 (다가가기 없이 집는다)
          obs["objects"].push(o);
        }
        for (const char* bin : {"can", "pet", "paper"}) {
          obs["bins"][std::string("bin_") + bin]["capacity"] = world.capacity;
          obs["bins"][std::string("bin_") + bin]["count"] = world.bins[bin];
        }
        obs["holding"] = world.held;
      }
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

// vla 대역: vla/execute goal 을 기록하고 세계를 바꾼다 (fail_next 만큼 실패)
struct FakeVla : srf::Node {
  std::mutex mutex;
  World& world;
  std::vector<srf::Json> goals;
  int fail_next = 0;
  std::unique_ptr<StringServer> server;
  FakeVla(srf::Context& c, World& w) : Node(c, "vla"), world(w) {
    server = std::make_unique<StringServer>(c, "vla/execute", [this](auto& handle) {
      const srf::Json goal = J(handle.goal().data);
      {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(goal);
        if (fail_next > 0) {
          --fail_next;
          return srf::msgs::String{R"({"ok":false,"error":"injected"})"};
        }
      }
      handle.publish_feedback(srf::msgs::String{R"({"step":0})"});
      const auto& s = goal["step"];
      std::lock_guard<std::mutex> lock(world.mutex);
      if (s["step"].as_string() == "pick") {
        const auto it = std::find(world.items.begin(), world.items.end(), s["category"].as_string());
        if (it != world.items.end()) world.items.erase(it);
        world.held = s["category"].as_string();
      } else if (s["step"].as_string() == "place") {
        ++world.bins[s["bin"].as_string().substr(4)];
        world.held.clear();
      } else if (s["button"].as_string() == "empty") {
        world.bins.clear();
      }
      return srf::msgs::String{R"({"ok":true})"};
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
  int fail_next = 0;  // 이만큼은 실패 (Aborted) — 길이 막힌 경우
  std::unique_ptr<NavServer> server;
  explicit FakeNav(srf::Context& c) : Node(c, "bt_navigator") {
    server = std::make_unique<NavServer>(c, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION, [this](auto& handle) {
      std::lock_guard<std::mutex> lock(mutex);
      xs.push_back(handle.goal().pose.pose.position.x);
      if (fail_next > 0) {
        --fail_next;
        throw std::runtime_error("경로 없음");
      }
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

// map_catalog 대역: set_slam_mode · save_map · load_map 을 기록 (진짜처럼 load_map 은 localization 으로 바꾼다)
struct FakeMapCatalog : srf::Node {
  std::mutex mutex;
  std::vector<std::string> modes;
  std::vector<std::string> saved;
  std::vector<std::string> loaded;
  explicit FakeMapCatalog(srf::Context& c) : Node(c, "map_catalog") {
    create_service<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
        "map_catalog/save_map", [this](const srf::msgs::nav2::SaveMapRequest& r) {
          std::lock_guard<std::mutex> lock(mutex);
          saved.push_back(r.map_url);
          srf::msgs::nav2::SaveMapResponse response;
          response.result = true;
          return response;
        });
    create_service<srf::msgs::nav2::LoadMapRequest, srf::msgs::nav2::LoadMapResponse>(
        "map_catalog/load_map", [this](const srf::msgs::nav2::LoadMapRequest& r) {
          std::lock_guard<std::mutex> lock(mutex);
          loaded.push_back(r.map_url);
          modes.push_back("localization");  // map_catalog 는 지도를 불러오면 SLAM 을 localization 으로 바꾼다
          srf::msgs::nav2::LoadMapResponse response;
          response.result = srf::msgs::nav2::LoadMapResponse::RESULT_SUCCESS;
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
// vlm 노드가 하는 일의 대역: 본 것을 object_marker 에 (서비스로) 반영해 달라고 요청한다. object_marker 가 없으면 넘어간다
void observe(srf::Context& context, const srf::Json& seen) {
  try {
    (void)context.services().call<srf::msgs::String, srf::msgs::Bool>("object_marker/observe", srf::msgs::String{seen.dump()});
  } catch (const std::exception&) {
  }
}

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
      srf::Json seen = srf::Json::object();  // 진짜 vlm 노드처럼 본 것을 토픽으로도 낸다 (object_marker 가 마커로)
      seen["stamp"] = now();
      seen["objects"] = out["objects"];
      publish<srf::msgs::String>("vlm/objects", srf::msgs::String{seen.dump()}, srf::QOS_LATCHED);
      observe(context(), seen);
      return srf::msgs::String{out.dump()};
    });
  }
};

// vlm 대역: 처음 N 번만 캔 하나를 보고 그 뒤로는 아무것도 못 본다 (치워졌다)
struct FakeVlmVanish : srf::Node {
  std::atomic<int> calls{0};
  std::unique_ptr<StringServer> server;
  FakeVlmVanish(srf::Context& c, int seen_for) : Node(c, "vlm") {
    server = std::make_unique<StringServer>(c, "vlm/detect", [this, seen_for](auto&) {
      srf::Json out = srf::Json::object();
      out["objects"] = srf::Json::array();
      if (calls++ < seen_for) out["objects"].push(J(R"({"category":"can","label":"cola","map_xyz":[2.0,1.0,0.05]})"));
      srf::Json seen = srf::Json::object();
      seen["stamp"] = now();
      seen["objects"] = out["objects"];
      publish<srf::msgs::String>("vlm/objects", srf::msgs::String{seen.dump()}, srf::QOS_LATCHED);
      observe(context(), seen);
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
  World world;
  srf::Node map{context, "map_marker"};
  FakeNav nav{context};
  FakeVla vla{context, world};
  FakeBuzzer buzzer{context};
  explicit Cell(std::vector<std::string> items = {}, int capacity = 5) {
    world.items = std::move(items);
    world.capacity = capacity;
    map.publish<srf::msgs::MapMarkers>("map_markers", cell_markers(), srf::QOS_LATCHED);
  }
};

// job["work"] 의 Work 사슬(work 안에 다음 Work)을 시간순 한 줄로 편다.
std::vector<const srf::Json*> chain(const srf::Json& job) {
  std::vector<const srf::Json*> out;
  for (const srf::Json* w = &job["work"]; w->is_object(); w = &(*w)["work"]) out.push_back(w);
  return out;
}

bool has_event(const srf::Json& job, const std::string& kind) {
  for (const auto& e : job["events"].as_array()) {
    if (e["kind"].as_string() == kind) return true;
  }
  return false;
}

}  // namespace

SRF_TEST(coordinator_sort_runs_vlm_steps_until_absent) {
  Cell cell({"can", "pet", "can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 분리수거해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  const auto& task = status["job"]["tasks"].as_array().at(0);
  CHECK_EQ(std::string("done"), task["state"].as_string());
  CHECK_EQ(std::int64_t{2}, task["detail"]["placed"]["bin_can"].as_int());
  CHECK_EQ(std::string("absent"), task["detail"]["reason"].as_string());
  CHECK_EQ(std::string("2개를 분리수거함에 넣었어요"), task["detail"]["answer"].as_string());
  // 바닥에서 집기 → 캔 바구니 → 넣기 (×2, 매트로 돌아가지 않는다) → 두 번 봐도 없음
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "pick", "place"}));
  {
    std::lock_guard<std::mutex> lock(cell.nav.mutex);
    CHECK((cell.nav.xs == std::vector<double>{2.0}));  // 두 번째는 이미 바구니 앞이라 이동 없이 넣는다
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
  CHECK_EQ(std::string("vla"), task["steps"].as_array().at(0)["node"].as_string());
  CHECK_EQ(std::string("nav2"), task["steps"].as_array().at(1)["node"].as_string());
  CHECK(task["steps"].as_array().at(0)["finished"].as_double() >= task["steps"].as_array().at(0)["started"].as_double());
}

SRF_TEST(coordinator_runs_tasks_in_order) {
  Cell cell({"can", "can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"},{"task":"press","button":"supply"}])");
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣고 리필 요청해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  // 바닥의 캔 둘을 다 넣고 → 그다음 호출 패널에서 리필 버튼
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "pick", "place", "press:supply"}));
  std::lock_guard<std::mutex> lock(cell.nav.mutex);
  CHECK((cell.nav.xs == std::vector<double>{2.0, 4.0}));
}

SRF_TEST(coordinator_sort_presses_empty_when_bin_full) {
  Cell cell({"can", "can"}, 1);
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can","when_bin_full":"request_empty"}])");
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  CHECK_EQ(std::string("done"), run_prompt(cell.context, "분리수거하다 통이 차면 치워 달라고 해")["stage"].as_string());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "press:empty", "pick", "place"}));
}

SRF_TEST(coordinator_replans_after_failure_and_reply_only_is_still_failure) {
  Cell cell({"can", "can"}, 1);
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"},{"task":"buzzer","melody":"success"}])");
  llm.answers.push_back(R"([{"task":"reply","text":"캔 바구니가 꽉 찼어요. 비워 주세요."}])");  // 다시 계획 → 말로만
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 넣고 노래해");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());  // 말로만 답했으니 해낸 게 아니다
  CHECK(status["answer"].as_string().find("꽉 찼어요") != std::string::npos);
  const auto& job = status["job"];
  CHECK(has_event(job, "replan"));
  // Work 사슬: job → 계획(처음, 실패) → … → 재계획 #1 → 새 task
  const auto work = chain(job);
  std::vector<const srf::Json*> plans;
  for (const auto* w : work) {
    if ((*w)["type"].as_string() == "plan") plans.push_back(w);
  }
  CHECK_EQ(std::string("job"), (*work.at(0))["type"].as_string());
  CHECK_EQ(std::size_t{2}, plans.size());
  CHECK_EQ(std::string("failed"), (*plans.at(0))["state"].as_string());
  CHECK((*plans.at(1))["name"].as_string().find("재계획 #1") != std::string::npos);
  CHECK((*plans.at(1))["detail"].as_string().find("bin_full") != std::string::npos);  // 재계획 이유
  CHECK_EQ(std::string("task"), (*plans.at(1))["work"]["type"].as_string());  // 재계획 바로 다음 Work 가 새 task
  const auto& tasks = job["tasks"].as_array();
  CHECK_EQ(std::size_t{3}, tasks.size());
  CHECK_EQ(std::string("failed"), tasks.at(0)["state"].as_string());
  CHECK(tasks.at(0)["error"].as_string().find("bin_full") != std::string::npos);
  CHECK_EQ(std::string("replaced"), tasks.at(1)["state"].as_string());  // 새 계획이 대신했다
  CHECK_EQ(std::string("replan#1"), tasks.at(2)["origin"].as_string());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place"}));
  CHECK(cell.buzzer.played("alarm"));
  CHECK(!cell.buzzer.played("success"));
  // LLM 은 실패 이유와 진행을 받았다
  std::lock_guard<std::mutex> lock(llm.mutex);
  CHECK(llm.goals.at(1)["progress"]["failed"]["error"].as_string().find("bin_full") != std::string::npos);
  CHECK_EQ(std::string("buzzer"), llm.goals.at(1)["progress"]["remaining"].as_array().at(0)["task"].as_string());
}

SRF_TEST(coordinator_replan_recovers_full_bin) {
  Cell cell({"can", "can"}, 1);
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  llm.answers.push_back(R"([{"task":"press","button":"empty"},{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "캔 넣어");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK(status["recovered"].as_bool());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "place", "press:empty", "pick", "place"}));
}

SRF_TEST(coordinator_failed_pick_is_retried_from_fresh_observation) {
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  cell.vla.fail_next = 1;
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣어");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "pick", "place"}));
  CHECK(has_event(status["job"], "retry"));
  CHECK_EQ(2, status["job"]["tasks"].as_array().at(0)["steps"].as_array().at(1)["attempt"].as_int());  // 같은 pick 두 번째
  // Work 사슬: 같은 pick 두 시도는 step Work 둘 (실패 → 성공, attempt 1 → 2), 재시도 이벤트는 일어난 Work 의 events
  bool saw_attempts = false, saw_event = false;
  const auto work = chain(status["job"]);
  for (std::size_t i = 0; i < work.size(); ++i) {
    for (const auto& e : (*work[i])["events"].as_array()) saw_event = saw_event || e["kind"].as_string() == "retry";
    if (!saw_attempts && i + 1 < work.size() && (*work[i])["type"].as_string() == "step" && (*work[i + 1])["type"].as_string() == "step" &&
        (*work[i + 1])["attempt"].as_int() == 2) {
      saw_attempts = true;
      CHECK_EQ(1, (*work[i])["attempt"].as_int());
      CHECK_EQ(std::string("failed"), (*work[i])["state"].as_string());
      CHECK_EQ(std::string("done"), (*work[i + 1])["state"].as_string());
    }
  }
  CHECK(saw_attempts && saw_event);
  // 두 번째 vlm/step 은 실패한 pick 을 이력으로 받았다
  std::lock_guard<std::mutex> lock(vlm.mutex);
  CHECK(!vlm.goals.at(1)["history"].as_array().at(0)["ok"].as_bool(true));
}

SRF_TEST(coordinator_rejects_step_outside_vocabulary) {
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  vlm.scripted.push_back(R"({"ok":true,"source":"model","steps":[{"step":"jump","height":2}]})");
  srf_recycling_ws::Coordinator coordinator(cell.context, {{"max_replans", 0.0}});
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
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"all"},{"task":"press","button":"supply"}])");
  FakeVlm vlm(cell.context, cell.world);
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const srf::Json shown = preview(cell.context, "분리수거하고 리필 요청해");
  CHECK(shown["ok"].as_bool());
  CHECK_EQ(std::size_t{2}, shown["tasks"].as_array().size());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK(cell.vla.kinds().empty());
}

SRF_TEST(coordinator_retries_vlm_step_and_records_fallback) {
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  vlm.scripted.push_back(R"({"ok":false,"error":"sidecar busy"})");  // 한 번 실패 → 다시
  vlm.scripted.push_back(R"({"ok":true,"source":"rule_fallback","model_error":"답이 JSON 이 아니다",
                             "steps":[{"step":"pick","category":"can","bbox":[0,0,10,500],"target_xyz":[0.2,0,0.03]}]})");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣어");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK(has_event(status["job"], "retry"));
  CHECK(has_event(status["job"], "fallback"));
  CHECK_EQ(std::string("rule_fallback"), status["job"]["tasks"].as_array().at(0)["steps"].as_array().at(0)["source"].as_string());
}

SRF_TEST(coordinator_guard_stops_same_failing_step) {
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  cell.vla.fail_next = 100;
  srf_recycling_ws::Coordinator coordinator(cell.context, {{"max_replans", 0.0}});
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣어");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());
  CHECK(has_event(status["job"], "guard"));
  CHECK((cell.vla.kinds() == std::vector<std::string>{"pick", "pick", "pick"}));
}

SRF_TEST(coordinator_failed_pick_then_absent_is_not_success) {
  Cell cell({"can"});
  FakeLlm llm(cell.context, R"([{"task":"sort","target":"can"}])");
  FakeVlm vlm(cell.context, cell.world);
  cell.vla.fail_next = 1;  // 집기 실패 → 그 사이 물체를 못 보게 된다 (검출이 놓침)
  vlm.scripted.push_back(R"({"ok":true,"source":"rule","steps":[{"step":"pick","category":"can","bbox":[0,0,10,500],"target_xyz":[0.2,0,0.03]}]})");
  vlm.scripted.push_back(R"({"ok":true,"source":"rule","steps":[{"step":"done","reason":"absent"}]})");
  srf_recycling_ws::Coordinator coordinator(cell.context, {{"max_replans", 0.0}});
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const srf::Json status = run_prompt(cell.context, "앞에 있는 캔 넣어");
  CHECK_EQ(std::string("failed"), status["stage"].as_string());  // 하나도 못 넣었는데 "완료" 가 되면 안 된다
  CHECK(status["error"].as_string().find("찾지 못했다") != std::string::npos);
}

SRF_TEST(coordinator_blocked_navigation_backs_up_and_replans_path) {
  Cell cell;
  cell.nav.fail_next = 1;  // 처음 경로는 막혔다
  FakeLlm llm(cell.context, R"([{"task":"go_to","place":"work_mat_approach"}])");
  srf::Node world(cell.context, "world");
  std::atomic<double> x{0.0};
  auto odom_timer = world.create_timer(0.05, [&] {  // 뒤로 물러나는 동안 움직이는 로봇
    srf::msgs::Odometry odom;
    odom.pose.pose.orientation.w = 1.0;
    x.store(x.load() - 0.01);
    odom.pose.pose.position.x = x.load();
    world.publish("odom", odom);
  });
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const srf::Json status = run_prompt(cell.context, "작업 매트로 가");
  CHECK_EQ(std::string("done"), status["stage"].as_string());  // 다시 찾은 경로로 도착
  std::lock_guard<std::mutex> lock(cell.nav.mutex);
  CHECK_EQ(std::size_t{2}, cell.nav.xs.size());  // 두 번째 시도
  bool saw = false;
  for (const auto& e : status["job"]["events"].as_array()) {
    saw = saw || (e["kind"].as_string() == "retry" && e["message"].as_string().find("뒤로 물러나") != std::string::npos);
  }
  CHECK(saw);
}

SRF_TEST(coordinator_stop_sentence_is_a_task) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"stop"}])");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const srf::Json status = run_prompt(cell.context, "멈춰");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK_EQ(std::string("멈췄어요"), status["answer"].as_string());
  std::lock_guard<std::mutex> lock(llm.mutex);
  CHECK_EQ(std::size_t{1}, llm.goals.size());  // 단어 지름길 없이 LLM 이 계획했다
}

SRF_TEST(prompt_input_keeps_job_history) {
  Cell cell;
  FakeLlm llm(cell.context, R"([{"task":"buzzer","melody":"beep"}])");
  srf_recycling_ws::Coordinator coordinator(cell.context);
  srf_recycling_ws::PromptInput prompt(cell.context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  CHECK_EQ(std::string("done"), run_prompt(cell.context, "삐 해")["stage"].as_string());
  llm.set(R"([{"task":"go_to","place":"없는곳"}])");
  CHECK_EQ(std::string("failed"), run_prompt(cell.context, "없는 곳으로 가")["stage"].as_string());
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  // prompt/history = 요청한 순서(오래된 것 → 최신)의 Work 배열. 각 Work 는 job 하나의 실행 기록 전체.
  const srf::Json history =
      J(cell.context.services().call<srf::msgs::String, srf::msgs::String>("prompt/history", srf::msgs::String{}).data);
  const auto& works = history.as_array();
  CHECK_EQ(std::size_t{2}, works.size());
  if (works.size() == 2) {
    CHECK_EQ(std::string("job"), works[0]["type"].as_string());
    CHECK_EQ(std::string("삐 해"), works[0]["name"].as_string());  // 먼저 요청한 것이 앞
    CHECK_EQ(std::string("done"), works[0]["state"].as_string());
    CHECK_EQ(std::string("없는 곳으로 가"), works[1]["name"].as_string());
    CHECK_EQ(std::string("failed"), works[1]["state"].as_string());
    CHECK(!works[1]["detail"].as_string().empty());  // 실패 이유
    CHECK(works[0]["id"].as_string() != works[1]["id"].as_string());
    // 지난 job 도 계층이 그대로 남아 있다: job → 계획 → task …
    CHECK_EQ(std::string("plan"), works[0]["work"]["type"].as_string());
    CHECK_EQ(std::string("task"), works[0]["work"]["work"]["type"].as_string());
    CHECK_EQ(std::string("buzzer melody=beep"), works[0]["work"]["work"]["name"].as_string());
  }
}

SRF_TEST(coordinator_explore_maps_and_marks_what_vlm_sees) {
  srf::Context context;
  FakeBuzzer buzzer(context);
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.3}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const srf::Json status = run_prompt(context, "주변을 둘러보며 환경을 조사해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  const auto& detail = status["job"]["tasks"].as_array().at(0)["detail"];
  CHECK_EQ(std::string("complete"), detail["explore"]["reason"].as_string());
  {
    std::lock_guard<std::mutex> lock(catalog.mutex);
    // 탐사(mapping) → 닫힌 공간이라 자동 저장 → 저장한 지도를 불러와 위치 추정(localization) 으로
    CHECK((catalog.modes == std::vector<std::string>{"mapping", "localization"}));
    CHECK_EQ(std::size_t{1}, catalog.saved.size());
    CHECK_EQ(std::size_t{1}, catalog.loaded.size());
    if (!catalog.saved.empty() && !catalog.loaded.empty()) CHECK_EQ(catalog.saved[0], catalog.loaded[0]);  // 방금 저장한 바로 그 지도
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

// 탐사는 SLAM 을 새로 시작하니 옛 물체 마커를 먼저 전부 지운다 (사람이 만든 마커는 그대로)
SRF_TEST(coordinator_explore_clears_old_object_markers_first) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 5);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  srf::msgs::MapMarkers before;
  srf::msgs::MapMarker old;  // 이전 지도에서 본 물체 (이름만 맞으면 추적하지 않아도 owner 로 지워진다 → 추적도 시킨다)
  old.name = "seen_can_99";
  old.kind = "dynamic";
  old.owner = "object_marker";
  old.pose.position = {7.0, 7.0, 0.05};
  old.pose.orientation.w = 1.0;
  before.markers.push_back(old);
  srf::msgs::MapMarker human;
  human.name = "my_spot";
  human.kind = "waypoint";
  human.pose.position = {1.0, 1.0, 0.0};
  human.pose.orientation.w = 1.0;
  before.markers.push_back(human);
  markers.upsert(before);
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.3}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));  // ObjectMarkers 가 지도의 옛 마커를 이어받는다
  const srf::Json status = run_prompt(context, "주변을 둘러보며 환경을 조사해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK(srf::nodes::find_marker(markers.markers(), "seen_can_99") == nullptr);  // 옛 물체 마커는 지워졌다
  CHECK(srf::nodes::find_marker(markers.markers(), "my_spot") != nullptr);       // 사람이 만든 것은 그대로
}

SRF_TEST(coordinator_explore_removes_marker_when_object_is_gone) {
  srf::Context context;
  srf::Node world(context, "world");
  srf::msgs::TFMessage tf;  // 카메라가 (2,1,0.05) 를 1 m 앞에서 정면으로 본다 (축은 map 과 같게)
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "camera_color_optical_frame";
  t.transform.translation = {2.0, 1.0, -0.95};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  world.publish("tf_static", tf, srf::QOS_LATCHED);
  FakeBuzzer buzzer(context);
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 60);  // 6초
  FakeVlmVanish vlm(context, 4);       // 처음 4번만 보인다
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.3}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const srf::Json status = run_prompt(context, "주변을 둘러보며 환경을 조사해");
  CHECK_EQ(std::string("done"), status["stage"].as_string());
  CHECK(vlm.calls.load() >= 8);  // 4번 보고 3번 이상 "없다"
  CHECK(srf::nodes::find_marker(markers.markers(), "seen_can_1") == nullptr);  // 찍었다가 지웠다
}

// 화각 콘 동기화: camera/fov 가 있으면 콘 안의 마커는 이번 관찰에 없을 때 바로 지우고, 콘 밖은 건드리지 않는다
SRF_TEST(object_marker_syncs_markers_inside_the_view_cone) {
  srf::Context context;
  srf::Node world(context, "world");
  srf::msgs::TFMessage tf;  // 카메라가 (2,1,0.05) 를 1 m 앞에서 본다 (광학 z = map z)
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "camera_color_optical_frame";
  t.transform.translation = {2.0, 1.0, -0.95};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  world.publish("tf_static", tf, srf::QOS_LATCHED);
  world.publish<srf::msgs::String>(
      "camera/fov",
      srf::msgs::String{R"({"cameras":[{"name":"RealSense","frame":"camera_color_optical_frame","hfov_deg":69,"vfov_deg":42,"range_m":1.6}]})"},
      srf::QOS_LATCHED);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto see = [&](const std::vector<std::string>& spots) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = world.now();
    seen["objects"] = srf::Json::array();
    for (const auto& xyz : spots) seen["objects"].push(J(R"({"category":"can","label":"cola","map_xyz":[)" + xyz + "]}"));
    observe(context, seen);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  };
  see({"2.0,1.0,0.05", "3.0,2.0,-1.95"});  // 하나는 콘 안, 하나는 카메라 뒤 (콘 밖). x,y 가 다르면 한 마커로 합쳐지지 않는다
  CHECK_EQ(std::size_t{2}, markers.markers().markers.size());
  see({});  // 이번에 아무것도 안 보인다: 콘 안의 것만 바로 지워진다
  CHECK_EQ(std::size_t{1}, markers.markers().markers.size());
}

// 같은 자리를 VLM 이 캔·기타·불명으로 오가며 말해도 마커는 하나, 종류는 많이 본 쪽
SRF_TEST(object_marker_merges_same_spot_across_categories) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  srf::Node vlm(context, "vlm");
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const char* categories[] = {"can", "can", "other", "can", "unknown", "can"};
  for (int i = 0; i < 6; ++i) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = vlm.now();
    seen["objects"] = srf::Json::array();
    seen["objects"].push(J(std::string(R"({"category":")") + categories[i] + R"(","label":"x","map_xyz":[)" + std::to_string(2.0 + 0.03 * (i % 2)) + R"(,1.0,0.03]})"));
    observe(context, seen);
    std::this_thread::sleep_for(std::chrono::milliseconds(120));
  }
  const auto all = markers.markers();
  CHECK_EQ(std::size_t{1}, all.markers.size());
  if (!all.markers.empty()) {
    CHECK_EQ(std::string("can"), srf::nodes::marker_property(all.markers[0].properties, "category").value_or(""));
    CHECK(srf::nodes::marker_property_number(all.markers[0].properties, "seen").value_or(0) >= 5);
  }
}

// 바구니: 이름 마커 + 접근 자세, 자리가 바뀌면 따라가고, 지도에 원래 있던 같은 이름 마커는 건드리지 않는다
SRF_TEST(object_marker_tracks_moved_bin_and_leaves_foreign_marker) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  srf::Node vlm(context, "vlm");
  srf::msgs::MapMarkers own;
  own.header = srf::msgs::Header{vlm.now(), "map"};
  srf::msgs::MapMarker mat;  // 사람이 만든 바구니 (owner 없음)
  mat.name = "bin_pet";
  mat.kind = "drop";
  mat.frame_id = "map";
  mat.pose.position = {9.0, 9.0, 0.0};
  own.markers.push_back(mat);
  markers.upsert(own);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const auto see = [&](double x, double y) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = vlm.now();
    seen["objects"] = srf::Json::array();
    seen["fixtures"] = srf::Json::array();
    seen["fixtures"].push(J(R"({"name":"bin_can","map_xyz":[)" + std::to_string(x) + "," + std::to_string(y) + R"(,0.1],"robot_xy":[0,0]})"));
    seen["fixtures"].push(J(R"({"name":"bin_pet","map_xyz":[1,1,0],"robot_xy":[0,0]})"));
    observe(context, seen);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
  };
  see(2.0, 0.0);
  auto all = markers.markers();
  const auto* bin = srf::nodes::find_marker(all, "bin_can");
  const auto* approach = srf::nodes::find_marker(all, "bin_can_approach");
  CHECK(bin != nullptr && approach != nullptr);
  if (bin != nullptr && approach != nullptr) {
    CHECK_EQ(std::string("drop"), bin->kind);
    CHECK_NEAR(2.0, bin->pose.position.x, 1e-6);
    CHECK_NEAR(1.58, approach->pose.position.x, 1e-6);  // 로봇(원점) 쪽으로 0.42 m
  }
  const auto* foreign = srf::nodes::find_marker(all, "bin_pet");
  if (foreign != nullptr) CHECK_NEAR(9.0, foreign->pose.position.x, 1e-9);
  see(2.0, 3.0);  // 0.3 m 넘게 옮겨졌다
  all = markers.markers();
  bin = srf::nodes::find_marker(all, "bin_can");
  CHECK(bin != nullptr);
  if (bin != nullptr) CHECK_NEAR(3.0, bin->pose.position.y, 1e-6);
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
    const srf::Json list = J(m.data);  // [job, …] (실행 중 + 최근 끝난 것)
    if (!list.as_array().empty()) job = list.as_array().back();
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
  for (int i = 0; i < 40 && !explorer.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(25));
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

// prompt/history → [Work, …] (요청 순서)
srf::Json history_of(srf::Context& context) {
  return J(context.services().call<srf::msgs::String, srf::msgs::String>("prompt/history", srf::msgs::String{}).data);
}

// history 의 index 번째 job 이 state 가 될 때까지 (최대 seconds)
bool history_state(srf::Context& context, std::size_t index, const std::string& state, double seconds = 4.0) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < deadline) {
    const srf::Json history = history_of(context);
    const auto& works = history.as_array();
    if (works.size() > index && works[index]["state"].as_string() == state) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  return false;
}

SRF_TEST(coordinator_runs_unrelated_jobs_in_parallel_and_cancels_one_by_goal_id) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);
  FakeVlmDetect vlm(context);
  FakeBuzzer buzzer(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  const srf::Json first = J(context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"}).data);
  const std::string explore_goal = first["goal_id"].as_string();
  CHECK(!explore_goal.empty());
  CHECK(history_state(context, 0, "running"));  // 탐사 (바퀴·팔·지도) 가 도는 중에

  // 노래(부저)는 자원이 안 겹친다 → 탐사를 멈추지 않고 같이 한다
  llm.set(R"([{"task":"buzzer","melody":"beep"}])");
  CHECK_EQ(std::string("done"), run_prompt(context, "삐 해")["stage"].as_string());
  CHECK(buzzer.played("beep"));
  CHECK(!explorer.cancelled.load());
  {
    const srf::Json history = history_of(context);  // [Work, Work] — 요청한 순서
    const auto& works = history.as_array();
    CHECK_EQ(std::size_t{2}, works.size());
    if (works.size() == 2) {
      CHECK_EQ(std::string("탐사해"), works[0]["name"].as_string());
      CHECK_EQ(std::string("running"), works[0]["state"].as_string());  // 첫째는 아직 하는 중
      CHECK_EQ(std::string("삐 해"), works[1]["name"].as_string());
      CHECK_EQ(std::string("done"), works[1]["state"].as_string());
    }
  }

  // goal_id 로 그 작업 하나만 취소한다. 끝난 것은 취소할 수 없다.
  CHECK(J(context.services().call<srf::msgs::String, srf::msgs::String>("prompt/cancel_goal", srf::msgs::String{explore_goal}).data)["accepted"].as_bool());
  for (int i = 0; i < 60 && !explorer.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(explorer.cancelled.load());
  CHECK(history_state(context, 0, "cancelled"));
  CHECK(history_state(context, 1, "done"));  // 다른 작업은 그대로
  CHECK(!J(context.services().call<srf::msgs::String, srf::msgs::String>("prompt/cancel_goal", srf::msgs::String{explore_goal}).data)["accepted"].as_bool());
}

SRF_TEST(coordinator_job_that_needs_the_same_resources_preempts_the_running_one) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"});
  CHECK(history_state(context, 0, "running"));
  // 또 탐사 = 같은 바퀴·팔 → 하던 것을 멈추고 새것을 한다 (예전의 선점과 같다)
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"다시 탐사해"});
  CHECK(history_state(context, 0, "cancelled"));
  for (int i = 0; i < 60 && !explorer.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));  // 취소는 다른 스레드에서 도착한다
  CHECK(explorer.cancelled.load());
  CHECK(history_state(context, 1, "running"));
  // 전부 취소
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  CHECK(history_state(context, 1, "cancelled"));
}

SRF_TEST(coordinator_runs_independent_tasks_of_one_sentence_together_when_enabled) {
  srf::Context context;
  FakeLlm llm(context, R"([{"task":"explore"},{"task":"buzzer","melody":"beep"}])");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 6);
  FakeVlmDetect vlm(context);
  FakeBuzzer buzzer(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}, {"parallel_tasks", true}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  CHECK_EQ(std::string("done"), run_prompt(context, "탐사하며 노래해")["stage"].as_string());
  CHECK(buzzer.played("beep"));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const srf::Json history = history_of(context);
  const auto& works = history.as_array();
  CHECK_EQ(std::size_t{1}, works.size());
  if (works.size() == 1) {
    // job → 계획 → work 가 배열 = 같이 한 task 둘
    const srf::Json& plan = works[0]["work"];
    CHECK_EQ(std::string("plan"), plan["type"].as_string());
    CHECK(plan["work"].is_array());
    CHECK_EQ(std::size_t{2}, plan["work"].as_array().size());
    if (plan["work"].as_array().size() == 2) {
      CHECK_EQ(std::string("task"), plan["work"].as_array().at(0)["type"].as_string());
      CHECK_EQ(std::string("buzzer melody=beep"), plan["work"].as_array().at(1)["name"].as_string());
    }
  }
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

// 회수통 접근 자세는 지도에 적지 않고 통 위치에서 계산한다: 통 정면 (-x) 에서 로봇 앞끝이 통 앞면과 5 cm, 통을 바라본다
SRF_TEST(coordinator_derives_bin_approach_from_bin_marker) {
  srf::msgs::MapMarker bin;
  bin.name = "bin_can";
  bin.kind = "drop";
  bin.pose.position = {2.2, 0.5, 0.1};
  bin.pose.orientation = srf::tfmath::from_yaw(0.0);
  bin.scale = {0.1888, 0.221, 0.1};
  const auto approach = srf_recycling_ws::Coordinator::derive_approach(bin);
  CHECK_EQ(std::string("bin_can_approach"), approach.name);
  // 2.2 − (0.0944 + 0.0031 + 0.05 + 0.14) = 1.9125
  CHECK(std::abs(approach.pose.position.x - 1.9125) < 1e-6);
  CHECK(std::abs(approach.pose.position.y - 0.5) < 1e-9);
  CHECK(std::abs(srf::tfmath::yaw_of(approach.pose.orientation)) < 1e-9);  // 통 안쪽을 본다
  CHECK(!approach.persistent);                                              // 파일에는 안 쓴다
  bin.pose.orientation = srf::tfmath::from_yaw(3.14159265358979 / 2);        // 통이 +y 를 보면 입구는 -y 쪽
  const auto rotated = srf_recycling_ws::Coordinator::derive_approach(bin);
  CHECK(std::abs(rotated.pose.position.x - 2.2) < 1e-6 && rotated.pose.position.y < 0.5 - 0.28);
}

// 한 장면에서 검출된 서로 다른 물체는 가까이 있어도 (merge 반경 안) 각각 마커다. 다음 장면에서 같은 자리를 다시 보면 그 마커로 합쳐진다.
SRF_TEST(object_marker_nearby_detections_in_one_frame_stay_separate) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto scene = [](double stamp) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = stamp;
    seen["objects"] = srf::Json::array();
    for (const auto& [category, x] : {std::pair<const char*, double>{"can", 1.00}, {"pet", 1.08}, {"paper", 1.16}}) {  // 8 cm 간격
      srf::Json o = srf::Json::object();
      o["category"] = category;
      o["label"] = category;
      o["map_xyz"].push(x);
      o["map_xyz"].push(0.5);
      o["map_xyz"].push(0.06);
      seen["objects"].push(o);
    }
    return seen;
  };
  observe(context, scene(0.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(std::size_t{3}, markers.markers().markers.size());
  observe(context, scene(0.0));  // 같은 자리를 다시 봐도 늘지 않는다
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(std::size_t{3}, markers.markers().markers.size());
}

// 같은 종류의 트랙이 우선이다: 캔 트랙 옆 (8 cm) 에서 종이가 검출돼도 캔 트랙을 가로채지 않고, 종이는 따로 트랙이 된다
SRF_TEST(object_marker_prefers_same_kind_track) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto one = [](const char* category, double x) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = 0.0;
    seen["objects"] = srf::Json::array();
    srf::Json o = srf::Json::object();
    o["category"] = category;
    o["label"] = category;
    o["map_xyz"].push(x);
    o["map_xyz"].push(0.5);
    o["map_xyz"].push(0.06);
    seen["objects"].push(o);
    return seen;
  };
  observe(context, one("can", 1.00));
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  observe(context, one("paper", 1.08));  // 다른 종류가 8 cm 옆: 합치지 않는다
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK_EQ(std::size_t{2}, markers.markers().markers.size());
  observe(context, one("can", 1.01));  // 같은 종류가 다시 보이면 그 트랙으로
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  CHECK_EQ(std::size_t{2}, markers.markers().markers.size());
  const auto all = markers.markers();
  const auto* can = srf::nodes::find_marker(all, "seen_can_1");
  CHECK(can != nullptr && srf::nodes::marker_property_number(can->properties, "seen").value_or(0) >= 2);
}

// 지도에 bin_can_approach 가 없으면 bin_can (drop) 마커에서 계산한 접근 자세로 간다 — bin_can 으로 불러도 통 한가운데로 가지 않는다
SRF_TEST(coordinator_go_to_bin_uses_derived_approach_when_map_has_none) {
  for (const char* place : {"bin_can", "bin_can_approach"}) {
    srf::Context context;
    srf::Node map(context, "map_marker");
    FakeNav nav(context);
    FakeBuzzer buzzer(context);
    srf::msgs::MapMarkers m;
    m.header.frame_id = "map";
    srf::msgs::MapMarker bin;
    bin.name = "bin_can";
    bin.kind = "drop";
    bin.pose.position = {2.2, 0.5, 0.1};
    bin.pose.orientation.w = 1.0;
    bin.scale = {0.1888, 0.221, 0.1};
    m.markers.push_back(bin);
    map.publish<srf::msgs::MapMarkers>("map_markers", m, srf::QOS_LATCHED);
    FakeLlm llm(context, std::string(R"([{"task":"go_to","place":")") + place + R"("}])");
    srf_recycling_ws::Coordinator coordinator(context);
    srf_recycling_ws::PromptInput prompt(context);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const srf::Json status = run_prompt(context, "캔 수거함으로 가");
    CHECK_EQ(std::string("done"), status["stage"].as_string());
    std::lock_guard<std::mutex> lock(nav.mutex);
    CHECK_EQ(std::size_t{1}, nav.xs.size());
    if (!nav.xs.empty()) CHECK(std::abs(nav.xs[0] - 1.9125) < 1e-3);  // 통 중심 2.2 가 아니라 앞면에서 로봇 앞끝 5 cm
  }
}

// 검출기 v11 은 회수통·AprilTag 도 본다: 지도에 고정 마커가 있으니 움직이는 물체 마커 (seen_*) 는 만들지 않는다
SRF_TEST(object_marker_ignores_bin_and_tag_detections) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::ObjectMarkers object_markers(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  srf::Json seen = srf::Json::object();
  seen["stamp"] = 0.0;
  seen["objects"] = srf::Json::array();
  for (const char* category : {"bin", "tag", "can"}) {
    srf::Json o = srf::Json::object();
    o["category"] = category;
    o["label"] = category;
    o["map_xyz"].push(1.0);
    o["map_xyz"].push(0.5);
    o["map_xyz"].push(0.06);
    seen["objects"].push(o);
  }
  observe(context, seen);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK_EQ(std::size_t{1}, markers.markers().markers.size());  // 캔 하나만
  CHECK(srf::nodes::find_marker(markers.markers(), "seen_can_1") != nullptr);
}
