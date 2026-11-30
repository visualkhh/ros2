// coordinator 흐름 시험: prompt_input → coordinator → llm / vlm / vla / Nav.
// 대역은 진짜 노드와 1:1 (같은 노드 이름·서비스·액션 이름, 각자 따로 교체 가능).
#include <algorithm>
#include <atomic>
#include <cstdio>
#include <chrono>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "nodes/ai_context/ai_context_node.hpp"
#include "nodes/coordinator/coordinator.hpp"
#include "nodes/llm/llm.hpp"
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

// llm 노드 대역: llm/parse (action) 가 정해진 plan 을 돌려준다
struct FakeLlm : srf::Node {
  std::mutex mutex;
  std::string plan;
  std::unique_ptr<StringServer> server;
  explicit FakeLlm(srf::Context& c, std::string p) : Node(c, "llm"), plan(std::move(p)) {
    server = std::make_unique<StringServer>(c, "llm/parse", [this](auto& handle) {
      handle.publish_feedback(srf::msgs::String{R"({"stage":"thinking"})"});
      std::lock_guard<std::mutex> lock(mutex);
      return srf::msgs::String{"{\"ok\":true,\"source\":\"llm\",\"model\":\"fake\",\"plan\":" + plan + "}"};
    });
  }
  void set(std::string p) {
    std::lock_guard<std::mutex> lock(mutex);
    plan = std::move(p);
  }
};

// vlm 노드 대역: vlm/select (action) 가 준비된 답을 차례로 돌려준다
struct FakeVlm : srf::Node {
  std::mutex mutex;
  std::deque<std::string> answers;
  std::unique_ptr<StringServer> server;
  std::unique_ptr<StringServer> query;
  std::string query_answer = "yes";
  std::string pick_answer = "yes";
  std::string place_answer = "yes";
  explicit FakeVlm(srf::Context& c, std::deque<std::string> a) : Node(c, "vlm"), answers(std::move(a)) {
    server = std::make_unique<StringServer>(c, "vlm/select", [this](auto&) {
      std::lock_guard<std::mutex> lock(mutex);
      std::string answer = answers.empty() ? R"({"decision":"hold","reason":"absent"})" : answers.front();
      if (!answers.empty()) answers.pop_front();
      return srf::msgs::String{answer};
    });
    query = std::make_unique<StringServer>(c, "vlm/query", [this](auto& handle) {
      std::lock_guard<std::mutex> lock(mutex);
      const std::string question = handle.goal().data;
      if (question.find("holding") != std::string::npos) return srf::msgs::String{pick_answer};
      if (question.find("inside") != std::string::npos) return srf::msgs::String{place_answer};
      return srf::msgs::String{query_answer};
    });
  }
};

// vla 노드 대역: vla/execute goal 을 기록하고 성공
struct FakeVla : srf::Node {
  std::mutex mutex;
  std::vector<std::string> goals;
  int fail_next = 0;
  std::unique_ptr<StringServer> server;
  explicit FakeVla(srf::Context& c) : Node(c, "vla") {
    server = std::make_unique<StringServer>(c, "vla/execute", [this](auto& handle) {
      bool fail = false;
      {
        std::lock_guard<std::mutex> lock(mutex);
        goals.push_back(handle.goal().data);
        if (fail_next > 0) {
          --fail_next;
          fail = true;
        }
      }
      handle.publish_feedback(srf::msgs::String{R"({"step":0})"});
      return srf::msgs::String{fail ? R"({"ok":false,"error":"injected"})" : R"({"ok":true})"};
    });
  }
};

// bt_navigator 대역: navigate_to_pose 를 기록하고 성공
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

srf::msgs::MapMarkers markers() {
  srf::msgs::MapMarkers m;
  m.header.frame_id = "map";
  for (const auto& [name, x] : std::vector<std::pair<std::string, double>>{
           {"work_mat_approach", 1.0}, {"bin_can_approach", 2.0}, {"bin_pet_approach", 3.0}}) {
    srf::msgs::MapMarker marker;
    marker.name = name;
    marker.kind = "waypoint";
    marker.pose.position.x = x;
    marker.pose.orientation.w = 1.0;
    m.markers.push_back(marker);
  }
  return m;
}

// prompt/status 에서 끝(done/error/hold) 이 올 때까지
std::string run_prompt(srf::Context& context, const std::string& text) {
  static std::atomic<int> calls{0};
  srf::Node client(context, "test_client_" + std::to_string(calls++));
  std::mutex mutex;
  std::string final_status;
  auto sub = client.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    if (m.data.find("\"stage\":\"done\"") != std::string::npos || m.data.find("\"stage\":\"error\"") != std::string::npos ||
        m.data.find("\"stage\":\"hold\"") != std::string::npos ||
        m.data.find("\"stage\":\"unverified\"") != std::string::npos) {
      std::lock_guard<std::mutex> lock(mutex);
      final_status = m.data;
    }
  });
  const auto accepted = context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{text});
  CHECK((accepted.data.find("\"accepted\":true") != std::string::npos));
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (std::chrono::steady_clock::now() < deadline) {
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!final_status.empty()) return final_status;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return {};
}

}  // namespace

SRF_TEST(coordinator_sort_until_absent) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers(), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can"})");
  FakeVlm vlm(context, {R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})",
                        R"({"decision":"select","reason":"ok","target":{"category":"can","label":"tuna","bbox":[1,2,3,4]},"target_xyz":[0.25,0.05,0.02]})",
                        R"({"decision":"hold","reason":"absent"})"});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const std::string status = run_prompt(context, "캔 넣어");
  CHECK((status.find("\"stage\":\"done\"") != std::string::npos));
  const auto result = srf::Json::parse(status).value_or(srf::Json());
  CHECK_NEAR(2.0, result["placed"]["can"].as_double(), 1e-9);
  CHECK_EQ(std::string("absent"), result["finished"].as_string());
  // 순서: 매트 → 집기 → 바구니 → 넣기 (×2) → 매트 (없음)
  CHECK_EQ(std::size_t{4}, vla.goals.size());
  const auto pick = srf::Json::parse(vla.goals[0]).value_or(srf::Json());
  const auto place = srf::Json::parse(vla.goals[1]).value_or(srf::Json());
  CHECK_EQ(std::string("pick"), pick["kind"].as_string());
  CHECK_NEAR(0.2, pick["target_xyz"].as_array().at(0).as_double(), 1e-9);
  CHECK_NEAR(0.03, pick["target_xyz"].as_array().at(2).as_double(), 1e-9);
  CHECK_EQ(std::string("place"), place["kind"].as_string());
  CHECK_EQ(std::string("bin_can"), place["bin"].as_string());
  const std::vector<double> expected{1.0, 2.0, 1.0, 2.0, 1.0};
  CHECK((nav.xs == expected));
}

SRF_TEST(coordinator_hold_blocks_vla) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers(), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"pet"})");
  FakeVlm vlm(context, {R"({"decision":"hold","reason":"ambiguous","answer":"..."})"});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const std::string status = run_prompt(context, "페트병 치워");
  CHECK((status.find("\"stage\":\"hold\"") != std::string::npos));
  CHECK((status.find("\"reason\":\"ambiguous\"") != std::string::npos));
  CHECK(vla.goals.empty());  // 보류면 뒤 동작(집기)을 하지 않는다
}

namespace {

// map_catalog 대역: set_slam_mode·save_map 을 기록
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

// explore(FrontierExplorer) 대역: ticks × 0.1초 돌다가 끝 (프론티어가 없어짐 = 닫힌 공간)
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

// vlm 대역: vlm/detect 가 캔(조금씩 다른 위치로 여러 번)과 페트를 본다
struct FakeVlmDetect : srf::Node {
  std::atomic<int> calls{0};
  std::unique_ptr<StringServer> server;
  explicit FakeVlmDetect(srf::Context& c) : Node(c, "vlm") {
    server = std::make_unique<StringServer>(c, "vlm/detect", [this](auto&) {
      const int n = calls++;
      const double jitter = 0.05 * (n % 3);
      srf::Json out = srf::Json::object();
      srf::Json can = srf::Json::object();
      can["category"] = "can";
      can["label"] = "cola";
      can["map_xyz"].push(2.0 + jitter);
      can["map_xyz"].push(1.0);
      can["map_xyz"].push(0.05);
      out["objects"].push(can);
      if (n > 0) {
        srf::Json pet = srf::Json::object();
        pet["category"] = "pet";
        pet["label"] = "water";
        pet["map_xyz"].push(4.0);
        pet["map_xyz"].push(3.0);
        pet["map_xyz"].push(0.1);
        out["objects"].push(pet);
      }
      return srf::msgs::String{out.dump()};
    });
  }
};

}  // namespace

namespace {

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
};

}  // namespace

SRF_TEST(coordinator_explore_maps_and_marks_what_vlm_sees) {
  srf::Context context;
  FakeBuzzer buzzer(context);
  FakeLlm llm(context, R"({"intent":"explore"})");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");  // 진짜 지도 마커 노드
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.3}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));

  const std::string status = run_prompt(context, "주변을 둘러보며 환경을 조사해");
  const auto result = srf::Json::parse(status).value_or(srf::Json());
  CHECK_EQ(std::string("done"), result["stage"].as_string());
  CHECK_EQ(std::string("complete"), result["explore"]["reason"].as_string());
  {
    std::lock_guard<std::mutex> lock(catalog.mutex);
    CHECK((catalog.modes == std::vector<std::string>{"mapping"}));  // SLAM 지도 만들기로
  }
  // 캔은 여러 번 봤어도 마커 하나 (가까운 같은 종류는 합친다), 페트는 따로
  const auto all = markers.markers();
  CHECK_EQ(std::size_t{2}, all.markers.size());
  const auto* can = srf::nodes::find_marker(all, "seen_can_1");
  const auto* pet = srf::nodes::find_marker(all, "seen_pet_2");
  CHECK(can != nullptr);
  CHECK(pet != nullptr);
  if (can != nullptr) {
    CHECK(srf::nodes::marker_property_number(can->properties, "seen").value_or(0) >= 2);
    CHECK_NEAR(1.0, can->pose.position.y, 1e-9);
    CHECK(can->pose.position.x > 1.99 && can->pose.position.x < 2.11);  // 본 위치들의 평균
    CHECK_EQ(std::string("observed"), can->kind);
  }
  CHECK(vlm.calls.load() >= 2);
  {
    std::lock_guard<std::mutex> lock(catalog.mutex);
    CHECK_EQ(std::size_t{1}, catalog.saved.size());  // 닫힌 공간(complete) → 자동 저장
  }
  CHECK(!result["saved"].as_string().empty());
  std::lock_guard<std::mutex> lock(buzzer.mutex);
  CHECK((std::find(buzzer.melodies.begin(), buzzer.melodies.end(), "success") != buzzer.melodies.end()));  // 알림
}

namespace {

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

}  // namespace

SRF_TEST(coordinator_remember_place_then_go_to_with_plan_steps) {
  srf::Context context;
  srf::Node world(context, "world");
  publish_robot_at(world, 1.5, -2.0);
  FakeLlm llm(context, R"({"intent":"remember_place","name":"start"})");
  FakeNav nav(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::mutex mutex;
  srf::Json last_plan;
  srf::Node viewer(context, "viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("coordinator/plan", [&](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex);
    last_plan = srf::Json::parse(m.data).value_or(srf::Json());
  }, srf::QOS_LATCHED);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  // "지금 위치를 기억해" → 지금 TF 위치에 마커
  CHECK_EQ(std::string("done"), srf::Json::parse(run_prompt(context, "지금 위치를 start로 기억해")).value_or(srf::Json())["stage"].as_string());
  const auto remembered = markers.markers();  // 값으로 받아 둔다 (임시 객체 안을 가리키지 않게)
  const auto* start = srf::nodes::find_marker(remembered, "start");
  CHECK(start != nullptr);
  if (start != nullptr) {
    CHECK_NEAR(1.5, start->pose.position.x, 1e-9);
    CHECK_NEAR(-2.0, start->pose.position.y, 1e-9);
  }
  // "start 로 가" → 그 마커로 Nav
  publish_robot_at(world, 5.0, 5.0);
  llm.set(R"({"intent":"go_to","name":"start"})");
  std::this_thread::sleep_for(std::chrono::milliseconds(200));  // coordinator 가 map_markers 를 받게
  CHECK_EQ(std::string("done"), srf::Json::parse(run_prompt(context, "start 로 가")).value_or(srf::Json())["stage"].as_string());
  {
    std::lock_guard<std::mutex> lock(nav.mutex);
    CHECK_EQ(std::size_t{1}, nav.xs.size());
    if (!nav.xs.empty()) CHECK_NEAR(1.5, nav.xs.back(), 1e-9);
  }
  // 계획 목록: 단계 두 개가 다 끝남
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  std::lock_guard<std::mutex> lock(mutex);
  CHECK_EQ(std::string("go_to"), last_plan["intent"].as_string());
  CHECK_EQ(std::string("done"), last_plan["state"].as_string());
  CHECK_EQ(std::size_t{2}, last_plan["steps"].as_array().size());
  for (const auto& item : last_plan["steps"].as_array()) CHECK_EQ(std::string("done"), item["state"].as_string());
}

SRF_TEST(coordinator_new_command_preempts_running_task) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"explore"})");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);  // 10초 탐사
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));
  CHECK((context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"})
             .data.find("\"accepted\":true") != std::string::npos));
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  // 탐사 중 "지금까지 한 거 저장해" → 탐사를 멈추고 저장
  llm.set(R"({"intent":"save_map","name":"half"})");
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit",
                                                                       srf::msgs::String{"지금까지 한 거 저장해"});
  bool saved = false;
  for (int i = 0; i < 100 && !saved; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    std::lock_guard<std::mutex> lock(catalog.mutex);
    saved = !catalog.saved.empty();  // 규칙 저장은 이름을 비우면 자동 이름
  }
  CHECK(saved);
  // 저장이 먼저 끝나고 탐사 취소 콜백이 조금 늦게 도착할 수 있다 → 취소도 잠깐 기다린다.
  bool cancelled = explorer.cancelled.load();
  for (int i = 0; i < 40 && !cancelled; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    cancelled = explorer.cancelled.load();
  }
  CHECK(cancelled);  // 하던 탐사는 취소됐다
}

SRF_TEST(llm_system_prompt_has_skills_places_and_graph) {
  srf::Context context;
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::AiContextNode ai_context(context, "scan", "camera/color/image_raw", "camera/depth/image_rect_raw");
  srf_recycling_ws::Coordinator coordinator(context);  // coordinator/skills 를 낸다
  srf_recycling_ws::Llm llm(context, "http://127.0.0.1:1", "gemma3:4b", 1.0, "camera/color/image_raw", false);
  srf::msgs::MapMarkers place;
  srf::msgs::MapMarker kitchen;
  kitchen.name = "kitchen";
  kitchen.kind = "place";
  kitchen.pose.position = {3.0, 4.0, 0.0};
  kitchen.pose.orientation.w = 1.0;
  place.markers.push_back(kitchen);
  markers.upsert(place);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  srf::Node tf_source(context, "tf_source");
  srf::msgs::TFMessage tf;
  srf::msgs::TransformStamped t;
  t.header = srf::msgs::Header{0.0, "map"};
  t.child_frame_id = "base_footprint";
  t.transform.translation = {2.5, 1.0, 0.0};
  t.transform.rotation.w = 1.0;
  tf.transforms.push_back(t);
  tf_source.publish("tf_static", tf, srf::QOS_LATCHED);
  // VLM 이 본 물체·지금 작업·지도도 같이 들어가야 한다
  tf_source.publish("vlm/objects",
                    srf::msgs::String{R"({"objects":[{"category":"can","label":"cola","bbox":[100,200,150,260],"base_xyz":[0.4,0.1,0.02],"map_xyz":[2.9,1.1,0.02]}]})"},
                    srf::QOS_LATCHED);
  tf_source.publish("coordinator/plan",
                    srf::msgs::String{R"({"text":"캔 넣어","intent":"sort","state":"running","steps":[{"name":"작업 매트로 이동","state":"running"}]})"},
                    srf::QOS_LATCHED);
  srf::msgs::OccupancyGrid grid;
  grid.info.resolution = 0.05;
  grid.info.width = 200;
  grid.info.height = 100;
  tf_source.publish("map", grid, srf::QOS_LATCHED);
  tf_source.publish("map_name", srf::msgs::String{"recycling_facility"}, srf::QOS_LATCHED);
  std::this_thread::sleep_for(std::chrono::milliseconds(600));  // ai_context 5Hz
  const std::string prompt = llm.system_prompt();
  for (const char* expected : {"remember_place", "go_to", "explore", "save_map", "sort", "kitchen (place) at [3.00, 4.00]",
                               "pose (map): x=2.50 y=1.00", "base_footprint<-map",
                               "can cola bbox [100, 200, 150, 260] base_link [0.40, 0.10, 0.02] map [2.90, 1.10, 0.02]",
                               "\"캔 넣어\" → sort · running", "[running] 작업 매트로 이동",
                               "name: recycling_facility", "10.0 x 5.0 m",
                               "actions:", "coordinator/task", "services:", "topics:", "nodes:"}) {
    if (prompt.find(expected) == std::string::npos) std::fprintf(stderr, "프롬프트에 없음: %s\n", expected);
    CHECK(prompt.find(expected) != std::string::npos);
  }
  const auto schema = llm.schema();
  bool has_go_to = false, has_unsupported = false;
  for (const auto& option : schema["anyOf"].as_array()) {
    const std::string name = option["properties"]["intent"]["enum"].as_array().front().as_string();
    has_go_to = has_go_to || name == "go_to";
    has_unsupported = has_unsupported || name == "unsupported";
    // intent 가 첫 키·첫 필수 → 모델이 무엇을 할지 먼저 고른다
    CHECK_EQ(std::string("intent"), option["properties"].as_object().front().first);
    CHECK_EQ(std::string("intent"), option["required"].as_array().front().as_string());
    if (name == "drive") CHECK_EQ(std::string("direction"), option["required"].as_array().back().as_string());
  }
  CHECK(has_go_to && has_unsupported);
  // LLM 서버가 없으면 규칙으로 넘어가지 않고 실패를 알린다
  CHECK(!srf::Json::parse(llm.parse("앞으로 가")).value_or(srf::Json())["ok"].as_bool(true));
}

SRF_TEST(coordinator_preview_shows_steps_without_running) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"explore"})");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto preview = srf::Json::parse(context.services()
                                            .call<srf::msgs::String, srf::msgs::String>(
                                                "prompt/preview", srf::msgs::String{"주변을 조사해"})
                                            .data)
                           .value_or(srf::Json());
  CHECK(preview["ok"].as_bool());
  CHECK_EQ(std::string("explore"), preview["plan"]["intent"].as_string());
  CHECK_EQ(std::size_t{4}, preview["steps"].as_array().size());
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  std::lock_guard<std::mutex> lock(catalog.mutex);
  CHECK(catalog.modes.empty());  // 실행하지 않았다 (SLAM 모드를 바꾸지 않음)
}

SRF_TEST(coordinator_rule_plan_overrides_llm_misroute) {
  srf::Context context;
  // LLM 은 일부러 전부 sort 로 오라우팅한다. 규칙이 먼저 잡아야 한다.
  FakeLlm llm(context, R"({"intent":"sort","target":"can"})");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto preview = [&context](const std::string& text) {
    return srf::Json::parse(context.services()
                                .call<srf::msgs::String, srf::msgs::String>(
                                    "prompt/preview", srf::msgs::String{text})
                                .data)
        .value_or(srf::Json());
  };
  const auto empty = preview("바구니 비워 달라고 해");
  CHECK_EQ(std::string("request_empty"), empty["plan"]["intent"].as_string());
  const auto save = preview("지금까지 한 거 저장해");
  CHECK_EQ(std::string("save_map"), save["plan"]["intent"].as_string());
  const auto dance = preview("춤춰");
  CHECK_EQ(std::string("dance"), dance["plan"]["intent"].as_string());

}

SRF_TEST(coordinator_cancel_stops_current_task_only) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"explore"})");
  FakeMapCatalog catalog(context);
  FakeExplorer explorer(context, 100);
  FakeVlmDetect vlm(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf_recycling_ws::Coordinator coordinator(context, {{"explore.observe_period", 0.2}});
  srf_recycling_ws::PromptInput prompt(context);
  std::atomic<bool> saw_cancelled{false}, saw_error{false};
  srf::Node viewer(context, "cancel_viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    const std::string stage = srf::Json::parse(m.data).value_or(srf::Json())["stage"].as_string();
    if (stage == "cancelled") saw_cancelled.store(true);
    if (stage == "error") saw_error.store(true);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"탐사해"});
  std::this_thread::sleep_for(std::chrono::milliseconds(600));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  for (int i = 0; i < 60 && !explorer.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(explorer.cancelled.load());
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(saw_cancelled.load() && !saw_error.load());  // 취소는 실패(error)가 아니다
  // 하던 작업이 없으면 취소할 것도 없다
  CHECK((!context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
}

SRF_TEST(coordinator_remember_start_position_keeps_one_start) {
  srf::Context context;
  srf::Node world(context, "world");
  publish_robot_at(world, 0.5, 0.7);
  FakeLlm llm(context, R"({"intent":"remember_place","role":"start"})");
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
  CHECK_EQ(std::string("done"),
           srf::Json::parse(run_prompt(context, "지금 위치를 초기 위치로 기억해")).value_or(srf::Json())["stage"].as_string());
  const auto all = markers.markers();
  const auto* start = srf::nodes::find_marker(all, "start");
  const auto* old = srf::nodes::find_marker(all, "robot_home");
  CHECK(start != nullptr && old != nullptr);
  if (start != nullptr && old != nullptr) {
    CHECK_EQ(std::string("start"), srf::nodes::marker_property(start->properties, "role").value_or(""));
    CHECK(!srf::nodes::marker_property(old->properties, "role").has_value());  // 출발 위치는 하나
    CHECK_NEAR(0.5, start->pose.position.x, 1e-9);
  }
}

SRF_TEST(coordinator_rejects_plan_missing_required_argument) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"drive","meters":20})");  // 뒤로? 앞으로? direction 이 없다
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto preview = srf::Json::parse(context.services()
                                            .call<srf::msgs::String, srf::msgs::String>(
                                                "prompt/preview", srf::msgs::String{"뒤로 20센티"})
                                            .data)
                           .value_or(srf::Json());
  CHECK_EQ(std::string("unsupported"), preview["plan"]["intent"].as_string());
  CHECK(preview["plan"]["reason"].as_string().find("direction") != std::string::npos);
}

SRF_TEST(coordinator_stop_during_drive_reports_cancelled) {
  srf::Context context;
  srf::Node world(context, "world");
  FakeLlm llm(context, R"({"intent":"drive","direction":"forward","meters":2})");
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::atomic<bool> saw_cancelled{false};
  srf::Node viewer(context, "drive_viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("prompt/status", [&](const srf::msgs::String& m) {
    if (srf::Json::parse(m.data).value_or(srf::Json())["stage"].as_string() == "cancelled") saw_cancelled.store(true);
  });
  // odom 이 있어야 주행을 시작한다 (움직이지 않는 로봇)
  auto odom_timer = world.create_timer(0.05, [&] {
    srf::msgs::Odometry odom;
    odom.pose.pose.orientation.w = 1.0;
    world.publish("odom", odom);
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"앞으로 2미터 가"});
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/stop", {}).success));
  for (int i = 0; i < 40 && !saw_cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(saw_cancelled.load());  // 주행은 끝 보고 없이 돌아오지만 화면에는 '취소됨'
}

namespace {

// nav_behavior 대역: 진짜와 같은 노드 하나에 action 두 개 (nav/hide, nav/approach)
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

}  // namespace

SRF_TEST(coordinator_hide_is_action_with_feedback_and_cancel) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"hide"})");
  FakeNavBehavior behavior(context, 5);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK_EQ(std::string("done"), srf::Json::parse(run_prompt(context, "숨어")).value_or(srf::Json())["stage"].as_string());
  CHECK(behavior.feedbacks.load() >= 3);  // 진행이 coordinator 까지 왔다
  // 오래 걸리는 접근을 취소 → nav_behavior goal 도 취소된다
  behavior.ticks = 100;
  llm.set(R"({"intent":"approach"})");
  (void)context.services().call<srf::msgs::String, srf::msgs::String>("prompt/submit", srf::msgs::String{"앞에 붙어"});
  std::this_thread::sleep_for(std::chrono::milliseconds(400));
  CHECK((context.services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("prompt/cancel", {}).success));
  for (int i = 0; i < 40 && !behavior.cancelled.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  CHECK(behavior.cancelled.load());
}

SRF_TEST(coordinator_rejects_unknown_place) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"go_to","name":"주방"})");  // 지도에 없는 장소 (LLM 이 지어냄)
  FakeNav nav(context);
  srf::nodes::MapMarker markers(context, "map_marker");
  srf::msgs::MapMarkers existing;
  srf::msgs::MapMarker dock;
  dock.name = "충전소";
  dock.kind = "place";
  dock.pose.orientation.w = 1.0;
  existing.markers.push_back(dock);
  markers.upsert(existing);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  const auto preview = srf::Json::parse(context.services()
                                            .call<srf::msgs::String, srf::msgs::String>(
                                                "prompt/preview", srf::msgs::String{"주방으로 가"})
                                            .data)
                           .value_or(srf::Json());
  CHECK_EQ(std::string("unsupported"), preview["plan"]["intent"].as_string());
  CHECK(preview["plan"]["reason"].as_string().find("충전소") != std::string::npos);  // 아는 장소를 알려 준다
  (void)run_prompt(context, "주방으로 가");
  std::lock_guard<std::mutex> lock(nav.mutex);
  CHECK(nav.xs.empty());  // 움직이지 않았다
}

SRF_TEST(coordinator_schedule_skills_register_list_and_run) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"schedule_add","name":"daily_sort","when":"0 9 * * *","task":"삐 소리 내"})");
  FakeBuzzer buzzer(context);
  srf::nodes::Scheduler scheduler(context, "scheduler", {{"tick_period", 0.0}});
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  // "매일 아침 9시에 삐 소리 내" → 스케줄 등록
  auto done = srf::Json::parse(run_prompt(context, "매일 아침 9시에 삐 소리 내")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK(done["answer"].as_string().find("daily_sort: 0 9 * * *") != std::string::npos);
  // "10분 뒤에 ..." → @in 10m 을 coordinator 가 @at 시각으로
  llm.set(R"({"intent":"schedule_add","name":"later","when":"@in 10m","task":"삐 소리 내"})");
  (void)run_prompt(context, "10분 뒤에 삐 소리 내");
  const auto jobs = scheduler.call("list", srf::Json::object())["jobs"].as_array();
  CHECK_EQ(std::size_t{2}, jobs.size());
  CHECK(jobs.size() == 2 && jobs[1]["cron"].as_string().rfind("@at 20", 0) == 0);
  // 목록을 말로
  llm.set(R"({"intent":"schedule_list"})");
  done = srf::Json::parse(run_prompt(context, "스케줄 뭐 있어?")).value_or(srf::Json());
  CHECK(done["answer"].as_string().find("later: @at") != std::string::npos);
  // 없는 이름은 실패로
  llm.set(R"({"intent":"schedule_remove","name":"nope"})");
  CHECK_EQ(std::string("error"), srf::Json::parse(run_prompt(context, "nope 지워")).value_or(srf::Json())["stage"].as_string());
  // 강제 실행: scheduler → coordinator/task (action) → 그 문장을 해석·실행 → 결과가 기록에
  llm.set(R"({"intent":"buzzer","melody":"beep"})");
  srf::Json run = srf::Json::object();
  run["name"] = "daily_sort";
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
  std::lock_guard<std::mutex> lock(buzzer.mutex);
  CHECK((std::find(buzzer.melodies.begin(), buzzer.melodies.end(), "beep") != buzzer.melodies.end()));
}

namespace {

// 분리수거 마커 + 호출 패널(접근 x=4) · 버튼 · 바구니(capacity) 마커
srf::msgs::MapMarkers markers_with_panel(int can_capacity) {
  auto m = markers();
  const auto add = [&](const std::string& name, const std::string& kind, double x, srf::msgs::KeyValue property) {
    srf::msgs::MapMarker marker;
    marker.name = name;
    marker.kind = kind;
    marker.pose.position.x = x;
    marker.pose.orientation.w = 1.0;
    if (!property.key.empty()) marker.properties.push_back(property);
    m.markers.push_back(marker);
  };
  add("call_panel_approach", "waypoint", 4.0, {});
  add("button_supply", "button", 4.3, {"action", "supply"});
  add("button_empty", "button", 4.3, {"action", "empty"});
  add("bin_can", "drop", 2.3, {"capacity", std::to_string(can_capacity)});
  return m;
}

}  // namespace

SRF_TEST(coordinator_sequence_runs_steps_in_order_and_stops_on_failure) {
  srf::Context context;
  FakeLlm llm(context, R"({"intent":"sequence","steps":[{"intent":"buzzer","melody":"beep"},{"intent":"buzzer","melody":"success"}]})");
  FakeBuzzer buzzer(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::atomic<int> step_done{0};
  srf::Node viewer(context, "sequence_viewer");
  auto sub = viewer.subscribe<srf::msgs::String>("coordinator/status", [&](const srf::msgs::String& m) {
    if (srf::Json::parse(m.data).value_or(srf::Json())["stage"].as_string() == "step_done") ++step_done;
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "삐 하고 성공음 내")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK_EQ(std::string("sequence"), done["tool"].as_string());
  CHECK_EQ(2, step_done.load());  // 단계 끝은 전체 끝이 아니다
  {
    std::lock_guard<std::mutex> lock(buzzer.mutex);
    CHECK((buzzer.melodies == std::vector<std::string>{"beep", "success"}));
  }
  // 첫 단계가 실패하면 다음 단계는 안 한다 (TF 가 없어 remember_place 실패)
  llm.set(R"({"intent":"sequence","steps":[{"intent":"remember_place","name":"x"},{"intent":"buzzer","melody":"alarm"}]})");
  CHECK_EQ(std::string("error"), srf::Json::parse(run_prompt(context, "기억하고 알람")).value_or(srf::Json())["stage"].as_string());
  std::lock_guard<std::mutex> lock(buzzer.mutex);
  CHECK((std::find(buzzer.melodies.begin(), buzzer.melodies.end(), "alarm") == buzzer.melodies.end()));
}

SRF_TEST(coordinator_request_supply_presses_call_button) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"request_supply"})");
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK_EQ(std::string("done"), srf::Json::parse(run_prompt(context, "작업 리필 요청해")).value_or(srf::Json())["stage"].as_string());
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{1}, vla.goals.size());
  const auto goal = srf::Json::parse(vla.goals.front()).value_or(srf::Json());
  CHECK_EQ(std::string("press"), goal["kind"].as_string());
  CHECK_EQ(std::string("button_supply"), goal["bin"].as_string());
  std::lock_guard<std::mutex> nav_lock(nav.mutex);
  CHECK((nav.xs == std::vector<double>{4.0}));  // 호출 패널 접근 자세로
}

SRF_TEST(coordinator_sort_requests_empty_when_bin_full) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(1), srf::QOS_LATCHED);  // 캔 바구니는 1개면 참
  FakeLlm llm(context, R"({"intent":"sort","target":"can","when_bin_full":"request_empty"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {can, can, can, R"({"decision":"hold","reason":"absent"})"});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "분리수거하다 통이 차면 치워 달라고 해")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK_NEAR(2.0, done["placed"]["can"].as_double(), 1e-9);
  std::vector<std::string> kinds;
  {
    std::lock_guard<std::mutex> lock(vla.mutex);
    for (const auto& g : vla.goals) {
      const auto j = srf::Json::parse(g).value_or(srf::Json());
      kinds.push_back(j["kind"].as_string() + (j["kind"].as_string() == "press" ? ":" + j["bin"].as_string() : ""));
    }
  }
  // 집기·넣기 → (꽉 참) 비우기 버튼 → 집기·넣기
  CHECK((kinds == std::vector<std::string>{"pick", "place", "press:button_empty", "pick", "place"}));
}

SRF_TEST(coordinator_sort_here_does_not_go_to_mat) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  FakeVlm vlm(context, {R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})"});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  std::lock_guard<std::mutex> lock(nav.mutex);
  CHECK((nav.xs == std::vector<double>{2.0}));  // 매트로 가지 않고 바로 캔 바구니로, 하나만
}

SRF_TEST(coordinator_sort_retries_vlm_absent_then_selects) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {R"({"decision":"hold","reason":"absent"})", can});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK_NEAR(1.0, done["placed"]["can"].as_double(), 1e-9);
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{2}, vla.goals.size());  // pick + place
}

SRF_TEST(coordinator_sort_retries_pick_then_verifies) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {can});
  FakeVla vla(context);
  vla.fail_next = 1;
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  CHECK_NEAR(1.0, done["placed"]["can"].as_double(), 1e-9);
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{3}, vla.goals.size());  // pick 실패 1 + pick 성공 1 + place 1
}

SRF_TEST(coordinator_sort_repicks_with_fresh_target_after_failure) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  const std::string first = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  const std::string second = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[5,6,7,8]},"target_xyz":[0.4,0.1,0.03]})";
  FakeVlm vlm(context, {first, second});
  FakeVla vla(context);
  vla.fail_next = 1;
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("done"), done["stage"].as_string());
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{3}, vla.goals.size());
  CHECK(vla.goals[1].find("0.4") != std::string::npos);  // 두 번째 pick 은 새 관측 위치
}

SRF_TEST(coordinator_sort_pick_verification_retries_then_errors) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {can, can, can});
  vlm.pick_answer = "no";
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("error"), done["stage"].as_string());  // 손에 없으면 성공 아님
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{3}, vla.goals.size());
}

SRF_TEST(coordinator_sort_unverified_when_camera_says_no) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(5), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can","where":"here"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {can});
  vlm.place_answer = "no";
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "앞에 있는 캔을 주워 분리수거해")).value_or(srf::Json());
  CHECK_EQ(std::string("unverified"), done["stage"].as_string());
  CHECK(!done["placed"].contains("can"));  // 확인 못 했으면 성공으로 세지 않는다
}

SRF_TEST(coordinator_sort_holds_when_bin_full_by_default) {
  srf::Context context;
  srf::Node map(context, "map_marker");
  map.publish<srf::msgs::MapMarkers>("map_markers", markers_with_panel(1), srf::QOS_LATCHED);
  FakeLlm llm(context, R"({"intent":"sort","target":"can"})");
  const std::string can = R"({"decision":"select","reason":"ok","target":{"category":"can","label":"cola","bbox":[1,2,3,4]},"target_xyz":[0.2,0.0,0.03]})";
  FakeVlm vlm(context, {can, can});
  FakeVla vla(context);
  FakeNav nav(context);
  srf_recycling_ws::Coordinator coordinator(context);
  srf_recycling_ws::PromptInput prompt(context);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto done = srf::Json::parse(run_prompt(context, "캔 넣어")).value_or(srf::Json());
  CHECK_EQ(std::string("hold"), done["stage"].as_string());
  CHECK_EQ(std::string("bin_full"), done["reason"].as_string());
  std::lock_guard<std::mutex> lock(vla.mutex);
  CHECK_EQ(std::size_t{2}, vla.goals.size());  // 한 개 넣고 멈춤 (버튼 안 누름)
}
