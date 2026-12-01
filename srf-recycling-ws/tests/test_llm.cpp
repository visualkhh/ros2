// llm 노드의 순수 부분: Ollama 응답 읽기 · task 목록 결과 · 출력 스키마 · 프롬프트
#include <cstdio>
#include <cstdlib>
#include <string>

#include "nodes/ai/vocabulary.hpp"
#include "srf/context.hpp"

#include "nodes/llm/llm.hpp"
#include "nodes/llm/llm_client.hpp"
#include "test_framework.hpp"

namespace {

constexpr const char* kOllamaResponse =
    R"({"model":"gemma3:4b","message":{"role":"assistant","content":"{\"tasks\":[{\"task\":\"sort\",\"target\":\"can\"}]}"},"done":true})";

}  // namespace

SRF_TEST(llm_reads_ollama_content_and_model) {
  const auto reply = srf_recycling_ws::ollama_reply(kOllamaResponse);
  CHECK(reply.has_value());
  CHECK_EQ(std::string("gemma3:4b"), reply->model);
  CHECK_EQ(std::string(R"({"tasks":[{"task":"sort","target":"can"}]})"), reply->content);
}

SRF_TEST(llm_plan_result_reads_task_list) {
  const auto ok = srf_recycling_ws::plan_result(R"({"tasks":[{"task":"sort","target":"can"},{"task":"press","button":"supply"}]})");
  CHECK(ok["ok"].as_bool());
  CHECK_EQ(std::size_t{2}, ok["tasks"].as_array().size());
  CHECK_EQ(std::string("press"), ok["tasks"].as_array()[1]["task"].as_string());
  CHECK(!srf_recycling_ws::plan_result(R"({"tasks":[]})")["ok"].as_bool());
  CHECK(!srf_recycling_ws::plan_result("모르겠어요")["ok"].as_bool());
}

SRF_TEST(llm_schema_has_one_object_per_task_with_name_first) {
  const srf::Json schema = srf_recycling_ws::plan_schema();
  const auto& any = schema["properties"]["tasks"]["items"]["anyOf"].as_array();
  CHECK(any.size() > 10);
  bool sort_found = false;
  for (const auto& object : any) {
    CHECK_EQ(std::string("task"), object["properties"].as_object().front().first);
    if (object["properties"]["task"]["enum"].as_array()[0].as_string() != "sort") continue;
    sort_found = true;
    CHECK_EQ(std::string("target"), object["required"].as_array()[1].as_string());
  }
  CHECK(sort_found);
}

SRF_TEST(llm_user_message_has_history_and_rejection) {
  const srf::Json goal = srf::Json::parse(
      R"({"text":"캔 넣어","history":[{"text":"리필 요청해","state":"done","tasks":[{"task":"press button=supply","state":"done"}]}],
          "rejected":{"tasks":[{"task":"go_to","place":"달"}],"reason":"모르는 장소: 달"}})").value_or(srf::Json());
  const std::string text = srf_recycling_ws::plan_user_message(goal);
  CHECK(text.find("\"리필 요청해\" → done | press button=supply done") != std::string::npos);
  CHECK(text.find("was rejected: 모르는 장소: 달") != std::string::npos);
  CHECK(text.find("User: 캔 넣어") != std::string::npos);
}

SRF_TEST(llm_system_prompt_lists_tasks_and_context) {
  const std::string text = srf_recycling_ws::plan_system_prompt(srf::Json());
  CHECK(text.find("- sort [vision]") != std::string::npos);
  CHECK(text.find("- go_to [direct]") != std::string::npos);
  CHECK(text.find("robot_context not received yet") != std::string::npos);
}

// 실제 LLM 게이트웨이로 문장 몇 개를 계획해 본다 (기본은 건너뜀).
//   SRF_RECYCLING_WS_LLM_LIVE=http://127.0.0.1:8767 ./build/srf_recycling_ws_tests
SRF_TEST(llm_live_plans_are_in_vocabulary) {
  const char* url = std::getenv("SRF_RECYCLING_WS_LLM_LIVE");
  if (url == nullptr || *url == '\0') return;
  srf::Context context;
  srf_recycling_ws::Llm llm(context, url, 120.0, "camera/color/image_raw", false);
  struct Case {
    const char* text;
    const char* first;  // 첫 task 이름
    std::size_t count;
  };
  for (const Case& c : {Case{"캔 분리수거해", "sort", 1}, Case{"전부 분리수거하고 다 끝나면 리필 요청해", "sort", 2},
                        Case{"분리수거하다가 통이 꽉 차면 치워 달라고 요청해", "sort", 1},
                        Case{"바구니 비워 달라고 해", "press", 1}, Case{"앞으로 50센티 가", "drive", 1},
                        Case{"오늘 날씨 어때?", "reply", 1}, Case{"매일 아침 9시에 분리수거해", "schedule_add", 1},
                        Case{"춤춰", "dance", 1}}) {
    srf::Json goal = srf::Json::object();
    goal["text"] = c.text;
    const srf::Json result = srf::Json::parse(llm.plan(goal)).value_or(srf::Json());
    std::fprintf(stderr, "[llm live] %s → %s\n", c.text, result.dump().c_str());
    CHECK(result["ok"].as_bool());
    const auto& tasks = result["tasks"].as_array();
    for (const auto& t : tasks) {
      const auto bad = srf_recycling_ws::ai::check_task(t);
      if (bad) std::fprintf(stderr, "[llm live]   어휘 밖: %s\n", bad->c_str());
      CHECK(!bad.has_value());
    }
    CHECK(!tasks.empty() && tasks.front()["task"].as_string() == c.first);
    CHECK_EQ(c.count, tasks.size());
  }
}
