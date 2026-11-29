#include "prompt_input.hpp"

#include "srf/util/json.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

bool is_stop(const std::string& text) {
  const std::string lowered = srf::strings::lower(text);
  return lowered == "stop" || text == "정지" || text == "멈춰" || text == "그만";
}

std::string reply(bool accepted, const std::string& key, const std::string& value) {
  srf::Json out = srf::Json::object();
  out["accepted"] = accepted;
  out[key] = value;
  return out.dump();
}

}  // namespace

PromptInput::PromptInput(srf::Context& context)
    : Node(context, "prompt_input"), task_(std::make_unique<TaskClient>(context, "coordinator/task")) {
  create_service<srf::msgs::String, srf::msgs::String>(
      "prompt/submit", [this](const srf::msgs::String& request) { return submit(request); });
  // 미리 보기 (실행하지 않음) · 작업 취소 · 비상 정지 — coordinator 로 넘긴다
  create_service<srf::msgs::String, srf::msgs::String>("prompt/preview", [this](const srf::msgs::String& request) {
    try {
      return this->context().services().call<srf::msgs::String, srf::msgs::String>("coordinator/preview", request);
    } catch (const std::exception& error) {
      return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
    }
  });
  for (const char* action : {"cancel", "stop"}) {
    const std::string target = std::string("coordinator/") + action;
    create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
        std::string("prompt/") + action, [this, target](const srf::msgs::TriggerRequest& request) {
          try {
            return this->context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(target, request);
          } catch (const std::exception& error) {
            return srf::msgs::TriggerResponse{false, std::string("coordinator 없음: ") + error.what()};
          }
        });
  }
  logger().info("PromptInput: ready (service=prompt/submit|preview|cancel|stop → coordinator, topic=prompt/status)");
}

PromptInput::~PromptInput() { shutdown(); }

void PromptInput::status(const std::string& goal_id, const std::string& text, const std::string& json) {
  // coordinator 의 feedback/result JSON 에 goal_id·text 를 붙여 화면으로
  srf::Json out = srf::Json::parse(json).value_or(srf::Json());
  if (!out.is_object()) {
    srf::Json raw = srf::Json::object();
    raw["raw"] = json;
    out = std::move(raw);
  }
  out["goal_id"] = goal_id;
  out["text"] = text;
  publish<srf::msgs::String>("prompt/status", srf::msgs::String{out.dump()});
}

srf::msgs::String PromptInput::submit(const srf::msgs::String& request) {
  const std::string text = srf::strings::trim(request.data);
  if (text.empty()) return srf::msgs::String{reply(false, "error", "빈 명령")};
  if (is_stop(text)) {
    try {
      (void)context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
          "coordinator/stop", srf::msgs::TriggerRequest{});
    } catch (const std::exception& error) {
      return srf::msgs::String{reply(false, "error", error.what())};
    }
    return srf::msgs::String{reply(true, "tool", "stop")};
  }
  try {
    auto holder = std::make_shared<std::string>();
    auto handle = task_->send_goal(srf::msgs::String{text}, [this, text, holder](const srf::msgs::String& feedback) {
      status(*holder, text, feedback.data);
    });
    *holder = handle->goal_id();
    status(handle->goal_id(), text, R"({"stage":"queued"})");
    // 끝(done/error/hold)도 coordinator 가 feedback 으로 보낸다 → 그대로 prompt/status 로 간다
    return srf::msgs::String{reply(true, "goal_id", handle->goal_id())};
  } catch (const std::exception& error) {
    return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
  }
}

}  // namespace srf_recycling_ws
