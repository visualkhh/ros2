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
    : Node(context, "prompt_input"),
      task_(std::make_unique<TaskClient>(context, "coordinator/task")),
      preview_(std::make_unique<TaskClient>(context, "coordinator/preview")) {
  create_service<srf::msgs::String, srf::msgs::String>(
      "prompt/submit", [this](const srf::msgs::String& request) { return submit(request); });
  // 지금 coordinator 가 하는 job (작업 취소에 goal id 가 필요하다 — 스케줄러 등 다른 곳이 맡긴 job 도)
  job_subscription_ = subscribe<srf::msgs::String>("coordinator/job", [this](const srf::msgs::String& m) {
    const srf::Json job = srf::Json::parse(m.data).value_or(srf::Json());
    const std::string state = job["state"].as_string();
    std::lock_guard<std::mutex> lock(mutex_);
    running_goal_ = state == "planning" || state == "running" ? job["goal_id"].as_string() : std::string{};
  }, srf::QOS_LATCHED);
  // 미리 보기 (action coordinator/preview, 실행하지 않음)
  create_service<srf::msgs::String, srf::msgs::String>("prompt/preview", [this](const srf::msgs::String& request) {
    try {
      const auto handle = preview_->send_goal(request);
      const auto result = handle->result(90.0);
      if (result.status == srf::GoalStatus::Accepted) {
        handle->cancel();
        return srf::msgs::String{reply(false, "error", "미리 보기 응답 없음 (90 s)")};
      }
      const auto* data = std::any_cast<srf::msgs::String>(&result.result);
      return data != nullptr ? *data : srf::msgs::String{reply(false, "error", "미리 보기 결과 없음")};
    } catch (const std::exception& error) {
      return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
    }
  });
  // 작업 취소 = 지금 작업의 coordinator/task goal 을 action 취소
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "prompt/cancel", [this](const srf::msgs::TriggerRequest&) {
        std::string goal;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          goal = running_goal_;
        }
        if (goal.empty()) return srf::msgs::TriggerResponse{false, "하던 작업이 없다"};
        try {
          return task_->cancel(goal) ? srf::msgs::TriggerResponse{true, "cancelled " + goal}
                                     : srf::msgs::TriggerResponse{false, "이미 끝났다: " + goal};
        } catch (const std::exception& error) {
          return srf::msgs::TriggerResponse{false, std::string("coordinator 없음: ") + error.what()};
        }
      });
  // 비상 정지 = 작업이 없어도 모든 움직임을 멈춘다 → coordinator/stop (Trigger)
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "prompt/stop", [this](const srf::msgs::TriggerRequest& request) {
        try {
          return this->context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("coordinator/stop", request);
        } catch (const std::exception& error) {
          return srf::msgs::TriggerResponse{false, std::string("coordinator 없음: ") + error.what()};
        }
      });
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
    // 끝(done/failed/cancelled)도 coordinator 가 feedback 으로 보낸다 → 그대로 prompt/status 로 간다
    return srf::msgs::String{reply(true, "goal_id", handle->goal_id())};
  } catch (const std::exception& error) {
    return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
  }
}

}  // namespace srf_recycling_ws
