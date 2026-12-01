#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/util/json.hpp"

#include "llm_client.hpp"

namespace srf_recycling_ws {

// LLM 층: 사람 문장 → task 목록. 해석만 하고 실행하지 않는다 (실행은 coordinator).
//   입력 (매 요청 새로): 문장 · task 어휘(ai/vocabulary) · 카메라 영상 · 로봇이 아는 것(robot_context: 장소·VLM 이 본 물체·
//                        지금 job·스케줄·센서) · 지난 job 들(goal.history) · 지난번에 거부된 답과 이유(goal.rejected) ·
//                        다시 계획할 때 이 job 의 진행(goal.progress: 끝낸 task · 실패한 task 와 이유 · 남은 task)
//   출력: Ollama format(JSON 스키마)으로 강제한 {"tasks":[{"task": 이름, ...인자}]}
//   모델은 게이트웨이(tools/llm_server.py)가 정한다. llm/models · llm/model 은 그 목록·교체를 그대로 전한다.
// action:  llm/plan (goal String JSON {"text","history"?,"rejected"?,"progress"?} → feedback {"stage":"thinking"}
//                    → result String JSON {"ok":true,"model","tasks":[...]} | {"ok":false,"error"})
// service: llm/models (String → 게이트웨이 GET /models 응답), llm/model (String {"name"} → POST /model 응답)

// 시스템 프롬프트 (역할 + task 어휘·예시 + robot_context 글)
std::string plan_system_prompt(const srf::Json& robot_context);
// user 메시지 (지난 job + 거부된 답 + 문장)
std::string plan_user_message(const srf::Json& goal);
// 출력 스키마 {"tasks": [anyOf task 객체]} — task 마다 이름 enum 하나 + 그 task 의 인자만.
//   replan = 다시 계획 (실패 고치기): 스케줄·지도 저장·장소 기억·탐사·춤은 뺀다 (엉뚱한 일을 하지 않게)
srf::Json plan_schema(bool replan = false);
bool replan_allowed(const std::string& name);
// 모델 답(content) → result JSON {"ok","tasks"} | {"ok":false,"error"}
srf::Json plan_result(const std::string& content);

class Llm final : public srf::Node {
 public:
  Llm(srf::Context& context, std::string url, double timeout_s, std::string camera_topic = "camera/color/image_raw",
      bool include_image = true);
  ~Llm() override;

  Llm(const Llm&) = delete;
  Llm& operator=(const Llm&) = delete;

  // goal JSON 하나 → result JSON 문자열 (action 과 시험이 같이 쓴다)
  [[nodiscard]] std::string plan(const srf::Json& goal);

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  std::unique_ptr<OllamaClient> client_;
  std::unique_ptr<Server> server_;
  std::string camera_topic_;
  bool include_image_ = true;
  std::mutex mutex_;
  std::string robot_context_;
  srf::msgs::Image image_;
  bool image_seen_ = false;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::Image> image_subscription_;
};

}  // namespace srf_recycling_ws
