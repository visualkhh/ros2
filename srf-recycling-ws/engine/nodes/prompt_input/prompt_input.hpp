#pragma once

#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// 사람이 하는 말의 입구 (viz web 입력창, 나중에 음성·CLI). 해석·실행은 하지 않는다 — 모든 문장은 coordinator 로 간다
//   (단어를 보고 바로 실행하는 지름길은 없다. "멈춰" 도 LLM 이 stop task 로 만든다. 비상 정지는 버튼 = prompt/stop).
// 작업 목록(job 기록)을 들고 화면에 낸다: 대기 · 계획 중 · 실행 중 · 완료 · 실패 · 취소, 문장, task 요약, 답, 시각.
//   내가 보낸 것 + 다른 곳(스케줄러)이 coordinator 에 맡긴 것 모두 (coordinator/job 으로 안다).
// service: prompt/submit  (String 문장 -> String JSON {"accepted","goal_id"})
//          prompt/preview (String 문장 -> String JSON {"ok","tasks"}) — action coordinator/preview, 실행 안 함
//          prompt/cancel  (Trigger) — 지금 job 의 coordinator/task goal 을 action 취소
//          prompt/stop    (Trigger) — 비상 정지 (coordinator/stop)
//          prompt/history (String -> String JSON 작업 목록, prompt/jobs 와 같은 내용)
// topic:   prompt/status (String JSON: coordinator feedback/result + goal_id·text)
//          prompt/jobs   (String JSON, 래치) {"jobs":[{"goal_id","text","source","state","submitted","started","finished",
//                                               "tasks":[{"text","state"}],"answer","error"}], "running", "queued"}
class PromptInput final : public srf::Node {
 public:
  explicit PromptInput(srf::Context& context);
  ~PromptInput() override;

  PromptInput(const PromptInput&) = delete;
  PromptInput& operator=(const PromptInput&) = delete;

 private:
  using TaskClient = srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String>;

  srf::msgs::String submit(const srf::msgs::String& request);
  void status(const std::string& goal_id, const std::string& text, const std::string& json);
  void on_job(const srf::Json& job);
  srf::Json& entry(const std::string& goal_id, const std::string& text, const std::string& source);  // mutex_
  srf::Json jobs_json() const;  // mutex_
  void publish_jobs();

  std::unique_ptr<TaskClient> task_;
  std::unique_ptr<TaskClient> preview_;
  mutable std::mutex mutex_;
  std::string running_goal_;
  std::deque<srf::Json> jobs_;  // 오래된 것부터, 최대 kHistory
  srf::Subscription<srf::msgs::String> job_subscription_;
};

}  // namespace srf_recycling_ws
