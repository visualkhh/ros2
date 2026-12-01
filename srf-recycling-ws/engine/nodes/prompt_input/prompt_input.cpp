#include "prompt_input.hpp"

#include <chrono>
#include <ctime>

#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

constexpr std::size_t kHistory = 30;

std::string reply(bool accepted, const std::string& key, const std::string& value) {
  srf::Json out = srf::Json::object();
  out["accepted"] = accepted;
  out[key] = value;
  return out.dump();
}

double wall_time() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

bool finished(const std::string& state) { return state == "done" || state == "failed" || state == "cancelled"; }

}  // namespace

PromptInput::PromptInput(srf::Context& context)
    : Node(context, "prompt_input"),
      task_(std::make_unique<TaskClient>(context, "coordinator/task")),
      preview_(std::make_unique<TaskClient>(context, "coordinator/preview")) {
  create_service<srf::msgs::String, srf::msgs::String>(
      "prompt/submit", [this](const srf::msgs::String& request) { return submit(request); });
  // coordinator 의 job 들 [job, job, …] (실행 중 + 최근 끝난 것, 누가 맡겼든) → 작업 목록 갱신 · 취소할 goal id
  job_subscription_ = subscribe<srf::msgs::String>("coordinator/job", [this](const srf::msgs::String& m) {
    const srf::Json list = srf::Json::parse(m.data).value_or(srf::Json());
    for (const auto& job : list.as_array()) on_job(job);
  }, srf::QOS_LATCHED);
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
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "prompt/cancel", [this](const srf::msgs::TriggerRequest&) {  // 하던 작업 전부 (병렬로 도는 것도)
        std::set<std::string> goals;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          goals = running_goals_;
        }
        if (goals.empty()) return srf::msgs::TriggerResponse{false, "하던 작업이 없다"};
        try {
          std::string cancelled;
          for (const auto& goal : goals) {
            if (task_->cancel(goal)) cancelled += (cancelled.empty() ? "" : ", ") + goal;
          }
          return cancelled.empty() ? srf::msgs::TriggerResponse{false, "이미 끝났다"}
                                   : srf::msgs::TriggerResponse{true, "cancelled " + cancelled};
        } catch (const std::exception& error) {
          return srf::msgs::TriggerResponse{false, std::string("coordinator 없음: ") + error.what()};
        }
      });
  // 작업 하나만 취소: goal_id (prompt/jobs 의 각 작업에 있다). 병렬로 도는 다른 작업은 계속한다.
  create_service<srf::msgs::String, srf::msgs::String>("prompt/cancel_goal", [this](const srf::msgs::String& request) {
    const std::string goal = srf::strings::trim(request.data);
    if (goal.empty()) return srf::msgs::String{reply(false, "error", "goal_id 가 없다")};
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (running_goals_.count(goal) == 0) return srf::msgs::String{reply(false, "error", "하고 있는 작업이 아니다: " + goal)};
    }
    try {
      return task_->cancel(goal) ? srf::msgs::String{reply(true, "goal_id", goal)}
                                 : srf::msgs::String{reply(false, "error", "이미 끝났다: " + goal)};
    } catch (const std::exception& error) {
      return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
    }
  });
  // 비상 정지 버튼 = 작업이 없어도 모든 움직임을 멈춘다 → coordinator/stop
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "prompt/stop", [this](const srf::msgs::TriggerRequest& request) {
        try {
          return this->context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("coordinator/stop", request);
        } catch (const std::exception& error) {
          return srf::msgs::TriggerResponse{false, std::string("coordinator 없음: ") + error.what()};
        }
      });
  create_service<srf::msgs::String, srf::msgs::String>("prompt/history", [this](const srf::msgs::String&) {
    std::lock_guard<std::mutex> lock(mutex_);
    return srf::msgs::String{history_json().dump()};
  });
  publish_jobs();
  logger().info("PromptInput: ready (service=prompt/submit|preview|cancel|cancel_goal|stop|history, topic=prompt/status|prompt/jobs)");
}

PromptInput::~PromptInput() { shutdown(); }

srf::Json& PromptInput::entry(const std::string& goal_id, const std::string& text, const std::string& source) {
  for (auto& job : jobs_) {
    if (job["goal_id"].as_string() == goal_id) return job;
  }
  srf::Json job = srf::Json::object();
  job["goal_id"] = goal_id;
  job["text"] = text;
  job["source"] = source;
  job["state"] = "queued";
  job["submitted"] = wall_time();
  job["tasks"] = srf::Json::array();
  jobs_.push_back(std::move(job));
  while (jobs_.size() > kHistory) {
    works_.erase(jobs_.front()["goal_id"].as_string());
    jobs_.pop_front();
  }
  return jobs_.back();
}

srf::Json PromptInput::jobs_json() const {
  srf::Json out = srf::Json::object();
  out["jobs"] = srf::Json::array();
  std::int64_t queued = 0;
  for (auto it = jobs_.rbegin(); it != jobs_.rend(); ++it) {  // 새 것부터
    out["jobs"].push(*it);
    queued += (*it)["state"].as_string() == "queued";
  }
  out["running"] = running_goal_;
  out["queued"] = queued;
  return out;
}

// 요청한 순서(오래된 것 → 최신)의 Work 배열. 아직 시작 못 한 job(대기)은 일 없이 job Work 하나만.
srf::Json PromptInput::history_json() const {
  srf::Json out = srf::Json::array();
  for (const auto& job : jobs_) {
    const auto found = works_.find(job["goal_id"].as_string());
    if (found != works_.end()) {
      out.push(found->second);
      continue;
    }
    srf::Json work = srf::Json::object();
    work["id"] = job["goal_id"];
    work["type"] = "job";
    work["name"] = job["text"];
    work["input"] = job["text"];
    work["state"] = job["state"];
    work["events"] = srf::Json::array();
    out.push(std::move(work));
  }
  return out;
}

void PromptInput::publish_jobs() {
  std::string json;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    json = jobs_json().dump();
  }
  publish<srf::msgs::String>("prompt/jobs", srf::msgs::String{json}, srf::QOS_LATCHED);
}

void PromptInput::on_job(const srf::Json& job) {
  const std::string goal_id = job["goal_id"].as_string();
  if (goal_id.empty()) return;
  const std::string state = job["state"].as_string();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    running_goal_ = finished(state) ? (running_goal_ == goal_id ? std::string{} : running_goal_) : goal_id;
    if (finished(state)) {
      running_goals_.erase(goal_id);
    } else {
      running_goals_.insert(goal_id);
    }
    srf::Json& e = entry(goal_id, job["text"].as_string(), "other");  // 내가 보낸 게 아니면 스케줄러 등
    const std::string before = e["state"].as_string();
    e["state"] = state;
    if (!e.contains("started") && !finished(before)) e["started"] = wall_time();
    if (finished(state) && !e.contains("finished")) e["finished"] = wall_time();
    srf::Json tasks = srf::Json::array();
    for (const auto& t : job["tasks"].as_array()) {
      srf::Json item = srf::Json::object();
      item["text"] = t["text"];
      item["state"] = t["state"];
      tasks.push(std::move(item));
    }
    e["tasks"] = std::move(tasks);
    if (!job["answer"].as_string().empty()) e["answer"] = job["answer"];
    if (!job["error"].as_string().empty()) e["error"] = job["error"];
    if (job.contains("replans")) e["replans"] = job["replans"];
    if (job.contains("work")) works_[goal_id] = job["work"];  // 진행 중에도 계속 갱신 → 끝나면 그대로 기록으로 남는다
  }
  publish_jobs();
}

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
  try {
    auto holder = std::make_shared<std::string>();
    auto handle = task_->send_goal(srf::msgs::String{text}, [this, text, holder](const srf::msgs::String& feedback) {
      status(*holder, text, feedback.data);
    });
    *holder = handle->goal_id();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      srf::Json& e = entry(handle->goal_id(), text, "prompt");
      e["source"] = "prompt";  // coordinator/job 이 먼저 와서 other 로 만들었을 수 있다
    }
    publish_jobs();
    status(handle->goal_id(), text, R"({"stage":"queued"})");
    return srf::msgs::String{reply(true, "goal_id", handle->goal_id())};
  } catch (const std::exception& error) {
    return srf::msgs::String{reply(false, "error", std::string("coordinator 없음: ") + error.what())};
  }
}

}  // namespace srf_recycling_ws
