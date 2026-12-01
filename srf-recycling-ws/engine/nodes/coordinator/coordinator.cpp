#include "coordinator.hpp"

#include <algorithm>
#include <chrono>
#include <thread>
#include <utility>

#include "../ai/vocabulary.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/scheduler/cron.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

constexpr std::size_t kJobMemory = 5;   // LLM 에 주는 지난 job 수
constexpr double kPlanTimeout = 90.0;   // llm/plan 한 번
constexpr double kStepTimeout = 90.0;   // vlm/step 한 번

srf::Json make(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json parsed(const std::string& text) { return srf::Json::parse(text).value_or(srf::Json(text)); }

bool final_stage(const std::string& stage) { return stage == "done" || stage == "failed" || stage == "cancelled"; }

}  // namespace

Coordinator::Coordinator(srf::Context& context, std::map<std::string, srf::ParamValue> parameters)
    : Node(context, "coordinator", std::move(parameters)),
      llm_plan_(std::make_unique<StringClient>(context, "llm/plan")),
      vlm_step_(std::make_unique<StringClient>(context, "vlm/step")),
      vlm_detect_(std::make_unique<StringClient>(context, "vlm/detect")),
      vla_(std::make_unique<StringClient>(context, "vla/execute")),
      explore_(std::make_unique<StringClient>(context, "explore")),
      move_(std::make_unique<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION)),
      nav_(std::make_unique<NavClient>(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION)),
      max_steps_(declare_parameter<double>("max_steps", 60.0, [](double v) { return v >= 1.0; })),
      explore_max_seconds_(declare_parameter<double>("explore.max_seconds", 600.0, [](double v) { return v > 0.0; })),
      explore_observe_period_(declare_parameter<double>("explore.observe_period", 3.0, [](double v) { return v > 0.0; })),
      explore_merge_radius_(declare_parameter<double>("explore.merge_radius", 0.5, [](double v) { return v > 0.0; })) {
  behaviors_["hide"] = std::make_unique<StringClient>(context, "nav/hide");
  behaviors_["approach"] = std::make_unique<StringClient>(context, "nav/approach");
  context_subscription_ = subscribe<srf::msgs::String>("robot_context", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    robot_context_ = m.data;
  });
  odom_subscription_ = subscribe<srf::msgs::Odometry>("odom", [this](const srf::msgs::Odometry& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    odom_x_ = m.pose.pose.position.x;
    odom_y_ = m.pose.pose.position.y;
    odom_yaw_ = srf::tfmath::yaw_of(m.pose.pose.orientation);
    odom_seen_ = true;
  });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    markers_ = m;
    markers_seen_ = true;
  }, srf::QOS_LATCHED);
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);

  srf::Json vocabulary = srf::Json::object();
  vocabulary["tasks"] = ai::task_vocabulary();
  vocabulary["steps"] = ai::step_vocabulary();
  publish<srf::msgs::String>("coordinator/vocabulary", srf::msgs::String{vocabulary.dump()}, srf::QOS_LATCHED);
  publish_job();

  // 새 job 이 오면 하던 job 을 취소한다 (선점). 서버 큐가 끝나는 대로 새 것을 실행한다.
  server_ = std::make_unique<TaskServer>(
      context, "coordinator/task", [this](TaskHandle& handle) { return execute(handle); },
      [this](const srf::msgs::String&) {
        std::lock_guard<std::mutex> lock(job_mutex_);
        if (current_ != nullptr) current_->request_cancel();
        return true;
      });
  preview_server_ = std::make_unique<TaskServer>(context, "coordinator/preview",
                                                 [this](TaskHandle& handle) { return preview(handle); });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "coordinator/stop", [this](const srf::msgs::TriggerRequest&) {
        {
          std::lock_guard<std::mutex> lock(job_mutex_);
          if (current_ != nullptr) current_->request_cancel();
        }
        emergency_stop();
        return srf::msgs::TriggerResponse{true, "stopped"};
      });
  logger().info("Coordinator: ready (action=coordinator/task|preview, service=coordinator/stop, topic=coordinator/job)");
}

Coordinator::~Coordinator() {
  cancel_.store(true);
  server_.reset();
  preview_server_.reset();
  shutdown();
}

void Coordinator::emergency_stop() {
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (current_ != nullptr) cancel_.store(true);  // 하던 job 만 멈춘다 (쉬고 있을 때 눌러도 다음 미리 보기·job 은 된다)
  }
  std::map<std::string, std::function<void()>> pending;
  {
    std::lock_guard<std::mutex> lock(cancels_mutex_);
    pending = cancels_;
  }
  for (auto& [id, cancel] : pending) {
    (void)id;
    cancel();
  }
  publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{});
  for (const char* service : {"vla/stop", "pick/stop", "nav/stop"}) {
    try {
      (void)context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(service, srf::msgs::TriggerRequest{});
    } catch (const std::exception&) {
    }
  }
}

// ---------------------------------------------------------------- job

srf::msgs::String Coordinator::execute(TaskHandle& handle) {
  const std::string text = srf::strings::trim(handle.goal().data);
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    current_ = &handle;
    goal_id_ = handle.goal_id();
    text_ = text;
    job_state_ = "planning";
    model_.clear();
    job_error_.clear();
    tasks_.clear();
    last_stage_.clear();
  }
  cancel_.store(false);
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    front_baseline_ = parsed(robot_context_)["lidar"]["front"].as_double(0.0);
  }
  // 취소 요청을 하던 동작에도 전한다 (하위 goal 취소·바퀴 정지)
  std::atomic<bool> finished{false};
  std::thread watcher([&] {
    while (!finished.load()) {
      if (handle.is_cancel_requested() && !cancel_.load()) emergency_stop();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
  publish_job();
  report("planning", make({{"text", text}}));

  std::string model, error;
  const auto tasks = text.empty() ? std::nullopt
                                  : plan(text, model, error, [&handle] { return handle.is_cancel_requested(); });
  if (text.empty()) error = "빈 명령";
  bool failed = !tasks.has_value();
  if (tasks) {
    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      model_ = model;
      job_state_ = "running";
      for (const auto& t : tasks->as_array()) {
        TaskRecord record;
        record.task = t;
        tasks_.push_back(std::move(record));
      }
    }
    publish_job();
    report("planned", make({{"tasks", *tasks}, {"model", model}}));
    for (std::size_t i = 0; i < tasks->as_array().size(); ++i) {
      if (cancelled() || handle.is_cancel_requested()) break;
      const Outcome outcome = run_task(i);
      if (!outcome.ok) {
        failed = true;
        error = outcome.error;
        break;
      }
    }
  }
  finished.store(true);
  watcher.join();

  const bool was_cancelled = handle.is_cancel_requested() || (cancelled() && error == "취소");
  const std::string state = was_cancelled ? "cancelled" : failed ? "failed" : "done";
  std::string answer;
  srf::Json summary = make({{"text", text}, {"state", state}});
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    job_state_ = state;
    job_error_ = state == "done" ? std::string{} : error;
    srf::Json done = srf::Json::array();
    for (auto& t : tasks_) {
      if (t.state == "pending") t.state = "skipped";
      if (t.state == "running") t.state = state == "cancelled" ? "cancelled" : "failed";
      const std::string said = t.detail["answer"].as_string();
      if (!said.empty()) answer += (answer.empty() ? "" : "\n") + said;
      done.push(make({{"task", ai::describe(t.task)}, {"state", t.state}, {"error", t.error}}));
    }
    summary["tasks"] = done;
    if (!job_error_.empty()) summary["error"] = job_error_;
    past_jobs_.push_back(summary);
    while (past_jobs_.size() > kJobMemory) past_jobs_.pop_front();
  }
  publish_job();
  srf::Json final = make({{"ok", state == "done"}, {"answer", answer}, {"job", job_json()}});
  if (state != "done") final["error"] = error;
  report(state, final, true);
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    current_ = nullptr;
  }
  cancel_.store(false);
  final["stage"] = state;
  return srf::msgs::String{final.dump()};
}

srf::msgs::String Coordinator::preview(TaskHandle& handle) {
  handle.publish_feedback(srf::msgs::String{R"({"stage":"planning"})"});
  std::string model, error;
  const auto tasks = plan(srf::strings::trim(handle.goal().data), model, error,
                          [&handle] { return handle.is_cancel_requested(); });
  if (!tasks) return srf::msgs::String{make({{"ok", false}, {"error", error}}).dump()};
  return srf::msgs::String{make({{"ok", true}, {"tasks", *tasks}, {"model", model}}).dump()};
}

std::optional<srf::Json> Coordinator::plan(const std::string& text, std::string& model, std::string& error,
                                           const std::function<bool()>& stop) {
  srf::Json goal = make({{"text", text}});
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    goal["history"] = srf::Json::array();
    for (const auto& job : past_jobs_) goal["history"].push(job);
  }
  std::string problem;
  for (int attempt = 0; attempt < 2; ++attempt) {
    if (stop && stop()) {
      error = "취소";
      return std::nullopt;
    }
    const auto answer = call(*llm_plan_, goal, kPlanTimeout, error, [this](const srf::Json& feedback) {
      report("planning", feedback.is_object() ? feedback : srf::Json::object());
    });
    if (!answer) return std::nullopt;
    if (!(*answer)["ok"].as_bool()) {
      error = (*answer)["error"].as_string("llm 실패");
      return std::nullopt;
    }
    model = (*answer)["model"].as_string();
    const srf::Json& tasks = (*answer)["tasks"];
    problem.clear();
    if (!tasks.is_array() || tasks.as_array().empty()) problem = "task 가 하나도 없다";
    for (const auto& t : tasks.as_array()) {
      if (problem.empty()) {
        if (auto bad = check(t)) problem = *bad;
      }
    }
    if (problem.empty()) return tasks;
    // 틀린 답은 이유를 붙여 한 번 더 묻는다
    goal["rejected"] = make({{"tasks", tasks}, {"reason", problem}});
    report("planning", make({{"rejected", problem}}));
  }
  error = "LLM 계획을 받을 수 없다: " + problem;
  return std::nullopt;
}

std::optional<std::string> Coordinator::check(const srf::Json& task) {
  if (auto bad = ai::check_task(task)) return bad;
  const std::string name = task["task"].as_string();
  if (name == "go_to") {  // 지어낸 장소로는 가지 않는다
    const std::string place = task["place"].as_string();
    std::string known;
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (const auto& m : markers_.markers) {
      if (m.name == place) return std::nullopt;
      known += (known.empty() ? "" : ", ") + m.name;
    }
    return "모르는 장소: " + place + " (아는 장소: " + (known.empty() ? "없음" : known) + ")";
  }
  if ((name == "schedule_add" || name == "schedule_update") && !task["when"].as_string().empty() &&
      task["when"].as_string().rfind("@in", 0) != 0) {
    std::string error;
    if (!srf::nodes::Cron::parse(task["when"].as_string(), error)) {
      return "시각 형식이 crontab 이 아니다: " + task["when"].as_string() + " (" + error + ")";
    }
  }
  return std::nullopt;
}

Coordinator::Outcome Coordinator::run_task(std::size_t index) {
  srf::Json task;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    task = tasks_[index].task;
  }
  set_task_state(index, "running");
  report("task", make({{"index", static_cast<std::int64_t>(index)}, {"task", task}}));
  const srf::Json* spec = ai::find_task(task["task"].as_string());
  const bool vision = spec != nullptr && (*spec)["kind"].as_string() == "vision";
  Outcome outcome = vision ? run_vision(index) : run_direct(task);
  if (!outcome.ok && cancelled()) outcome.error = "취소";
  set_task_state(index, outcome.ok ? "done" : cancelled() ? "cancelled" : "failed", outcome.error, outcome.detail);
  if (!outcome.ok && !cancelled() && vision) notify(ai::describe(task) + " 실패: " + outcome.error + " — 확인해 주세요", "alarm");
  return outcome;
}

// vision task: 반복 { vlm/step → 첫 step 실행 → 결과를 이력에 } — done/fail step 이 나오면 끝
Coordinator::Outcome Coordinator::run_vision(std::size_t index) {
  srf::Json task;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    task = tasks_[index].task;
  }
  srf::Json history = srf::Json::array();
  const auto placed = [&history] {
    srf::Json counts = srf::Json::object();
    for (const auto& h : history.as_array()) {
      if (h["ok"].as_bool() && h["step"]["step"].as_string() == "place") {
        const std::string bin = h["step"]["bin"].as_string();
        counts[bin] = counts[bin].as_int() + 1;
      }
    }
    return make({{"placed", counts}, {"steps", static_cast<std::int64_t>(history.as_array().size())}});
  };
  const int limit = static_cast<int>(max_steps_.value());
  for (int n = 0; n < limit; ++n) {
    if (cancelled()) return {false, "취소", placed()};
    std::string error;
    const auto answer = call(*vlm_step_, make({{"task", task}, {"history", history}}), kStepTimeout, error);
    if (!answer) return {false, error, placed()};
    if (!(*answer)["ok"].as_bool()) return {false, "vlm/step: " + (*answer)["error"].as_string("실패"), placed()};
    const auto& steps = (*answer)["steps"].as_array();
    if (steps.empty()) return {false, "vlm/step 이 step 을 주지 않았다", placed()};
    srf::Json step = steps.front();
    if (auto bad = ai::check_step(step)) return {false, "vlm/step: " + *bad, placed()};
    const std::string source = (*answer)["source"].as_string();
    std::size_t step_index = 0;
    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      StepRecord record;
      record.step = step;
      record.source = source;
      tasks_[index].steps.push_back(std::move(record));
      step_index = tasks_[index].steps.size() - 1;
    }
    publish_job();
    report("step", make({{"task_index", static_cast<std::int64_t>(index)}, {"step_index", static_cast<std::int64_t>(step_index)},
                         {"step", step}, {"next", (*answer)["steps"]}, {"source", source}}));
    const std::string name = step["step"].as_string();
    Outcome outcome;
    if (name == "done") {
      outcome = {true, {}, step};
    } else if (name == "fail") {
      outcome = {false, step["reason"].as_string("fail"), step};
    } else {
      outcome = run_step(step);
    }
    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      auto& record = tasks_[index].steps[step_index];
      record.state = outcome.ok ? "done" : cancelled() ? "cancelled" : "failed";
      record.result = outcome.ok ? outcome.detail : make({{"error", outcome.error}});
    }
    publish_job();
    if (name == "done") {
      srf::Json detail = placed();
      detail["reason"] = step["reason"];
      return {true, {}, detail};
    }
    if (name == "fail") return {false, "VLM: " + outcome.error, placed()};
    if (cancelled()) return {false, "취소", placed()};
    srf::Json entry = make({{"step", step}, {"ok", outcome.ok}});
    if (!outcome.ok) entry["error"] = outcome.error;
    history.push(std::move(entry));
  }
  return {false, "step 상한 (" + std::to_string(limit) + ") 에 닿았다", placed()};
}

Coordinator::Outcome Coordinator::run_direct(const srf::Json& task) {
  const std::string name = task["task"].as_string();
  if (name == "reply") return {true, {}, make({{"answer", task["text"]}})};
  if (name == "go_to") return go_to(task["place"].as_string());
  if (name == "remember_place") return remember_place(task["name"].as_string(), task["role"].as_string("place"));
  if (name == "save_map") return save_map(task["name"].as_string());
  if (name == "explore") return explore();
  if (name == "drive") return drive(task);
  if (name == "arm_preset") return arm_preset(task["preset"].as_string());
  if (name == "buzzer") return buzzer(task["melody"].as_string());
  if (name == "dance") return dance(task["style"].as_string("dance"));
  if (name == "hide" || name == "approach") return nav_behavior(name);
  if (name.rfind("schedule_", 0) == 0) return schedule(task);
  return {false, "실행할 수 없는 task: " + name, {}};
}

Coordinator::Outcome Coordinator::run_step(const srf::Json& step) {
  const std::string name = step["step"].as_string();
  if (name == "navigate") return navigate(step["marker"].as_string());
  if (name == "pick" || name == "place" || name == "press") return vla(step);
  if (name == "turn") return move_base(0.0, step["degrees"].as_double());
  if (name == "wait") return wait(step["seconds"].as_double(1.0));
  return {false, "실행할 수 없는 step: " + name, {}};
}

// ---------------------------------------------------------------- 보고

srf::Json Coordinator::job_json() const {
  srf::Json tasks = srf::Json::array();
  for (const auto& t : tasks_) {
    srf::Json steps = srf::Json::array();
    for (const auto& s : t.steps) {
      srf::Json item = make({{"step", s.step}, {"text", ai::describe(s.step)}, {"state", s.state}, {"source", s.source}});
      if (!s.result.is_null()) item["result"] = s.result;
      steps.push(std::move(item));
    }
    srf::Json item = make({{"task", t.task}, {"text", ai::describe(t.task)}, {"state", t.state}, {"steps", steps}});
    if (!t.error.empty()) item["error"] = t.error;
    if (!t.detail.is_null()) item["detail"] = t.detail;
    tasks.push(std::move(item));
  }
  srf::Json out = make({{"goal_id", goal_id_}, {"text", text_}, {"state", job_state_}, {"model", model_}, {"tasks", tasks}});
  if (!job_error_.empty()) out["error"] = job_error_;
  return out;
}

void Coordinator::publish_job() {
  std::string json;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    json = job_json().dump();
  }
  publish<srf::msgs::String>("coordinator/job", srf::msgs::String{json}, srf::QOS_LATCHED);
}

void Coordinator::set_task_state(std::size_t index, const std::string& state, const std::string& error, srf::Json detail) {
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (index >= tasks_.size()) return;
    tasks_[index].state = state;
    tasks_[index].error = error;
    if (!detail.is_null()) tasks_[index].detail = std::move(detail);
  }
  publish_job();
}

void Coordinator::report(const std::string& stage, srf::Json fields, bool always) {
  srf::Json out = fields.is_object() ? std::move(fields) : srf::Json::object();
  out["stage"] = stage;
  TaskHandle* handle = nullptr;
  std::string goal_id, text;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    // 진행(progress)은 0.3 s 에 한 번 (Nav·VLA 피드백이 수십 Hz). 단계가 바뀌거나 끝은 늘 보낸다.
    const auto t = std::chrono::steady_clock::now();
    if (!always && !final_stage(stage) && stage == "progress" && last_stage_ == stage &&
        t - last_report_ < std::chrono::milliseconds(300)) {
      return;
    }
    last_stage_ = stage;
    last_report_ = t;
    handle = current_;
    goal_id = goal_id_;
    text = text_;
  }
  if (handle != nullptr) handle->publish_feedback(srf::msgs::String{out.dump()});
  out["goal_id"] = goal_id;
  out["text"] = text;
  publish<srf::msgs::String>("coordinator/status", srf::msgs::String{out.dump()});
}

void Coordinator::notify(const std::string& message, const std::string& melody) {
  report("notice", make({{"message", message}}));
  if (melody.empty()) return;
  try {
    (void)context().services().call<srf::msgs::String, srf::msgs::TriggerResponse>("buzzer/melody", srf::msgs::String{melody});
  } catch (const std::exception&) {
  }
}

std::optional<srf::Json> Coordinator::call(StringClient& client, const srf::Json& goal, double timeout_s, std::string& error,
                                           const std::function<void(const srf::Json&)>& feedback) {
  std::function<void(const srf::msgs::String&)> on_feedback;
  if (feedback) on_feedback = [feedback](const srf::msgs::String& m) { feedback(parsed(m.data)); };
  const auto result = await_goal(client, srf::msgs::String{goal.dump()}, timeout_s, error, on_feedback);
  if (!result) return std::nullopt;
  const auto* data = std::any_cast<srf::msgs::String>(&result->result);
  if (result->status != srf::GoalStatus::Succeeded || data == nullptr) {
    if (error.empty()) error = client.name() + " 실패";
    return std::nullopt;
  }
  const srf::Json reply = parsed(data->data);
  if (!reply.is_object()) {
    error = client.name() + " 결과가 JSON 객체가 아니다";
    return std::nullopt;
  }
  return reply;
}

}  // namespace srf_recycling_ws
