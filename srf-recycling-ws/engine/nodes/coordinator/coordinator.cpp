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
constexpr std::size_t kEvents = 100;    // job 하나의 events 상한
constexpr double kPlanTimeout = 90.0;   // llm/plan 한 번
constexpr double kStepTimeout = 90.0;   // vlm/step 한 번
constexpr int kCallTries = 3;           // llm/plan · vlm/step 이 응답 없을 때 (처음 + 다시 2번)
constexpr int kSameStepFailures = 3;    // 같은 step 이 이만큼 연달아 실패하면 task 를 멈춘다

srf::Json make(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json parsed(const std::string& text) { return srf::Json::parse(text).value_or(srf::Json(text)); }

bool final_stage(const std::string& stage) { return stage == "done" || stage == "failed" || stage == "cancelled"; }

double wall_time() {
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

// 같은 step 인가 (bbox·3D 는 매번 다르다 → 이름과 대상만)
std::string signature(const srf::Json& step) {
  return step["step"].as_string() + "|" + step["marker"].as_string() + step["category"].as_string() + step["bin"].as_string() +
         step["button"].as_string();
}

// step 을 실행하는 노드
std::string node_of(const std::string& name) {
  if (name == "navigate" || name == "go_to") return "nav2";
  if (name == "pick" || name == "place" || name == "press") return "vla";
  if (name == "turn" || name == "drive" || name == "dance") return "base";
  if (name == "arm_preset") return "moveit";
  if (name == "explore") return "explore";
  if (name == "hide" || name == "approach") return "nav_behavior";
  if (name.rfind("schedule_", 0) == 0) return "scheduler";
  if (name == "remember_place" || name == "save_map") return "map";
  if (name == "done" || name == "fail") return "vlm";
  return "coordinator";
}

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
      max_replans_(declare_parameter<double>("max_replans", 2.0, [](double v) { return v >= 0.0; })),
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

  // 새 job 이 오면 하던 job 을 바로 취소한다 (선점 — 로봇이 즉시 멈춘다). 서버 큐가 끝나는 대로 새 것을 실행한다.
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
  halt();
}

void Coordinator::halt() {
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
    answer_.clear();
    replans_ = 0;
    job_started_ = wall_time();
    job_finished_ = 0.0;
    tasks_.clear();
    events_.clear();
    plans_.clear();
    current_task_.reset();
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
  const auto stop = [&handle] { return handle.is_cancel_requested(); };

  std::string model, error;
  const auto tasks = text.empty() ? std::nullopt : plan(text, model, error, stop);
  if (text.empty()) error = "빈 명령";
  bool failed = !tasks.has_value();
  bool recovered = false;  // 실패한 task 가 있었지만 다시 세운 계획이 끝까지 됐다
  if (tasks) {
    {
      std::lock_guard<std::mutex> lock(job_mutex_);
      model_ = model;
      job_state_ = "running";
      PlanRecord first;
      first.model = model;
      first.started = job_started_;
      plans_.push_back(first);
      for (const auto& t : tasks->as_array()) {
        TaskRecord record;
        record.task = t;
        record.plan = 0;
        tasks_.push_back(std::move(record));
      }
    }
    event("plan", "task " + std::to_string(tasks->as_array().size()) + "개", make({{"tasks", *tasks}}));
    report("planned", make({{"tasks", *tasks}, {"model", model}}));
    std::size_t index = 0;
    std::optional<std::size_t> recovery_from;  // 마지막 재계획의 첫 task
    while (!cancelled() && !handle.is_cancel_requested()) {
      std::size_t count = 0;
      {
        std::lock_guard<std::mutex> lock(job_mutex_);
        count = tasks_.size();
      }
      if (index >= count) break;
      const Outcome outcome = run_task(index);
      if (outcome.ok) {
        ++index;
        continue;
      }
      if (cancelled() || handle.is_cancel_requested()) break;
      failed = true;
      error = outcome.error;
      if (replans_ >= static_cast<int>(max_replans_.value())) {
        event("error", "다시 계획할 수 있는 횟수(" + std::to_string(replans_) + ")를 다 썼다: " + error);
        break;
      }
      // 다시 계획: 지금까지 한 것 · 실패 이유 · 남은 것 → LLM 이 여기서부터
      srf::Json progress;
      {
        std::lock_guard<std::mutex> lock(job_mutex_);
        ++replans_;
        progress = progress_for(index, error);
      }
      event("replan", "#" + std::to_string(replans_) + " " + error, make({{"progress", progress}}));
      std::string replan_error;
      const auto next = plan(text, model, replan_error, stop, progress);
      if (!next) {
        event("error", "다시 계획 실패: " + replan_error);
        break;
      }
      {
        std::lock_guard<std::mutex> lock(job_mutex_);
        for (std::size_t i = index + 1; i < tasks_.size(); ++i) {
          if (tasks_[i].state == "pending") tasks_[i].state = "replaced";
        }
        index = tasks_.size();
        PlanRecord again;
        again.origin = "replan#" + std::to_string(replans_);
        again.reason = error;
        again.model = model;
        again.started = wall_time();
        plans_.push_back(again);
        for (const auto& t : next->as_array()) {
          TaskRecord record;
          record.task = t;
          record.plan = static_cast<int>(plans_.size()) - 1;
          record.origin = again.origin;
          tasks_.push_back(std::move(record));
        }
      }
      recovery_from = index;
      failed = false;
      error.clear();
      publish_job();
      report("planned", make({{"tasks", *next}, {"replan", replans_}}));
    }
    // 다시 세운 계획이 다 됐고, 말로만 답한 게 아니면 회복
    if (!failed && recovery_from) {
      std::lock_guard<std::mutex> lock(job_mutex_);
      bool acted = false, all_done = true;
      for (std::size_t i = *recovery_from; i < tasks_.size(); ++i) {
        acted = acted || tasks_[i].task["task"].as_string() != "reply";
        all_done = all_done && tasks_[i].state == "done";
      }
      recovered = acted && all_done;
      if (!recovered) {
        failed = true;
        for (const auto& t : tasks_) {
          if (t.state == "failed" && error.empty()) error = t.error;
        }
      }
    }
  }
  finished.store(true);
  watcher.join();

  const bool was_cancelled = handle.is_cancel_requested() || (cancelled() && error == "취소");
  const std::string state = was_cancelled ? "cancelled" : failed ? "failed" : "done";
  srf::Json summary = make({{"text", text}, {"state", state}});
  std::string answer;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    job_state_ = state;
    job_finished_ = wall_time();
    job_error_ = state == "done" ? std::string{} : error.empty() ? std::string(was_cancelled ? "취소" : "실패") : error;
    current_task_.reset();
    srf::Json done = srf::Json::array();
    for (auto& t : tasks_) {
      if (t.state == "pending") t.state = "skipped";
      if (t.state == "running") t.state = state == "cancelled" ? "cancelled" : "failed";
      const std::string said = t.detail["answer"].as_string();
      if (!said.empty()) answer += (answer.empty() ? "" : "\n") + said;
      done.push(make({{"task", ai::describe(t.task)}, {"state", t.state}, {"error", t.error}}));
    }
    answer_ = answer;
    summary["tasks"] = done;
    if (recovered) summary["recovered"] = true;
    if (!job_error_.empty()) summary["error"] = job_error_;
    past_jobs_.push_back(summary);
    while (past_jobs_.size() > kJobMemory) past_jobs_.pop_front();
  }
  publish_job();
  srf::Json final = make({{"ok", state == "done"}, {"answer", answer}, {"recovered", recovered}, {"job", job_json()}});
  if (state != "done") final["error"] = job_error_;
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

// llm/plan: 응답이 없으면 다시 (kCallTries), 답이 어휘 밖이면 이유를 붙여 다시
std::optional<srf::Json> Coordinator::plan(const std::string& text, std::string& model, std::string& error,
                                           const std::function<bool()>& stop, const srf::Json& progress) {
  srf::Json goal = make({{"text", text}});
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    goal["history"] = srf::Json::array();
    for (const auto& job : past_jobs_) goal["history"].push(job);
  }
  if (progress.is_object()) goal["progress"] = progress;
  std::string problem;
  int failures = 0, rejections = 0;
  while (true) {
    if (stop && stop()) {
      error = "취소";
      return std::nullopt;
    }
    std::string call_error;
    const auto answer = call(*llm_plan_, goal, kPlanTimeout, call_error, [this](const srf::Json& feedback) {
      report("planning", feedback.is_object() ? feedback : srf::Json::object());
    });
    if (!answer || !(*answer)["ok"].as_bool()) {
      const std::string why = !answer ? call_error : "llm: " + (*answer)["error"].as_string("실패");
      if (call_error == "취소" || ++failures >= kCallTries) {
        error = why;
        return std::nullopt;
      }
      event("retry", "llm/plan 다시 (" + std::to_string(failures) + "): " + why);
      std::this_thread::sleep_for(std::chrono::milliseconds(500 * failures));
      continue;
    }
    model = (*answer)["model"].as_string();
    const srf::Json& tasks = (*answer)["tasks"];
    problem.clear();
    if (!tasks.is_array() || tasks.as_array().empty()) problem = "task 가 하나도 없다";
    for (const auto& t : tasks.as_array()) {
      if (problem.empty()) {
        if (auto bad = check(t)) problem = *bad;
      }
      const std::string name = t["task"].as_string();
      if (problem.empty() && progress.is_object() &&
          (name.rfind("schedule_", 0) == 0 || name == "save_map" || name == "remember_place" || name == "explore" ||
           name == "dance")) {
        problem = "다시 계획에서는 " + name + " 을 하지 않는다 (실패를 고치거나 알리는 task 만)";
      }
    }
    if (problem.empty()) return tasks;
    if (++rejections >= 2) break;
    goal["rejected"] = make({{"tasks", tasks}, {"reason", problem}});
    event("retry", "LLM 답 거부, 이유를 붙여 다시: " + problem);
    report("planning", make({{"rejected", problem}}));
  }
  error = "LLM 계획을 받을 수 없다: " + problem;
  return std::nullopt;
}

// 재계획 입력: 끝낸 task · 실패한 task(이유·마지막 step 들) · 아직 안 한 task
srf::Json Coordinator::progress_for(std::size_t failed_index, const std::string& error) const {
  srf::Json done = srf::Json::array(), remaining = srf::Json::array();
  for (std::size_t i = 0; i < tasks_.size(); ++i) {
    if (tasks_[i].state == "done") done.push(ai::describe(tasks_[i].task));
    if (i > failed_index && tasks_[i].state == "pending") remaining.push(tasks_[i].task);
  }
  srf::Json failed = make({{"task", tasks_[failed_index].task}, {"error", error}});
  srf::Json steps = srf::Json::array();
  const auto& list = tasks_[failed_index].steps;
  for (std::size_t i = list.size() > 6 ? list.size() - 6 : 0; i < list.size(); ++i) {
    steps.push(ai::describe(list[i].step) + ": " + list[i].state);
  }
  failed["steps"] = steps;
  return make({{"done", done}, {"failed", failed}, {"remaining", remaining}});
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
    tasks_[index].state = "running";
    tasks_[index].started = wall_time();
    current_task_ = index;
  }
  publish_job();
  report("task", make({{"index", static_cast<std::int64_t>(index)}, {"task", task}}));
  const srf::Json* spec = ai::find_task(task["task"].as_string());
  const bool vision = spec != nullptr && (*spec)["kind"].as_string() == "vision";
  Outcome outcome;
  if (vision) {
    outcome = run_vision(index);
  } else {
    // direct task 도 step 한 칸으로 기록한다 (어느 노드가 일하는지·진행이 화면에 보이게)
    const std::string name = task["task"].as_string();
    const std::size_t step = begin_step(index, task, "direct", node_of(name));
    outcome = run_direct(task);
    end_step(index, step, outcome);
  }
  if (!outcome.ok && cancelled()) outcome.error = "취소";
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    auto& record = tasks_[index];
    record.state = outcome.ok ? "done" : cancelled() ? "cancelled" : "failed";
    record.error = outcome.error;
    if (!outcome.detail.is_null()) record.detail = outcome.detail;
    record.finished = wall_time();
    current_task_.reset();
  }
  publish_job();
  if (!outcome.ok && !cancelled()) {
    event("error", ai::describe(task) + " 실패: " + outcome.error, make({{"task_index", static_cast<std::int64_t>(index)}}));
    if (vision) notify(ai::describe(task) + " 실패: " + outcome.error, "alarm");
  }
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
  std::string last_signature;
  int same_failures = 0;
  const int limit = static_cast<int>(max_steps_.value());
  for (int n = 0; n < limit; ++n) {
    if (cancelled()) return {false, "취소", placed()};
    // 다음 step 묻기 — 응답이 없으면 다시
    std::optional<srf::Json> answer;
    std::string error;
    for (int attempt = 1; attempt <= kCallTries && !cancelled(); ++attempt) {
      error.clear();
      answer = call(*vlm_step_, make({{"task", task}, {"history", history}}), kStepTimeout, error);
      if (answer && !(*answer)["ok"].as_bool()) {
        error = "vlm/step: " + (*answer)["error"].as_string("실패");
        answer.reset();
      }
      if (answer || error == "취소") break;
      if (attempt < kCallTries) {
        event("retry", "vlm/step 다시 (" + std::to_string(attempt) + "): " + error, make({{"task_index", static_cast<std::int64_t>(index)}}));
        std::this_thread::sleep_for(std::chrono::milliseconds(500 * attempt));
      }
    }
    if (!answer) return {false, error, placed()};
    const auto& steps = (*answer)["steps"].as_array();
    if (steps.empty()) return {false, "vlm/step 이 step 을 주지 않았다", placed()};
    srf::Json step = steps.front();
    if (auto bad = ai::check_step(step)) return {false, "vlm/step: " + *bad, placed()};
    const std::string source = (*answer)["source"].as_string();
    if (source == "rule_fallback") {
      event("fallback", "VLM 모델 답을 못 써서 규칙 정책으로: " + (*answer)["model_error"].as_string(),
            make({{"task_index", static_cast<std::int64_t>(index)}}));
    }
    const std::string name = step["step"].as_string();
    const std::size_t step_index = begin_step(index, step, source, node_of(name));
    report("step", make({{"task_index", static_cast<std::int64_t>(index)}, {"step_index", static_cast<std::int64_t>(step_index)},
                         {"step", step}, {"next", (*answer)["steps"]}, {"source", source}}));
    Outcome outcome;
    if (name == "done") {
      outcome = {true, {}, step};
    } else if (name == "fail") {
      outcome = {false, step["reason"].as_string("fail"), step};
    } else {
      outcome = run_step(step);
    }
    end_step(index, step_index, outcome);
    if (name == "done") {
      srf::Json detail = placed();
      detail["reason"] = step["reason"];
      std::int64_t total = 0;
      for (const auto& [bin, n] : detail["placed"].as_object()) {
        (void)bin;
        total += n.as_int();
      }
      bool failed_before = false;
      for (const auto& h : history.as_array()) failed_before = failed_before || !h["ok"].as_bool();
      // "더 없다" 가 성공이 되려면 실제로 한 일이 있거나 처음부터 할 게 없었어야 한다. 집기·넣기에 실패해 놓고
      // 물체를 못 찾는 건 끝난 게 아니다 (못 본 것일 수 있다) → 실패로 알려 사람이 확인하게 한다.
      if (step["reason"].as_string() == "absent" && total == 0 && failed_before) {
        return {false, "집기·넣기에 실패한 뒤 물체를 찾지 못했다 (넣은 것 0개) — 확인이 필요하다", detail};
      }
      detail["answer"] = total > 0 ? std::to_string(total) + "개를 분리수거함에 넣었어요"
                                    : step["reason"].as_string() == "absent" ? "처리할 물체가 없었어요" : "끝났어요";
      return {true, {}, detail};
    }
    if (name == "fail") return {false, "VLM: " + outcome.error, placed()};
    if (cancelled()) return {false, "취소", placed()};
    srf::Json entry = make({{"step", step}, {"ok", outcome.ok}});
    if (!outcome.ok) entry["error"] = outcome.error;
    history.push(std::move(entry));
    // 같은 step 이 연달아 실패하면 VLM 이 또 골라도 멈춘다
    const std::string sig = signature(step);
    same_failures = outcome.ok ? 0 : sig == last_signature ? same_failures + 1 : 1;
    last_signature = sig;
    if (!outcome.ok && same_failures < kSameStepFailures) {
      event("retry", ai::describe(step) + " 실패 (" + std::to_string(same_failures) + "/" + std::to_string(kSameStepFailures) +
                         "): " + outcome.error + " → 새 관측으로 다음 step",
            make({{"task_index", static_cast<std::int64_t>(index)}}));
    }
    if (same_failures >= kSameStepFailures) {
      event("guard", ai::describe(step) + " 이 " + std::to_string(kSameStepFailures) + "번 연달아 실패 → task 중단",
            make({{"task_index", static_cast<std::int64_t>(index)}}));
      return {false, name + " 이 " + std::to_string(kSameStepFailures) + "번 연달아 실패: " + outcome.error, placed()};
    }
  }
  return {false, "step 상한 (" + std::to_string(limit) + ") 에 닿았다", placed()};
}

Coordinator::Outcome Coordinator::run_direct(const srf::Json& task) {
  const std::string name = task["task"].as_string();
  if (name == "stop") {
    halt();  // 하던 job 은 이 문장이 들어올 때 이미 취소됐다
    return {true, {}, make({{"answer", "멈췄어요"}})};
  }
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

// ---------------------------------------------------------------- 기록 · 보고

std::size_t Coordinator::begin_step(std::size_t task, srf::Json step, const std::string& source, const std::string& node) {
  std::size_t index = 0;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    auto& steps = tasks_[task].steps;
    StepRecord record;
    record.step = std::move(step);
    record.source = source;
    record.node = node;
    record.started = wall_time();
    if (!steps.empty() && signature(steps.back().step) == signature(record.step)) record.attempt = steps.back().attempt + 1;
    steps.push_back(std::move(record));
    index = steps.size() - 1;
  }
  publish_job();
  return index;
}

void Coordinator::end_step(std::size_t task, std::size_t index, const Outcome& outcome) {
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    auto& record = tasks_[task].steps[index];
    record.state = outcome.ok ? "done" : cancelled() ? "cancelled" : "failed";
    record.result = outcome.ok ? outcome.detail : make({{"error", outcome.error}});
    record.finished = wall_time();
  }
  publish_job();
}

void Coordinator::event(const std::string& kind, const std::string& message, srf::Json extra) {
  srf::Json item = extra.is_object() ? std::move(extra) : srf::Json::object();
  item["t"] = wall_time();
  item["kind"] = kind;
  item["message"] = message;
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (current_task_ && !item.contains("task_index")) item["task_index"] = static_cast<std::int64_t>(*current_task_);
    item["plan"] = static_cast<std::int64_t>(plans_.empty() ? 0 : plans_.size() - 1);
    events_.push_back(item);
    if (events_.size() > kEvents) events_.erase(events_.begin());
  }
  publish_job();
  report("event", item);
}

// 트리: job → 계획 → task → step. 같은 step 이 연달아 여러 번이면 한 노드 아래 시도 노드로, 이벤트는 일어난 task 아래에 시간순으로.
//   노드: {"id","kind":job|plan|task|step|attempt|event,"text","state","node"?,"source"?,"attempt"?,"started"?,"finished"?,"detail"?,"children":[]}
srf::Json Coordinator::tree_json() const {
  const auto node = [](const std::string& id, const char* kind, const std::string& text, const std::string& state) {
    srf::Json out = make({{"id", id}, {"kind", kind}, {"text", text}, {"state", state}});
    out["children"] = srf::Json::array();
    return out;
  };
  const auto step_node = [&](const std::string& id, const char* kind, const StepRecord& s) {
    srf::Json out = node(id, kind, ai::describe(s.step), s.state);
    out["node"] = s.node;
    out["source"] = s.source;
    out["attempt"] = s.attempt;
    out["started"] = s.started;
    if (s.finished > 0.0) out["finished"] = s.finished;
    if (!s.progress.is_null()) out["progress"] = s.progress;
    if (!s.result.is_null()) out["detail"] = s.result;
    return out;
  };
  srf::Json root = node("job", "job", text_, job_state_);
  root["started"] = job_started_;
  if (job_finished_ > 0.0) root["finished"] = job_finished_;
  if (!job_error_.empty()) root["detail"] = job_error_;
  for (std::size_t pi = 0; pi < plans_.size(); ++pi) {
    const std::string pid = "p" + std::to_string(pi);
    const auto& plan = plans_[pi];
    srf::Json p = node(pid, "plan", plan.origin == "plan" ? "계획 (LLM " + plan.model + ")" : "재계획 " + plan.origin.substr(6) + " (LLM " + plan.model + ")", "pending");
    p["started"] = plan.started;
    if (!plan.reason.empty()) p["detail"] = "이유: " + plan.reason;
    bool any_running = false, any_failed = false, all_done = true, any = false, all_replaced = true;
    for (std::size_t ti = 0; ti < tasks_.size(); ++ti) {
      const auto& t = tasks_[ti];
      if (t.plan != static_cast<int>(pi)) continue;
      any = true;
      const std::string tid = pid + ".t" + std::to_string(ti);
      srf::Json tn = node(tid, "task", ai::describe(t.task), t.state);
      if (t.started > 0.0) tn["started"] = t.started;
      if (t.finished > 0.0) tn["finished"] = t.finished;
      if (!t.error.empty()) tn["detail"] = t.error;
      else if (t.detail.is_object() && !t.detail["answer"].as_string().empty()) tn["detail"] = t.detail["answer"];
      // 시간순 병합: step 그룹과 이벤트
      std::vector<std::pair<double, srf::Json>> items;
      for (std::size_t si = 0; si < t.steps.size();) {
        std::size_t end = si + 1;
        while (end < t.steps.size() && signature(t.steps[end].step) == signature(t.steps[si].step)) ++end;
        const std::string sid = tid + ".s" + std::to_string(si);
        srf::Json group = step_node(sid, "step", t.steps[end - 1]);  // 그룹의 상태·진행은 마지막 시도
        if (end - si > 1) {
          group["attempt"] = static_cast<std::int64_t>(end - si);
          for (std::size_t k = si; k < end; ++k) {
            group["children"].push(step_node(sid + ".a" + std::to_string(k - si + 1), "attempt", t.steps[k]));
          }
        }
        items.emplace_back(t.steps[si].started, std::move(group));
        si = end;
      }
      for (std::size_t ei = 0; ei < events_.size(); ++ei) {
        const auto& e = events_[ei];
        if (e["task_index"].as_int(-1) != static_cast<std::int64_t>(ti) || e["kind"].as_string() == "plan") continue;
        srf::Json en = node(tid + ".e" + std::to_string(ei), "event", e["message"].as_string(), e["kind"].as_string());
        en["started"] = e["t"];
        items.emplace_back(e["t"].as_double(), std::move(en));
      }
      std::stable_sort(items.begin(), items.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
      for (auto& item : items) tn["children"].push(std::move(item.second));
      any_running = any_running || t.state == "running";
      any_failed = any_failed || t.state == "failed";
      all_done = all_done && t.state == "done";
      all_replaced = all_replaced && t.state == "replaced";
      p["children"].push(std::move(tn));
    }
    // 계획 단계의 이벤트 (task 에 속하지 않는 것: LLM 재시도·거부·재계획 이유)
    for (std::size_t ei = 0; ei < events_.size(); ++ei) {
      const auto& e = events_[ei];
      if (e.contains("task_index") || e["plan"].as_int(0) != static_cast<std::int64_t>(pi) || e["kind"].as_string() == "plan") continue;
      p["children"].push(node(pid + ".e" + std::to_string(ei), "event", e["message"].as_string(), e["kind"].as_string()));
    }
    p["state"] = !any ? job_state_ : any_running ? "running" : all_replaced ? "replaced" : any_failed ? "failed" : all_done ? "done" : "pending";
    root["children"].push(std::move(p));
  }
  return root;
}

srf::Json Coordinator::job_json() const {
  srf::Json tasks = srf::Json::array();
  srf::Json active;
  for (std::size_t ti = 0; ti < tasks_.size(); ++ti) {
    const auto& t = tasks_[ti];
    srf::Json steps = srf::Json::array();
    for (const auto& s : t.steps) {
      srf::Json item = make({{"step", s.step}, {"text", ai::describe(s.step)}, {"state", s.state}, {"source", s.source},
                             {"node", s.node}, {"attempt", s.attempt}, {"started", s.started}});
      if (s.finished > 0.0) item["finished"] = s.finished;
      if (!s.progress.is_null()) item["progress"] = s.progress;
      if (!s.result.is_null()) item["result"] = s.result;
      if (s.state == "running") active = make({{"task_index", static_cast<std::int64_t>(ti)}, {"node", s.node},
                                                {"step", ai::describe(s.step)}, {"since", s.started}, {"progress", s.progress}});
      steps.push(std::move(item));
    }
    srf::Json item = make({{"task", t.task}, {"text", ai::describe(t.task)}, {"state", t.state}, {"origin", t.origin},
                           {"steps", steps}});
    if (t.started > 0.0) item["started"] = t.started;
    if (t.finished > 0.0) item["finished"] = t.finished;
    if (!t.error.empty()) item["error"] = t.error;
    if (!t.detail.is_null()) item["detail"] = t.detail;
    tasks.push(std::move(item));
  }
  srf::Json events = srf::Json::array();
  for (const auto& e : events_) events.push(e);
  srf::Json out = make({{"goal_id", goal_id_}, {"text", text_}, {"state", job_state_}, {"model", model_}, {"tasks", tasks},
                        {"replans", replans_}, {"events", events}, {"started", job_started_}});
  if (job_finished_ > 0.0) out["finished"] = job_finished_;
  out["tree"] = tree_json();
  if (!active.is_null()) out["active"] = active;
  if (!answer_.empty()) out["answer"] = answer_;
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
    // 지금 일하는 step 의 진행으로도 남긴다 (job 화면)
    if (stage == "progress" && current_task_ && !tasks_[*current_task_].steps.empty() &&
        tasks_[*current_task_].steps.back().state == "running") {
      srf::Json progress = out;
      progress["t"] = wall_time();
      tasks_[*current_task_].steps.back().progress = std::move(progress);
    }
  }
  if (stage == "progress") publish_job();
  if (handle != nullptr) handle->publish_feedback(srf::msgs::String{out.dump()});
  out["goal_id"] = goal_id;
  out["text"] = text;
  publish<srf::msgs::String>("coordinator/status", srf::msgs::String{out.dump()});
}

void Coordinator::notify(const std::string& message, const std::string& melody) {
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    events_.push_back(make({{"t", wall_time()}, {"kind", "notice"}, {"message", message}}));
  }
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
