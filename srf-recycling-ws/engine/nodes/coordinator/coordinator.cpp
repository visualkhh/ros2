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
constexpr std::size_t kMaxJobs = 4;     // 동시에 실행하는 job 수 (서버 워커 수). 넘으면 먼저 끝나는 것을 기다린다
constexpr std::size_t kRecentJobs = 8;  // coordinator/job 에 남겨 두는 끝난 job 수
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

// task 목록이 쓰는 자원 전부
std::set<std::string> resources_of(const srf::Json& tasks) {
  std::set<std::string> out;
  for (const auto& t : tasks.as_array()) {
    const auto one = ai::resources(t);
    out.insert(one.begin(), one.end());
  }
  return out;
}

// step 을 실행하는 노드
std::string node_of(const std::string& name) {
  if (name == "navigate" || name == "go_to") return "nav2";
  if (name == "pick" || name == "place" || name == "press") return "vla";
  if (name == "turn" || name == "drive" || name == "dance") return "base";
  if (name == "arm_preset" || name == "look") return "moveit";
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
      parallel_tasks_(declare_parameter<bool>("parallel_tasks", false)),
      explore_max_seconds_(declare_parameter<double>("explore.max_seconds", 600.0, [](double v) { return v > 0.0; })),
      explore_observe_period_(declare_parameter<double>("explore.observe_period", 3.0, [](double v) { return v > 0.0; })) {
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

  // 새 job 이 와도 하던 job 을 바로 취소하지 않는다. 계획이 나온 뒤 쓸 자원(바퀴·팔·부저)이 하던 job 과 겹칠 때만
  // 그 job 을 취소(선점)하고, 안 겹치면 동시에 한다 (claim). 동시에 kMaxJobs 개까지. 즉시 정지는 coordinator/stop (화면의 비상 정지).
  server_ = std::make_unique<TaskServer>(
      context, "coordinator/task", [this](TaskHandle& handle) { return execute(handle); }, TaskServer::GoalCallback{}, kMaxJobs);
  preview_server_ = std::make_unique<TaskServer>(context, "coordinator/preview",
                                                 [this](TaskHandle& handle) { return preview(handle); });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "coordinator/stop", [this](const srf::msgs::TriggerRequest&) {
        emergency_stop();
        return srf::msgs::TriggerResponse{true, "stopped"};
      });
  logger().info("Coordinator: ready (action=coordinator/task|preview, service=coordinator/stop, topic=coordinator/job, jobs<=%zu)", kMaxJobs);
}

Coordinator::~Coordinator() {
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    for (auto& job : jobs_) job->cancel.store(true);
  }
  server_.reset();
  preview_server_.reset();
  shutdown();
}

// 하던 job 을 전부 취소하고 모든 동작을 멈춘다 (비상 정지)
void Coordinator::emergency_stop() {
  std::vector<std::shared_ptr<Job>> running;
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    for (auto& job : jobs_) {
      if (!job->finished_flag) running.push_back(job);
    }
  }
  for (auto& job : running) {
    {
      std::lock_guard<std::mutex> lock(job->mutex);
      if (job->handle != nullptr) job->handle->request_cancel();
    }
    cancel_job(*job);
  }
  halt();
}

// 이 job 만 취소한다: 취소 플래그 + 진행 중인 하위 goal 취소. (바퀴 정지는 부르는 쪽이 — 쥔 자원이 바퀴일 때만)
void Coordinator::cancel_job(Job& job) {
  job.cancel.store(true);
  std::map<std::string, std::function<void()>> pending;
  {
    std::lock_guard<std::mutex> lock(job.cancels_mutex);
    pending = job.cancels;
  }
  for (auto& [id, cancel] : pending) {
    (void)id;
    cancel();
  }
  jobs_cv_.notify_all();
}

std::shared_ptr<Coordinator::Job> Coordinator::start_job(TaskHandle& handle) {
  auto job = std::make_shared<Job>();
  job->handle = &handle;
  job->goal_id = handle.goal_id();
  job->text = srf::strings::trim(handle.goal().data);
  job->started = wall_time();
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    job->front_baseline = parsed(robot_context_)["lidar"]["front"].as_double(0.0);
  }
  std::lock_guard<std::mutex> lock(jobs_mutex_);
  jobs_.push_back(job);
  std::size_t finished = 0;
  for (const auto& j : jobs_) finished += j->finished_flag ? 1 : 0;
  for (auto it = jobs_.begin(); it != jobs_.end() && finished > kRecentJobs;) {
    if ((*it)->finished_flag) {
      it = jobs_.erase(it);
      --finished;
    } else {
      ++it;
    }
  }
  return job;
}

// 계획이 나온 뒤: 이 job 이 쓸 자원을 쥔다. 겹치는 자원을 쥔 다른 job 은 취소(선점)하고 그것이 놓을 때까지 기다린다.
// 안 겹치면 바로 쥔다 — 그것이 병렬이다. 기다리는 동안 이 job 이 취소되면 false.
bool Coordinator::claim(Job& job, const std::set<std::string>& want) {
  if (want.empty()) return !cancelled(job);
  std::set<const Job*> preempted;  // 이미 멈추라고 한 job (다시 알리지 않는다)
  while (!cancelled(job)) {
    std::vector<std::shared_ptr<Job>> victims;
    bool moving = false;
    {
      std::lock_guard<std::mutex> lock(jobs_mutex_);
      for (auto& other : jobs_) {
        if (other.get() == &job || other->finished_flag || !ai::conflicts(want, other->resources)) continue;
        victims.push_back(other);
        moving = moving || other->resources.count("base") != 0 || other->resources.count("arm") != 0;
      }
      if (victims.empty()) {  // 겹치는 것이 없다: 지금 쥔다 (찾은 것과 같은 잠금 안에서 → 틈이 없다)
        job.resources.insert(want.begin(), want.end());
        return true;
      }
    }
    for (auto& victim : victims) {
      if (!preempted.insert(victim.get()).second) continue;
      event(job, "notice", "하던 일을 멈춘다 (자원이 겹친다): " + victim->text);
      {
        std::lock_guard<std::mutex> lock(victim->mutex);
        if (victim->handle != nullptr) victim->handle->request_cancel();
      }
      cancel_job(*victim);
      if (moving) halt();
    }
    std::unique_lock<std::mutex> lock(jobs_mutex_);
    jobs_cv_.wait_for(lock, std::chrono::milliseconds(100));
  }
  return false;
}

void Coordinator::finish_job(Job& job) {
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    job.resources.clear();
    job.finished_flag = true;
  }
  jobs_cv_.notify_all();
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
  const std::shared_ptr<Job> job_ptr = start_job(handle);  // 이 job 만의 상태 (다른 job 과 무관)
  Job& job = *job_ptr;
  const std::string text = job.text;
  // 취소 요청을 이 job 의 하던 동작에도 전한다 (하위 goal 취소). 바퀴·팔을 쥐고 있었으면 멈춘다 — 다른 job 의 동작은 건드리지 않는다.
  std::atomic<bool> finished{false};
  std::thread watcher([&] {
    while (!finished.load()) {
      if (handle.is_cancel_requested() && !job.cancel.load()) {
        cancel_job(job);
        bool moving = false;
        {
          std::lock_guard<std::mutex> lock(jobs_mutex_);
          moving = job.resources.count("base") != 0 || job.resources.count("arm") != 0;
        }
        if (moving) halt();
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
  publish_job();
  report(job, "planning", make({{"text", text}}));
  const auto stop = [&handle, &job] { return handle.is_cancel_requested() || cancelled(job); };

  std::string model, error;
  const auto tasks = text.empty() ? std::nullopt : plan(job, text, model, error, stop);
  if (text.empty()) error = "빈 명령";
  bool failed = !tasks.has_value();
  bool recovered = false;  // 실패한 task 가 있었지만 다시 세운 계획이 끝까지 됐다
  // 계획이 나왔으니 쓸 자원을 쥔다: 하던 job 과 안 겹치면 동시에 하고, 겹치면 그 job 을 멈추고 한다.
  if (tasks && !claim(job, resources_of(*tasks))) {
    failed = true;
    error = "취소";
  } else if (tasks) {
    {
      std::lock_guard<std::mutex> lock(job.mutex);
      job.model = model;
      job.state = "running";
      PlanRecord first;
      first.model = model;
      first.started = job.started;
      job.plans.push_back(first);
      for (const auto& t : tasks->as_array()) {
        TaskRecord record;
        record.task = t;
        record.plan = 0;
        job.tasks.push_back(std::move(record));
      }
    }
    event(job, "plan", "task " + std::to_string(tasks->as_array().size()) + "개", make({{"tasks", *tasks}}));
    report(job, "planned", make({{"tasks", *tasks}, {"model", model}}));
    std::size_t index = 0;
    std::optional<std::size_t> recovery_from;  // 마지막 재계획의 첫 task
    while (!cancelled(job) && !handle.is_cancel_requested()) {
      std::size_t count = 0;
      {
        std::lock_guard<std::mutex> lock(job.mutex);
        count = job.tasks.size();
      }
      if (index >= count) break;
      // 남은 task 가 둘 이상이고 서로 자원이 안 겹치면 동시에 한다 (한 문장 안의 무관한 일). 아니면 하나씩.
      const std::size_t together = parallel_tasks_.value() ? independent_tail(job, index) : 1;
      const Outcome outcome = together > 1 ? run_group(job, index, together) : run_task(job, index);
      if (outcome.ok) {
        index += together > 1 ? together : 1;
        continue;
      }
      if (cancelled(job) || handle.is_cancel_requested()) break;
      failed = true;
      error = outcome.error;
      std::size_t failed_at = index;  // 묶음이면 실제로 실패한 첫 task
      if (together > 1) {
        std::lock_guard<std::mutex> lock(job.mutex);
        for (std::size_t i = index; i < index + together; ++i) {
          if (job.tasks[i].state == "failed") {
            failed_at = i;
            break;
          }
        }
      }
      if (job.replans >= static_cast<int>(max_replans_.value())) {
        event(job, "error", "다시 계획할 수 있는 횟수(" + std::to_string(job.replans) + ")를 다 썼다: " + error);
        break;
      }
      // 다시 계획: 지금까지 한 것 · 실패 이유 · 남은 것 → LLM 이 여기서부터
      srf::Json progress;
      {
        std::lock_guard<std::mutex> lock(job.mutex);
        ++job.replans;
        progress = progress_for(job, failed_at, error);
      }
      event(job, "replan", "#" + std::to_string(job.replans) + " " + error, make({{"progress", progress}}));
      std::string replan_error;
      const auto next = plan(job, text, model, replan_error, stop, progress);
      if (!next) {
        event(job, "error", "다시 계획 실패: " + replan_error);
        break;
      }
      if (!claim(job, resources_of(*next))) {  // 새 계획이 더 쓸 자원이 있으면 쥔다 (취소되면 끝)
        error = "취소";
        break;
      }
      {
        std::lock_guard<std::mutex> lock(job.mutex);
        for (std::size_t i = failed_at + 1; i < job.tasks.size(); ++i) {
          if (job.tasks[i].state == "pending") job.tasks[i].state = "replaced";
        }
        index = job.tasks.size();
        PlanRecord again;
        again.origin = "replan#" + std::to_string(job.replans);
        again.reason = error;
        again.model = model;
        again.started = wall_time();
        job.plans.push_back(again);
        for (const auto& t : next->as_array()) {
          TaskRecord record;
          record.task = t;
          record.plan = static_cast<int>(job.plans.size()) - 1;
          record.origin = again.origin;
          job.tasks.push_back(std::move(record));
        }
      }
      recovery_from = index;
      failed = false;
      error.clear();
      publish_job();
      report(job, "planned", make({{"tasks", *next}, {"replan", job.replans}}));
    }
    // 다시 세운 계획이 다 됐고, 말로만 답한 게 아니면 회복
    if (!failed && recovery_from) {
      std::lock_guard<std::mutex> lock(job.mutex);
      bool acted = false, all_done = true;
      for (std::size_t i = *recovery_from; i < job.tasks.size(); ++i) {
        acted = acted || job.tasks[i].task["task"].as_string() != "reply";
        all_done = all_done && job.tasks[i].state == "done";
      }
      recovered = acted && all_done;
      if (!recovered) {
        failed = true;
        for (const auto& t : job.tasks) {
          if (t.state == "failed" && error.empty()) error = t.error;
        }
      }
    }
  }
  finished.store(true);
  watcher.join();

  const bool was_cancelled = handle.is_cancel_requested() || (cancelled(job) && error == "취소");
  const std::string state = was_cancelled ? "cancelled" : failed ? "failed" : "done";
  srf::Json summary = make({{"text", text}, {"state", state}});
  std::string answer;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    job.state = state;
    job.finished = wall_time();
    job.error = state == "done" ? std::string{} : error.empty() ? std::string(was_cancelled ? "취소" : "실패") : error;
    job.running_tasks.clear();
    srf::Json done = srf::Json::array();
    for (auto& t : job.tasks) {
      if (t.state == "pending") t.state = "skipped";
      if (t.state == "running") t.state = state == "cancelled" ? "cancelled" : "failed";
      const std::string said = t.detail["answer"].as_string();
      if (!said.empty()) answer += (answer.empty() ? "" : "\n") + said;
      done.push(make({{"task", ai::describe(t.task)}, {"state", t.state}, {"error", t.error}}));
    }
    job.answer = answer;
    summary["tasks"] = done;
    if (recovered) summary["recovered"] = true;
    if (!job.error.empty()) summary["error"] = job.error;
  }
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    past_jobs_.push_back(summary);
    while (past_jobs_.size() > kJobMemory) past_jobs_.pop_front();
  }
  finish_job(job);  // 쥐었던 자원을 놓는다 → 이 job 을 선점하려고 기다리던 job 이 시작한다
  publish_job();
  srf::Json final = make({{"ok", state == "done"}, {"answer", answer}, {"recovered", recovered}, {"job", job_json(job)}});
  if (state != "done") final["error"] = job.error;
  report(job, state, final, true);
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    job.handle = nullptr;  // handle 은 이 함수가 끝나면 사라진다
  }
  final["stage"] = state;
  return srf::msgs::String{final.dump()};
}

srf::msgs::String Coordinator::preview(TaskHandle& handle) {
  handle.publish_feedback(srf::msgs::String{R"({"stage":"planning"})"});
  Job scratch;  // 미리 보기는 job 이 아니다 (등록하지 않는다 — 화면의 job 목록에 안 나온다)
  scratch.handle = &handle;
  scratch.goal_id = handle.goal_id();
  scratch.text = srf::strings::trim(handle.goal().data);
  std::string model, error;
  const auto tasks = plan(scratch, scratch.text, model, error, [&handle] { return handle.is_cancel_requested(); });
  {
    std::lock_guard<std::mutex> lock(scratch.mutex);
    scratch.handle = nullptr;
  }
  if (!tasks) return srf::msgs::String{make({{"ok", false}, {"error", error}}).dump()};
  return srf::msgs::String{make({{"ok", true}, {"tasks", *tasks}, {"model", model}}).dump()};
}

// llm/plan: 응답이 없으면 다시 (kCallTries), 답이 어휘 밖이면 이유를 붙여 다시
std::optional<srf::Json> Coordinator::plan(Job& job, const std::string& text, std::string& model, std::string& error,
                                           const std::function<bool()>& stop, const srf::Json& progress) {
  srf::Json goal = make({{"text", text}});
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    goal["history"] = srf::Json::array();
    for (const auto& past : past_jobs_) goal["history"].push(past);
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
    const auto answer = call(job, *llm_plan_, goal, kPlanTimeout, call_error, [this, &job](const srf::Json& feedback) {
      report(job, "planning", feedback.is_object() ? feedback : srf::Json::object());
    });
    if (!answer || !(*answer)["ok"].as_bool()) {
      const std::string why = !answer ? call_error : "llm: " + (*answer)["error"].as_string("실패");
      if (call_error == "취소" || ++failures >= kCallTries) {
        error = why;
        return std::nullopt;
      }
      event(job, "retry", "llm/plan 다시 (" + std::to_string(failures) + "): " + why);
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
    if (problem.empty()) {
      // 작은 LLM 은 "분리수거해" 에도 target=can 을 고르곤 한다: 문장에 종류 말이 없으면 전부 (all)
      static const char* kKinds[] = {"캔", "can", "페트", "pet", "병", "bottle", "종이", "paper", "우유", "팩"};
      bool named = false;
      for (const char* k : kKinds) named = named || text.find(k) != std::string::npos;
      srf::Json fixed = srf::Json::array();
      for (srf::Json t : tasks.as_array()) {
        if (!named && t["task"].as_string() == "sort") t["target"] = "all";
        fixed.push(std::move(t));
      }
      return fixed;
    }
    if (++rejections >= 2) break;
    goal["rejected"] = make({{"tasks", tasks}, {"reason", problem}});
    event(job, "retry", "LLM 답 거부, 이유를 붙여 다시: " + problem);
    report(job, "planning", make({{"rejected", problem}}));
  }
  error = "LLM 계획을 받을 수 없다: " + problem;
  return std::nullopt;
}

// 재계획 입력: 끝낸 task · 실패한 task(이유·마지막 step 들) · 아직 안 한 task
srf::Json Coordinator::progress_for(const Job& job, std::size_t failed_index, const std::string& error) const {
  srf::Json done = srf::Json::array(), remaining = srf::Json::array();
  for (std::size_t i = 0; i < job.tasks.size(); ++i) {
    if (job.tasks[i].state == "done") done.push(ai::describe(job.tasks[i].task));
    if (i > failed_index && job.tasks[i].state == "pending") remaining.push(job.tasks[i].task);
  }
  srf::Json failed = make({{"task", job.tasks[failed_index].task}, {"error", error}});
  srf::Json steps = srf::Json::array();
  const auto& list = job.tasks[failed_index].steps;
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
      // 회수통 (drop) 은 접근 자세를 지도에 적지 않고 계산한다: bin_can_approach 도 아는 장소다
      if (m.kind == "drop" && m.name + "_approach" == place) return std::nullopt;
      known += (known.empty() ? "" : ", ") + m.name;
      if (m.kind == "drop") known += ", " + m.name + "_approach";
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

std::size_t Coordinator::independent_tail(const Job& job, std::size_t first) {
  std::lock_guard<std::mutex> lock(job.mutex);
  const std::size_t n = job.tasks.size();
  if (first + 1 >= n) return 1;
  std::set<std::string> used;
  for (std::size_t i = first; i < n; ++i) {
    const auto want = ai::resources(job.tasks[i].task);
    if (ai::conflicts(used, want)) return 1;
    used.insert(want.begin(), want.end());
  }
  return n - first;
}

// 서로 무관한 task 들을 동시에. 각자 따로 끝난다 — 하나가 실패해도 나머지를 멈추지 않는다 (취소·정지만 모두에게).
// 전체 결과: 모두 성공이어야 성공, 실패면 처음 실패한 이유.
Coordinator::Outcome Coordinator::run_group(Job& job, std::size_t first, std::size_t count) {
  std::string names;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    for (std::size_t i = first; i < first + count; ++i) {
      job.tasks[i].group = static_cast<int>(first);
      names += (names.empty() ? "" : " ∥ ") + ai::describe(job.tasks[i].task);
    }
  }
  event(job, "notice", "무관한 일이라 동시에 한다: " + names);
  std::vector<Outcome> outcomes(count);
  std::vector<std::thread> threads;
  for (std::size_t i = 0; i < count; ++i) {
    threads.emplace_back([this, &job, &outcomes, first, i] { outcomes[i] = run_task(job, first + i); });
  }
  for (auto& thread : threads) thread.join();
  Outcome all{true, {}, {}};
  for (const auto& outcome : outcomes) {
    if (!outcome.ok && all.ok) all = {false, outcome.error, {}};
  }
  return all;
}

Coordinator::Outcome Coordinator::run_task(Job& job, std::size_t index) {
  srf::Json task;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    task = job.tasks[index].task;
    job.tasks[index].state = "running";
    job.tasks[index].started = wall_time();
    job.running_tasks.insert(index);  // 이벤트·진행이 어느 task 것인지 (병렬이면 스레드마다)
    job.task_of[std::this_thread::get_id()] = index;
  }
  publish_job();
  report(job, "task", make({{"index", static_cast<std::int64_t>(index)}, {"task", task}}));
  const srf::Json* spec = ai::find_task(task["task"].as_string());
  const bool vision = spec != nullptr && (*spec)["kind"].as_string() == "vision";
  Outcome outcome;
  if (vision) {
    outcome = run_vision(job, index);
  } else {
    // direct task 도 step 한 칸으로 기록한다 (어느 노드가 일하는지·진행이 화면에 보이게)
    const std::string name = task["task"].as_string();
    const std::size_t step = begin_step(job, index, task, "direct", node_of(name));
    outcome = run_direct(job, task);
    end_step(job, index, step, outcome);
  }
  if (!outcome.ok && cancelled(job)) outcome.error = "취소";
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    auto& record = job.tasks[index];
    record.state = outcome.ok ? "done" : cancelled(job) ? "cancelled" : "failed";
    record.error = outcome.error;
    if (!outcome.detail.is_null()) record.detail = outcome.detail;
    record.finished = wall_time();
    job.running_tasks.erase(index);
    job.task_of.erase(std::this_thread::get_id());
  }
  publish_job();
  if (!outcome.ok && !cancelled(job)) {
    event(job, "error", ai::describe(task) + " 실패: " + outcome.error, make({{"task_index", static_cast<std::int64_t>(index)}}));
    if (vision) notify(job, ai::describe(task) + " 실패: " + outcome.error, "alarm");
  }
  return outcome;
}

// vision task: 반복 { vlm/step → 첫 step 실행 → 결과를 이력에 } — done/fail step 이 나오면 끝
Coordinator::Outcome Coordinator::run_vision(Job& job, std::size_t index) {
  srf::Json task;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    task = job.tasks[index].task;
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
    if (cancelled(job)) return {false, "취소", placed()};
    // 다음 step 묻기 — 응답이 없으면 다시
    std::optional<srf::Json> answer;
    std::string error;
    for (int attempt = 1; attempt <= kCallTries && !cancelled(job); ++attempt) {
      error.clear();
      answer = call(job, *vlm_step_, make({{"task", task}, {"history", history}}), kStepTimeout, error);
      if (answer && !(*answer)["ok"].as_bool()) {
        error = "vlm/step: " + (*answer)["error"].as_string("실패");
        answer.reset();
      }
      if (answer || error == "취소") break;
      if (attempt < kCallTries) {
        event(job, "retry", "vlm/step 다시 (" + std::to_string(attempt) + "): " + error, make({{"task_index", static_cast<std::int64_t>(index)}}));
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
      event(job, "fallback", "VLM 모델 답을 못 써서 규칙 정책으로: " + (*answer)["model_error"].as_string(),
            make({{"task_index", static_cast<std::int64_t>(index)}}));
    }
    const std::string name = step["step"].as_string();
    const std::size_t step_index = begin_step(job, index, step, source, node_of(name));
    report(job, "step", make({{"task_index", static_cast<std::int64_t>(index)}, {"step_index", static_cast<std::int64_t>(step_index)},
                         {"step", step}, {"next", (*answer)["steps"]}, {"source", source}}));
    Outcome outcome;
    if (name == "done") {
      outcome = {true, {}, step};
    } else if (name == "fail") {
      outcome = {false, step["reason"].as_string("fail"), step};
    } else {
      outcome = run_step(job, step);
    }
    end_step(job, index, step_index, outcome);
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
    if (cancelled(job)) return {false, "취소", placed()};
    srf::Json entry = make({{"step", step}, {"ok", outcome.ok}});
    if (!outcome.ok) entry["error"] = outcome.error;
    history.push(std::move(entry));
    // 같은 step 이 연달아 실패하면 VLM 이 또 골라도 멈춘다
    const std::string sig = signature(step);
    same_failures = outcome.ok ? 0 : sig == last_signature ? same_failures + 1 : 1;
    last_signature = sig;
    if (!outcome.ok && same_failures < kSameStepFailures) {
      event(job, "retry", ai::describe(step) + " 실패 (" + std::to_string(same_failures) + "/" + std::to_string(kSameStepFailures) +
                         "): " + outcome.error + " → 새 관측으로 다음 step",
            make({{"task_index", static_cast<std::int64_t>(index)}}));
    }
    if (same_failures >= kSameStepFailures) {
      event(job, "guard", ai::describe(step) + " 이 " + std::to_string(kSameStepFailures) + "번 연달아 실패 → task 중단",
            make({{"task_index", static_cast<std::int64_t>(index)}}));
      return {false, name + " 이 " + std::to_string(kSameStepFailures) + "번 연달아 실패: " + outcome.error, placed()};
    }
  }
  return {false, "step 상한 (" + std::to_string(limit) + ") 에 닿았다", placed()};
}

Coordinator::Outcome Coordinator::run_direct(Job& job, const srf::Json& task) {
  const std::string name = task["task"].as_string();
  if (name == "stop") {
    halt();  // 하던 job 은 이 문장이 들어올 때 이미 취소됐다
    return {true, {}, make({{"answer", "멈췄어요"}})};
  }
  if (name == "reply") return {true, {}, make({{"answer", task["text"]}})};
  if (name == "go_to") return go_to(job, task["place"].as_string());
  if (name == "remember_place") return remember_place(job, task["name"].as_string(), task["role"].as_string("place"));
  if (name == "save_map") return save_map(job, task["name"].as_string());
  if (name == "explore") return explore(job);
  if (name == "drive") return drive(job, task);
  if (name == "arm_preset") return arm_preset(job, task["preset"].as_string());
  if (name == "buzzer") return buzzer(job, task["melody"].as_string());
  if (name == "dance") return dance(job, task["style"].as_string("dance"));
  if (name == "hide" || name == "approach") return nav_behavior(job, name);
  if (name.rfind("schedule_", 0) == 0) return schedule(job, task);
  return {false, "실행할 수 없는 task: " + name, {}};
}

Coordinator::Outcome Coordinator::run_step(Job& job, const srf::Json& step) {
  const std::string name = step["step"].as_string();
  if (name == "navigate") return navigate(job, step["marker"].as_string());
  if (name == "pick" || name == "place" || name == "press") return vla(job, step);
  if (name == "turn") return move_base(job, 0.0, step["degrees"].as_double());
  if (name == "drive") return move_base(job, std::clamp(step["meters"].as_double(), -1.0, 1.0), 0.0);
  if (name == "look") return step["pose"].as_string() == "tilt" ? tilt_wrist(job, step["degrees"].as_double()) : look_floor(job);
  if (name == "wait") return wait(job, step["seconds"].as_double(1.0));
  return {false, "실행할 수 없는 step: " + name, {}};
}

// ---------------------------------------------------------------- 기록 · 보고

std::size_t Coordinator::begin_step(Job& job, std::size_t task, srf::Json step, const std::string& source, const std::string& node) {
  std::size_t index = 0;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    auto& steps = job.tasks[task].steps;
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

void Coordinator::end_step(Job& job, std::size_t task, std::size_t index, const Outcome& outcome) {
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    auto& record = job.tasks[task].steps[index];
    record.state = outcome.ok ? "done" : cancelled(job) ? "cancelled" : "failed";
    record.result = outcome.ok ? outcome.detail : make({{"error", outcome.error}});
    record.finished = wall_time();
  }
  publish_job();
}

void Coordinator::event(Job& job, const std::string& kind, const std::string& message, srf::Json extra) {
  srf::Json item = extra.is_object() ? std::move(extra) : srf::Json::object();
  item["t"] = wall_time();
  item["kind"] = kind;
  item["message"] = message;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    if (const auto task = job.current_task(); task && !item.contains("task_index")) item["task_index"] = static_cast<std::int64_t>(*task);
    item["plan"] = static_cast<std::int64_t>(job.plans.empty() ? 0 : job.plans.size() - 1);
    job.events.push_back(item);
    if (job.events.size() > kEvents) job.events.erase(job.events.begin());
  }
  publish_job();
  report(job, "event", item);
}

// 실행 기록: Work 하나 = {"id","type":job|plan|task|step,"name","state","input"?,"node"?,"source"?,"attempt"?,"started"?,"finished"?,
//   "progress"?,"detail"?,"events":[{"t","kind","message"}],"work"?}.
// 순차는 work 안에 다음 Work 가 이어지는 계층이다: job → 계획 → task → step(시도마다 하나) … → 재계획 → …
// work 가 배열이면 병렬이다 (아직 만들지 않는다).
srf::Json Coordinator::work_json(const Job& job) const {
  const auto work = [](const std::string& id, const char* type, const std::string& name, const std::string& state) {
    srf::Json out = make({{"id", id}, {"type", type}, {"name", name}, {"state", state}});
    out["events"] = srf::Json::array();
    return out;
  };
  const auto event_item = [](const srf::Json& e) { return make({{"t", e["t"]}, {"kind", e["kind"]}, {"message", e["message"]}}); };
  const auto step_work = [&](const std::string& id, const StepRecord& s) {
    srf::Json out = work(id, "step", ai::describe(s.step), s.state);
    out["input"] = s.step;
    out["node"] = s.node;
    out["source"] = s.source;
    out["attempt"] = s.attempt;
    out["started"] = s.started;
    if (s.finished > 0.0) out["finished"] = s.finished;
    if (!s.progress.is_null()) out["progress"] = s.progress;
    if (!s.result.is_null()) out["detail"] = s.result;
    return out;
  };
  // 시간순 한 줄. 마지막에 뒤에서부터 안으로 접는다. 병렬 묶음은 한 칸에 가지 여럿 (접으면 work 가 배열이 된다).
  struct Item {
    srf::Json work;
    std::vector<srf::Json> parallel;
  };
  std::vector<Item> items;
  // 한 줄 Work 목록을 안으로 접는다 (next 가 있으면 마지막 뒤에 이어 붙인다)
  const auto fold = [](std::vector<srf::Json> list, srf::Json next) {
    for (std::size_t i = list.size(); i-- > 0;) {
      if (!next.is_null()) list[i]["work"] = std::move(next);
      next = std::move(list[i]);
    }
    return next;
  };
  srf::Json root = work(job.goal_id, "job", job.text, job.state);  // id = goal_id: 기록 배열에서 job 을 구분한다
  root["input"] = job.text;
  root["started"] = job.started;
  if (job.finished > 0.0) root["finished"] = job.finished;
  if (!job.error.empty()) root["detail"] = job.error;
  items.push_back({std::move(root), {}});
  for (std::size_t pi = 0; pi < job.plans.size(); ++pi) {
    const std::string pid = "p" + std::to_string(pi);
    const auto& plan = job.plans[pi];
    srf::Json p = work(pid, "plan", plan.origin == "plan" ? "계획 (LLM " + plan.model + ")" : "재계획 " + plan.origin.substr(6) + " (LLM " + plan.model + ")", "pending");
    p["started"] = plan.started;
    if (!plan.reason.empty()) p["detail"] = "이유: " + plan.reason;
    bool any_running = false, any_failed = false, all_done = true, any = false, all_replaced = true;
    // task 하나 → [task Work, step Work …]
    const auto task_works = [&](std::size_t ti) {
      const auto& t = job.tasks[ti];
      const std::string tid = pid + ".t" + std::to_string(ti);
      std::vector<srf::Json> list;
      srf::Json tn = work(tid, "task", ai::describe(t.task), t.state);
      tn["input"] = t.task;
      if (t.started > 0.0) tn["started"] = t.started;
      if (t.finished > 0.0) tn["finished"] = t.finished;
      if (!t.error.empty()) tn["detail"] = t.error;
      else if (t.detail.is_object() && !t.detail["answer"].as_string().empty()) tn["detail"] = t.detail["answer"];
      for (const auto& e : job.events) {
        if (e["task_index"].as_int(-1) == static_cast<std::int64_t>(ti) && e["kind"].as_string() != "plan") tn["events"].push(event_item(e));
      }
      list.push_back(std::move(tn));
      for (std::size_t si = 0; si < t.steps.size(); ++si) list.push_back(step_work(tid + ".s" + std::to_string(si), t.steps[si]));
      any_running = any_running || t.state == "running";
      any_failed = any_failed || t.state == "failed";
      all_done = all_done && t.state == "done";
      all_replaced = all_replaced && t.state == "replaced";
      return list;
    };
    std::vector<Item> mine;
    std::set<std::size_t> handled;
    for (std::size_t ti = 0; ti < job.tasks.size(); ++ti) {
      const auto& t = job.tasks[ti];
      if (t.plan != static_cast<int>(pi) || handled.count(ti) != 0) continue;
      any = true;
      if (t.group < 0) {
        for (auto& w : task_works(ti)) mine.push_back({std::move(w), {}});
        continue;
      }
      Item group;  // 같이 돈 task 들: 가지마다 [task, step …] 한 줄
      for (std::size_t tj = ti; tj < job.tasks.size(); ++tj) {
        if (job.tasks[tj].plan != static_cast<int>(pi) || job.tasks[tj].group != t.group) continue;
        handled.insert(tj);
        group.parallel.push_back(fold(task_works(tj), srf::Json()));
      }
      mine.push_back(std::move(group));
    }
    // 계획 단계의 이벤트 (task 에 속하지 않는 것: LLM 재시도·거부·재계획 이유)
    for (const auto& e : job.events) {
      if (!e.contains("task_index") && e["plan"].as_int(0) == static_cast<std::int64_t>(pi) && e["kind"].as_string() != "plan") p["events"].push(event_item(e));
    }
    p["state"] = !any ? job.state : any_running ? "running" : all_replaced ? "replaced" : any_failed ? "failed" : all_done ? "done" : "pending";
    items.push_back({std::move(p), {}});
    for (auto& item : mine) items.push_back(std::move(item));
  }
  srf::Json next;
  for (std::size_t i = items.size(); i-- > 0;) {
    Item& item = items[i];
    if (item.parallel.empty()) {
      if (!next.is_null()) item.work["work"] = std::move(next);
      next = std::move(item.work);
      continue;
    }
    // 병렬 묶음: work 한 칸에 "다음" 과 "병렬 가지" 를 같이 못 담는다. 뒤에 이어지는 일(실패해서 다시 계획한 것)이 있으면
    // 그것을 불러온 실패한 가지의 끝에 붙인다 (없으면 마지막 가지).
    if (!next.is_null()) {
      std::size_t k = item.parallel.size() - 1;
      for (std::size_t j = 0; j < item.parallel.size(); ++j) {
        if (item.parallel[j]["state"].as_string() == "failed") {
          k = j;
          break;
        }
      }
      srf::Json* tail = &item.parallel[k];
      while (static_cast<const srf::Json&>(*tail)["work"].is_object()) tail = &(*tail)["work"];
      (*tail)["work"] = std::move(next);
    }
    srf::Json branches = srf::Json::array();
    for (auto& branch : item.parallel) branches.push(std::move(branch));
    next = std::move(branches);
  }
  return next;
}

srf::Json Coordinator::job_json(const Job& job) const {
  srf::Json tasks = srf::Json::array();
  srf::Json active;
  for (std::size_t ti = 0; ti < job.tasks.size(); ++ti) {
    const auto& t = job.tasks[ti];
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
  for (const auto& e : job.events) events.push(e);
  srf::Json out = make({{"goal_id", job.goal_id}, {"text", job.text}, {"state", job.state}, {"model", job.model}, {"tasks", tasks},
                        {"replans", job.replans}, {"events", events}, {"started", job.started}});
  if (job.finished > 0.0) out["finished"] = job.finished;
  out["work"] = work_json(job);
  if (!active.is_null()) out["active"] = active;
  if (!job.answer.empty()) out["answer"] = job.answer;
  if (!job.error.empty()) out["error"] = job.error;
  return out;
}

// 모든 job(실행 중 + 최근 끝난 것)을 [job, job, …] 한 덩어리로 낸다. 래치 토픽이라 job 하나씩 내면 마지막 것만 남는다.
void Coordinator::publish_job() {
  std::lock_guard<std::mutex> publish_lock(publish_mutex_);  // 만드는 동안 다른 스레드의 옛 스냅샷이 새것을 덮지 않게
  std::vector<std::shared_ptr<Job>> all;
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    all = jobs_;
  }
  srf::Json list = srf::Json::array();
  for (const auto& job : all) {
    std::lock_guard<std::mutex> lock(job->mutex);
    list.push(job_json(*job));
  }
  publish<srf::msgs::String>("coordinator/job", srf::msgs::String{list.dump()}, srf::QOS_LATCHED);
}

void Coordinator::report(Job& job, const std::string& stage, srf::Json fields, bool always) {
  srf::Json out = fields.is_object() ? std::move(fields) : srf::Json::object();
  out["stage"] = stage;
  TaskHandle* handle = nullptr;
  std::string goal_id, text;
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    // 진행(progress)은 0.3 s 에 한 번 (Nav·VLA 피드백이 수십 Hz). 단계가 바뀌거나 끝은 늘 보낸다.
    const auto t = std::chrono::steady_clock::now();
    if (!always && !final_stage(stage) && stage == "progress" && job.last_stage == stage &&
        t - job.last_report < std::chrono::milliseconds(300)) {
      return;
    }
    job.last_stage = stage;
    job.last_report = t;
    handle = job.handle;
    goal_id = job.goal_id;
    text = job.text;
    // 지금 일하는 step 의 진행으로도 남긴다 (job 화면)
    if (const auto task = job.current_task(); stage == "progress" && task && !job.tasks[*task].steps.empty() &&
                                                 job.tasks[*task].steps.back().state == "running") {
      srf::Json progress = out;
      progress["t"] = wall_time();
      job.tasks[*task].steps.back().progress = std::move(progress);
    }
  }
  if (stage == "progress") publish_job();
  if (handle != nullptr) handle->publish_feedback(srf::msgs::String{out.dump()});
  out["goal_id"] = goal_id;
  out["text"] = text;
  publish<srf::msgs::String>("coordinator/status", srf::msgs::String{out.dump()});
}

void Coordinator::notify(Job& job, const std::string& message, const std::string& melody) {
  {
    std::lock_guard<std::mutex> lock(job.mutex);
    job.events.push_back(make({{"t", wall_time()}, {"kind", "notice"}, {"message", message}}));
  }
  report(job, "notice", make({{"message", message}}));
  if (melody.empty()) return;
  try {
    (void)context().services().call<srf::msgs::String, srf::msgs::TriggerResponse>("buzzer/melody", srf::msgs::String{melody});
  } catch (const std::exception&) {
  }
}

std::optional<srf::Json> Coordinator::call(Job& job, StringClient& client, const srf::Json& goal, double timeout_s, std::string& error,
                                           const std::function<void(const srf::Json&)>& feedback) {
  std::function<void(const srf::msgs::String&)> on_feedback;
  if (feedback) on_feedback = [feedback](const srf::msgs::String& m) { feedback(parsed(m.data)); };
  const auto result = await_goal(job, client, srf::msgs::String{goal.dump()}, timeout_s, error, on_feedback);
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
