#pragma once

#include <atomic>
#include <chrono>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/msgs/nav2_srv.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// 사람 문장 한 건(job)을 끝까지 해내는 지휘자. 모델이 아니다: 검증 · 이력 · 층 사이 전달 · 재시도 · 취소 · 정지.
//
//   job  ──llm/plan──▶ task 목록 ──┬─ direct task: 여기서 바로 실행 (go_to, drive, schedule_*, reply …)
//                                  └─ vision task (sort, press): 반복 { vlm/step → step 목록 → 첫 step 실행 → 결과를 이력에 }
//                                       step 실행: navigate(Nav2) · pick/place/press(vla/execute) · turn · wait · done/fail
//   어휘(task·step 이름과 인자)는 ai/vocabulary.hpp 하나. LLM·VLM 출력은 그 어휘로 검사하고 틀리면 다시 묻거나 거부한다.
//
// action:  coordinator/task    (goal String 문장 → feedback String JSON {"stage",...} → result String JSON)
//            stage: planning · planned · task · step · progress · notice · 끝(done | failed | cancelled)
//            새 goal 이 오면 하던 job 을 취소한다 (선점). 취소 = 이 action 의 cancel.
//          coordinator/preview (goal String 문장 → result {"ok","tasks","reply"}) — 계획만, 실행 안 함
// service: coordinator/stop (Trigger) — 비상 정지 (job 취소 + 바퀴·팔·VLA·Nav 즉시)
// topic:   coordinator/job        (String JSON, 래치) — 지금 job: 문장 · task 목록 · task 마다 step 기록과 상태
//          coordinator/status     (String JSON) — feedback 과 같은 내용 + goal_id · text (누가 맡겼든 화면이 본다)
//          coordinator/vocabulary (String JSON, 래치) — {"tasks","steps"} 할 수 있는 것
class Coordinator final : public srf::Node {
 public:
  explicit Coordinator(srf::Context& context, std::map<std::string, srf::ParamValue> parameters = {});
  ~Coordinator() override;

  Coordinator(const Coordinator&) = delete;
  Coordinator& operator=(const Coordinator&) = delete;

  // 하던 일을 모두 멈춘다 (하위 action goal 취소 + 바퀴 0 + vla/nav/pick stop)
  void emergency_stop();

 private:
  using StringClient = srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using TaskServer = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using TaskHandle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
  using NavClient = srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                      srf::msgs::nav2::NavigateToPoseResult>;

  // task 하나·step 하나의 끝
  struct Outcome {
    bool ok = false;
    std::string error;
    srf::Json detail;  // 사람에게 보일 결과 (answer, 넣은 개수 …)
  };
  struct StepRecord {
    srf::Json step;
    std::string source;          // model | rule | rule_fallback
    std::string state = "running";  // running · done · failed · cancelled
    srf::Json result;
  };
  struct TaskRecord {
    srf::Json task;
    std::string state = "pending";  // pending · running · done · failed · cancelled · skipped
    std::vector<StepRecord> steps;
    std::string error;
    srf::Json detail;
  };

  // ---- job ----
  srf::msgs::String execute(TaskHandle& handle);
  srf::msgs::String preview(TaskHandle& handle);
  // llm/plan → 검사된 task 목록 (틀리면 한 번 다시 묻는다). 실패면 nullopt + error
  std::optional<srf::Json> plan(const std::string& text, std::string& model, std::string& error,
                                const std::function<bool()>& stop);
  std::optional<std::string> check(const srf::Json& task);
  Outcome run_task(std::size_t index);
  Outcome run_vision(std::size_t index);
  Outcome run_direct(const srf::Json& task);
  Outcome run_step(const srf::Json& step);

  // ---- direct task (coordinator_tasks.cpp) ----
  Outcome go_to(const std::string& place);
  Outcome remember_place(const std::string& name, const std::string& role);
  Outcome save_map(std::string name);
  Outcome explore();
  Outcome drive(const srf::Json& task);
  Outcome arm_preset(const std::string& preset);
  Outcome buzzer(const std::string& melody);
  Outcome dance(const std::string& style);
  Outcome nav_behavior(const std::string& name);
  Outcome schedule(const srf::Json& task);

  // ---- 동작 (coordinator_steps.cpp) ----
  Outcome navigate(const std::string& marker);
  Outcome vla(const srf::Json& step);
  Outcome move_base(double meters, double degrees);  // 직진(m) 또는 제자리 회전(도, + = 왼쪽)
  Outcome wait(double seconds);
  bool switch_arm(bool manual);
  std::string safety_stop_reason(bool moving) const;
  void notify(const std::string& message, const std::string& melody);

  // ---- 보고 ----
  void report(const std::string& stage, srf::Json fields = srf::Json::object(), bool always = false);
  srf::Json job_json() const;  // job_mutex_
  void publish_job();
  void set_task_state(std::size_t index, const std::string& state, const std::string& error = {}, srf::Json detail = {});

  // String action 에 goal 을 보내고 끝을 기다린다. 취소·시간 초과면 goal 을 취소하고 nullopt.
  std::optional<srf::Json> call(StringClient& client, const srf::Json& goal, double timeout_s, std::string& error,
                                const std::function<void(const srf::Json&)>& feedback = {});
  // 아무 action: 보내고 기다린다 (진행 중인 goal 은 emergency_stop 이 취소할 수 있게 기억)
  template <class Client, class Goal, class Feedback>
  std::optional<srf::ActionResult> await_goal(Client& client, const Goal& goal, double timeout_s, std::string& error,
                                              std::function<void(const Feedback&)> feedback);

  [[nodiscard]] bool cancelled() const { return cancel_.load(); }

  std::unique_ptr<StringClient> llm_plan_;
  std::unique_ptr<StringClient> vlm_step_;
  std::unique_ptr<StringClient> vlm_detect_;
  std::unique_ptr<StringClient> vla_;
  std::unique_ptr<StringClient> explore_;
  std::map<std::string, std::unique_ptr<StringClient>> behaviors_;  // hide → nav/hide, approach → nav/approach
  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<NavClient> nav_;
  std::unique_ptr<TaskServer> server_;
  std::unique_ptr<TaskServer> preview_server_;

  srf::Parameter<double> max_steps_;           // vision task 하나의 step 상한
  srf::Parameter<double> explore_max_seconds_;
  srf::Parameter<double> explore_observe_period_;
  srf::Parameter<double> explore_merge_radius_;

  std::atomic<bool> cancel_{false};
  std::mutex cancels_mutex_;
  std::map<std::string, std::function<void()>> cancels_;  // 진행 중인 하위 goal id → 취소

  // 지금 job (화면·feedback 용)
  mutable std::mutex job_mutex_;
  TaskHandle* current_ = nullptr;
  std::string goal_id_;
  std::string text_;
  std::string job_state_ = "idle";
  std::string model_;
  std::string job_error_;
  std::vector<TaskRecord> tasks_;
  std::string last_stage_;
  std::chrono::steady_clock::time_point last_report_{};
  // 지난 job 들 (LLM 의 작업 내역) — 오래된 것부터, 최대 kJobMemory
  std::deque<srf::Json> past_jobs_;

  mutable std::mutex state_mutex_;
  std::string robot_context_;
  srf::msgs::MapMarkers markers_;
  bool markers_seen_ = false;
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;
  bool odom_seen_ = false;
  double front_baseline_ = 0.0;  // job 시작 때 앞 라이다 (팔이 가리는 것은 장애물이 아니다)

  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::Odometry> odom_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
};

template <class Client, class Goal, class Feedback>
std::optional<srf::ActionResult> Coordinator::await_goal(Client& client, const Goal& goal, double timeout_s,
                                                         std::string& error,
                                                         std::function<void(const Feedback&)> feedback) {
  if (cancelled()) {
    error = "취소";
    return std::nullopt;
  }
  decltype(client.send_goal(goal)) handle;
  try {
    handle = client.send_goal(goal, std::move(feedback));
  } catch (const std::exception& exception) {
    error = client.name() + " 없음: " + exception.what();
    return std::nullopt;
  }
  const std::string id = handle->goal_id();
  {
    std::lock_guard<std::mutex> lock(cancels_mutex_);
    cancels_[id] = [handle] { handle->cancel(); };
  }
  const auto forget = [this, &id] {
    std::lock_guard<std::mutex> lock(cancels_mutex_);
    cancels_.erase(id);
  };
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_s);
  while (true) {
    auto result = handle->result(0.1);
    if (result.status != srf::GoalStatus::Accepted) {
      forget();
      if (result.status == srf::GoalStatus::Rejected) error = client.name() + " 이 goal 을 받지 않았다";
      if (result.status == srf::GoalStatus::Canceled) error = "취소";
      return result;
    }
    if (cancelled() || std::chrono::steady_clock::now() > deadline) {
      handle->cancel();
      forget();
      error = cancelled() ? "취소" : client.name() + " 응답 없음 (" + std::to_string(static_cast<int>(timeout_s)) + " s)";
      return std::nullopt;
    }
  }
}

}  // namespace srf_recycling_ws
