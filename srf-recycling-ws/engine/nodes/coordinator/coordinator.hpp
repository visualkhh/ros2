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
//   상황에 따라 계획을 바꾼다 (모두 job 의 events 에 쌓여 화면에 보인다):
//     retry    — llm/plan·vlm/step 이 응답이 없거나 실패하면 잠깐 쉬고 다시 (각 2번), LLM 답이 어휘 밖이면 이유를 붙여 다시
//     fallback — vlm 노드가 모델 답 대신 규칙 정책을 썼다 (source = rule_fallback)
//     guard    — 같은 step 이 3번 연달아 실패하면 VLM 이 또 골라도 그 task 를 멈춘다
//     replan   — task 가 실패하면 (취소 아님) 지금까지 한 것·실패 이유·남은 것을 붙여 llm/plan 에 다시 묻고
//                남은 계획을 새 task 목록으로 바꾼다 (param max_replans, 기본 2)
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

  // 하던 job 을 취소하고 모든 동작을 멈춘다 (하위 action goal 취소 + halt)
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
    std::string source;             // model | rule | rule_fallback | direct
    std::string node;               // 실행하는 노드: nav2 · vla · base · moveit · explore · scheduler · coordinator · vlm
    std::string state = "running";  // running · done · failed · cancelled
    int attempt = 1;                // 같은 step 을 연달아 몇 번째 하는가
    srf::Json progress;             // 그 노드의 마지막 진행 (feedback)
    srf::Json result;
    double started = 0.0, finished = 0.0;
  };
  struct PlanRecord {  // LLM 이 준 계획 하나 (처음 계획 · 재계획)
    std::string origin = "plan";  // plan | replan#N
    std::string reason;           // 재계획이면 왜 (이전 task 의 실패 이유)
    std::string model;
    double started = 0.0;
  };
  struct TaskRecord {
    srf::Json task;
    int plan = 0;                      // plans_ 의 칸
    std::string origin = "plan";       // plan | replan#N
    std::string state = "pending";     // pending · running · done · failed · cancelled · skipped · replaced
    std::vector<StepRecord> steps;
    std::string error;
    srf::Json detail;
    double started = 0.0, finished = 0.0;
  };

  // ---- job ----
  srf::msgs::String execute(TaskHandle& handle);
  srf::msgs::String preview(TaskHandle& handle);
  // llm/plan → 검사된 task 목록 (틀리면 한 번 다시 묻는다). 실패면 nullopt + error
  // progress (재계획): {"done","failed","remaining"} — 있으면 LLM 이 "여기서부터" 계획한다
  std::optional<srf::Json> plan(const std::string& text, std::string& model, std::string& error,
                                const std::function<bool()>& stop, const srf::Json& progress = srf::Json());
  srf::Json progress_for(std::size_t failed_index, const std::string& error) const;  // job_mutex_
  void event(const std::string& kind, const std::string& message, srf::Json extra = srf::Json::object());
  std::size_t begin_step(std::size_t task, srf::Json step, const std::string& source, const std::string& node);
  void end_step(std::size_t task, std::size_t index, const Outcome& outcome);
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
  Outcome navigate_once(const srf::msgs::MapMarker& target, const std::string& marker);
  Outcome vla(const srf::Json& step);
  Outcome move_base(double meters, double degrees);  // 직진(m) 또는 제자리 회전(도, + = 왼쪽)
  Outcome wait(double seconds);
  bool switch_arm(bool manual);
  void halt();  // 바퀴 0 + vla/nav/pick stop (job 은 그대로)
  std::string safety_stop_reason(bool moving) const;
  void notify(const std::string& message, const std::string& melody);

  // ---- 보고 ----
  void report(const std::string& stage, srf::Json fields = srf::Json::object(), bool always = false);
  srf::Json job_json() const;   // job_mutex_
  srf::Json tree_json() const;  // job_mutex_ — job → 계획 → task → step(시도) · 이벤트 한 덩어리 트리
  void publish_job();
  void set_task_state(std::size_t index, const std::string& state, const std::string& error = {}, srf::Json detail = {});

  // String action 에 goal 을 보내고 끝을 기다린다. 취소·시간 초과면 goal 을 취소하고 nullopt.
  std::optional<srf::Json> call(StringClient& client, const srf::Json& goal, double timeout_s, std::string& error,
                                const std::function<void(const srf::Json&)>& feedback = {});
  // 아무 action: 보내고 기다린다 (진행 중인 goal 은 emergency_stop 이 취소할 수 있게 기억)
  //   stop_when: 참이 되면 goal 을 취소하고 error = stop_reason (정체 감시 같은 것)
  template <class Client, class Goal, class Feedback>
  std::optional<srf::ActionResult> await_goal(Client& client, const Goal& goal, double timeout_s, std::string& error,
                                              std::function<void(const Feedback&)> feedback,
                                              const std::function<bool()>& stop_when = {}, const std::string& stop_reason = {});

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
  srf::Parameter<double> max_replans_;         // job 하나에서 다시 계획하는 횟수 상한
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
  std::string answer_;
  int replans_ = 0;
  double job_started_ = 0.0, job_finished_ = 0.0;
  std::vector<PlanRecord> plans_;
  std::vector<TaskRecord> tasks_;
  std::optional<std::size_t> current_task_;   // 지금 실행 중인 task 칸
  std::vector<srf::Json> events_;             // retry · fallback · guard · replan · error · notice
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
                                                         std::function<void(const Feedback&)> feedback,
                                                         const std::function<bool()>& stop_when, const std::string& stop_reason) {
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
    if (cancelled() || (stop_when && stop_when()) || std::chrono::steady_clock::now() > deadline) {
      handle->cancel();
      forget();
      error = cancelled()              ? "취소"
              : (stop_when && stop_when()) ? stop_reason
                                           : client.name() + " 응답 없음 (" + std::to_string(static_cast<int>(timeout_s)) + " s)";
      return std::nullopt;
    }
  }
}

}  // namespace srf_recycling_ws
