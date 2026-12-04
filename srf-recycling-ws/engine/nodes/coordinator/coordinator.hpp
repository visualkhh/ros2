#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <thread>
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
//            job 은 동시에 kMaxJobs 개까지 돈다. 새 goal 이 와도 하던 job 을 바로 취소하지 않고, 계획이 나온 뒤 쓸 자원(바퀴·팔·부저·지도)이
//            하던 job 과 겹칠 때만 그 job 을 취소한다 (선점). 안 겹치면 같이 한다. 취소 = 이 action 의 cancel (goal 하나) 또는 coordinator/stop (전부).
//          coordinator/preview (goal String 문장 → result {"ok","tasks","reply"}) — 계획만, 실행 안 함
// service: coordinator/stop (Trigger) — 비상 정지 (job 취소 + 바퀴·팔·VLA·Nav 즉시)
// topic:   coordinator/job        (String JSON, 래치) — [job, …] 실행 중 + 최근 끝난 job 들: 문장 · task 목록 · Work 사슬(work) · 상태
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
    int group = -1;                    // 같은 번호의 task 는 동시에 실행했다 (-1 = 혼자). Work 에서는 work 가 배열이 된다
  };
  // job 하나 = 사람 문장 한 건. job 끼리는 서로 무관하다: 상태·취소·실패가 따로이고, 자원이 안 겹치면 동시에 돈다.
  struct Job {
    TaskHandle* handle = nullptr;
    std::string goal_id, text, state = "planning", model, error, answer;
    int replans = 0;
    double started = 0.0, finished = 0.0;
    std::vector<PlanRecord> plans;
    std::vector<TaskRecord> tasks;
    std::set<std::size_t> running_tasks;                 // 지금 실행 중인 task 칸들 (묶음이면 여럿)
    std::map<std::thread::id, std::size_t> task_of;      // 그 task 를 실행하는 스레드 → 칸 (이벤트·진행이 어느 task 것인지)
    std::vector<srf::Json> events;                       // retry · fallback · guard · replan · error · notice
    std::string last_stage;
    std::chrono::steady_clock::time_point last_report{};
    double front_baseline = 0.0;                         // 시작 때 앞 라이다 (팔이 가리는 것은 장애물이 아니다)
    std::atomic<bool> cancel{false};
    std::mutex cancels_mutex;
    std::map<std::string, std::function<void()>> cancels;  // 진행 중인 하위 goal id → 취소
    std::set<std::string> resources;                     // 쥐고 있는 자원 (jobs_mutex_). 계획이 나온 뒤 쥔다
    bool finished_flag = false;                          // jobs_mutex_
    mutable std::mutex mutex;
    // 이 스레드(없으면 하나뿐인 실행 중 task)가 하는 task 칸. mutex 를 쥔 채 부른다.
    [[nodiscard]] std::optional<std::size_t> current_task() const {
      const auto it = task_of.find(std::this_thread::get_id());
      if (it != task_of.end()) return it->second;
      if (running_tasks.size() == 1) return *running_tasks.begin();
      return std::nullopt;
    }
  };

  // ---- job ----
  srf::msgs::String execute(TaskHandle& handle);
  srf::msgs::String preview(TaskHandle& handle);
  // llm/plan → 검사된 task 목록 (틀리면 한 번 다시 묻는다). 실패면 nullopt + error
  // progress (재계획): {"done","failed","remaining"} — 있으면 LLM 이 "여기서부터" 계획한다
  std::optional<srf::Json> plan(Job& job, const std::string& text, std::string& model, std::string& error,
                                const std::function<bool()>& stop, const srf::Json& progress = srf::Json());
  srf::Json progress_for(const Job& job, std::size_t failed_index, const std::string& error) const;  // job.mutex
  void event(Job& job, const std::string& kind, const std::string& message, srf::Json extra = srf::Json::object());
  std::size_t begin_step(Job& job, std::size_t task, srf::Json step, const std::string& source, const std::string& node);
  void end_step(Job& job, std::size_t task, std::size_t index, const Outcome& outcome);
  std::optional<std::string> check(const srf::Json& task);
  Outcome run_task(Job& job, std::size_t index);
  // 서로 무관한(자원이 안 겹치는) task [first, first+count) 를 동시에 실행한다. 각자 따로 끝나고 하나가 실패해도 나머지는 계속한다.
  Outcome run_group(Job& job, std::size_t first, std::size_t count);
  // first 부터 끝까지 남은 task 가 둘 이상이고 서로 자원이 안 겹치면 그 수, 아니면 1. (마지막 묶음만 — 묶음 뒤에 이어지는 일이 없어야 한다)
  std::size_t independent_tail(const Job& job, std::size_t first);
  Outcome run_vision(Job& job, std::size_t index);
  Outcome run_direct(Job& job, const srf::Json& task);
  Outcome run_step(Job& job, const srf::Json& step);

  // ---- 여러 job 을 동시에 ----
  // 계획이 나온 뒤: 이 job 이 쓸 자원을 쥔다. 다른 job 이 겹치는 자원을 쥐고 있으면 그 job 을 취소하고(선점) 놓을 때까지 기다린다.
  // 안 겹치면 바로 (병렬). 기다리는 동안 이 job 이 취소되면 false.
  bool claim(Job& job, const std::set<std::string>& want);
  void cancel_job(Job& job);                    // 이 job 만 취소 (하위 goal 취소) — 바퀴를 쥐고 있었으면 멈춘다
  void finish_job(Job& job);                    // 자원을 놓고 기다리는 job 을 깨운다
  std::shared_ptr<Job> start_job(TaskHandle& handle);

  // ---- direct task (coordinator_tasks.cpp) ----
  Outcome go_to(Job& job, const std::string& place);
  Outcome remember_place(Job& job, const std::string& name, const std::string& role);
  Outcome save_map(Job& job, std::string name);
  Outcome explore(Job& job);
  Outcome drive(Job& job, const srf::Json& task);
  Outcome arm_preset(Job& job, const std::string& preset);
  Outcome buzzer(Job& job, const std::string& melody);
  Outcome dance(Job& job, const std::string& style);
  Outcome nav_behavior(Job& job, const std::string& name);
  Outcome schedule(Job& job, const srf::Json& task);

  // ---- 동작 (coordinator_steps.cpp) ----
  // 회수통(drop) 마커에서 접근 자세를 계산한다: 통 정면 (마커 -x 쪽, 입구) 에서 로봇 앞끝이 통 앞면과 5 cm 떨어지는 자리, 통을 보는 방향.
  //   통 앞면 = 마커 중심 − (깊이/2 + 벽 3.1 mm). 지도에 <이름>_approach 가 따로 있으면 그것이 우선이다.
  //   shortcut: 로봇 앞끝 거리 (0.14 m) 는 Waffle Pi 기준 상수, 다른 로봇이면 파라미터로.
 public:
  static srf::msgs::MapMarker derive_approach(const srf::msgs::MapMarker& bin);

 private:
  Outcome navigate(Job& job, const std::string& marker);
  Outcome navigate_once(Job& job, const srf::msgs::MapMarker& target, const std::string& marker);
  Outcome vla(Job& job, const srf::Json& step);
  Outcome move_base(Job& job, double meters, double degrees);  // 직진(m) 또는 제자리 회전(도, + = 왼쪽)
  Outcome wait(Job& job, double seconds);
  Outcome look_floor(Job& job);
  Outcome tilt_wrist(Job& job, double degrees);
  bool switch_arm(bool manual);
  void halt();  // 바퀴 0 + vla/nav/pick stop (job 은 그대로)
  std::string safety_stop_reason(const Job& job, bool moving) const;
  void notify(Job& job, const std::string& message, const std::string& melody);

  // ---- 보고 ----
  void report(Job& job, const std::string& stage, srf::Json fields = srf::Json::object(), bool always = false);
  srf::Json job_json(const Job& job) const;   // job.mutex
  srf::Json work_json(const Job& job) const;  // job.mutex — Work 사슬: job → 계획 → task → step(시도마다) … work 안에 다음 Work
  void publish_job();                         // 모든 job(실행 중 + 최근 끝난 것)을 [job, job, …] 한 덩어리로 coordinator/job 에

  // String action 에 goal 을 보내고 끝을 기다린다. 취소·시간 초과면 goal 을 취소하고 nullopt.
  std::optional<srf::Json> call(Job& job, StringClient& client, const srf::Json& goal, double timeout_s, std::string& error,
                                const std::function<void(const srf::Json&)>& feedback = {});
  // 아무 action: 보내고 기다린다 (진행 중인 goal 은 cancel_job/emergency_stop 이 취소할 수 있게 기억)
  //   stop_when: 참이 되면 goal 을 취소하고 error = stop_reason (정체 감시 같은 것)
  template <class Client, class Goal, class Feedback>
  std::optional<srf::ActionResult> await_goal(Job& job, Client& client, const Goal& goal, double timeout_s, std::string& error,
                                              std::function<void(const Feedback&)> feedback,
                                              const std::function<bool()>& stop_when = {}, const std::string& stop_reason = {});

  [[nodiscard]] static bool cancelled(const Job& job) { return job.cancel.load(); }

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
  // 한 문장 안에서 자원이 안 겹치는 마지막 task 들을 동시에 한다. 기본 꺼짐 — 자원이 안 겹쳐도 "하고 나서" 처럼 순차를 뜻할 수 있어서
  // 어느 것이 동시인지 말해 주는 방법(LLM 출력)이 정해질 때까지 켜지 않는다. 서로 다른 job 끼리의 병렬은 이것과 무관하게 항상 된다.
  srf::Parameter<bool> parallel_tasks_;
  srf::Parameter<double> explore_max_seconds_;
  srf::Parameter<double> explore_observe_period_;

  // 실행 중인 job 과 최근에 끝난 job (오래된 것부터). 끝난 것은 kRecentJobs 개까지만 남긴다.
  std::mutex jobs_mutex_;
  std::condition_variable jobs_cv_;               // 자원을 놓을 때
  std::vector<std::shared_ptr<Job>> jobs_;
  std::mutex publish_mutex_;                      // coordinator/job 을 만들어 내는 동안 (옛 스냅샷이 새것을 덮지 않게)
  // 지난 job 들 (LLM 의 작업 내역) — 오래된 것부터, 최대 kJobMemory (jobs_mutex_)
  std::deque<srf::Json> past_jobs_;

  mutable std::mutex state_mutex_;
  std::string robot_context_;
  srf::msgs::MapMarkers markers_;
  bool markers_seen_ = false;
  double odom_x_ = 0.0, odom_y_ = 0.0, odom_yaw_ = 0.0;
  bool odom_seen_ = false;

  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::Odometry> odom_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
};

template <class Client, class Goal, class Feedback>
std::optional<srf::ActionResult> Coordinator::await_goal(Job& job, Client& client, const Goal& goal, double timeout_s,
                                                         std::string& error,
                                                         std::function<void(const Feedback&)> feedback,
                                                         const std::function<bool()>& stop_when, const std::string& stop_reason) {
  if (cancelled(job)) {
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
    std::lock_guard<std::mutex> lock(job.cancels_mutex);
    job.cancels[id] = [handle] { handle->cancel(); };
  }
  const auto forget = [&job, &id] {
    std::lock_guard<std::mutex> lock(job.cancels_mutex);
    job.cancels.erase(id);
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
    if (cancelled(job) || (stop_when && stop_when()) || std::chrono::steady_clock::now() > deadline) {
      handle->cancel();
      forget();
      error = cancelled(job)              ? "취소"
              : (stop_when && stop_when()) ? stop_reason
                                           : client.name() + " 응답 없음 (" + std::to_string(static_cast<int>(timeout_s)) + " s)";
      return std::nullopt;
    }
  }
}

}  // namespace srf_recycling_ws
