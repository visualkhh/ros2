#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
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

// 사람 지시 한 건을 끝까지 해내는 지휘자. 여러 노드를 불러 계획하고 순서대로 실행한다.
//   1) llm/parse 로 할 일(intent)을 받는다 (해석만 LLM, 실행 판단은 여기서 결정적으로).
//   2) intent 에 맞는 스킬을 실행한다:
//      drive/turn/dance(cmd_vel_nav), arm_preset(MoveIt), buzzer, hide/approach(nav_behavior action),
//      vlm_query(vlm), explore = 탐사: SLAM 지도 만들기 + 프론티어 탐사(explore) 주행 + 몇 초마다 vlm/detect 로
//        본 것을 지도 마커로 (같은 종류가 가까우면 위치 평균·본 횟수 갱신, 아니면 새로). 지도 저장은 사람이 정한다.
//      sort = 분리수거 미션:
//        반복 { Nav → 작업 매트 접근점(map_marker) · vlm/select (보류면 멈추고 기록) · vla/execute pick ·
//               Nav → 해당 바구니 접근점 · vla/execute place }  대상이 없어질 때까지
//   3) 진행은 action feedback 으로, 끝은 result 로 (모두 String JSON). 취소하면 하던 동작을 전부 멈춘다.
//
//      remember_place(이름) = 지금 위치를 지도 마커로, go_to(이름) = 그 마커로 이동, save_map(이름) = 지도·마커 저장
//   4) 계획: 실행 전에 단계 목록을 만들어 coordinator/plan(래치)·feedback 으로 내고 단계마다 상태를 고친다
//      (pending → running → done | failed | skipped). viz 가 이걸 그대로 보여 준다.
//   5) 선점: 실행 중 새 명령이 오면 하던 작업을 취소(주행·VLA·탐사까지)하고 새 명령을 계획한다.
//
// action:  coordinator/task (goal String 문장 → feedback String JSON → result String JSON)
// action:  coordinator/preview (goal String 문장 → result String JSON {"ok","plan","steps"}) — 실행하지 않고 계획만
//          작업 취소 = coordinator/task goal 취소 (action cancel, goal id 는 coordinator/plan 의 goal_id)
// service: coordinator/stop (Trigger) — 비상 정지 (하던 작업 취소 + 바퀴·팔·VLA·Nav 즉시 정지)
// topic:   coordinator/skills (String JSON, 래치) — 할 수 있는 스킬 (llm 이 시스템 프롬프트로 쓴다)
//          coordinator/plan   (String JSON, 래치) — 지금 작업의 단계 목록과 상태
//          coordinator/status (String JSON) — 진행·결과 (feedback 과 같은 내용 + goal_id·text, 누가 맡겼든)
class Coordinator final : public srf::Node {
 public:
  explicit Coordinator(srf::Context& context, std::map<std::string, srf::ParamValue> parameters = {});
  ~Coordinator() override;

  Coordinator(const Coordinator&) = delete;
  Coordinator& operator=(const Coordinator&) = delete;

  // 엔진 정지·정지 명령: 진행 중인 주행·동작을 즉시 멈춘다.
  void emergency_stop();

 private:
  using TaskServer = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using TaskHandle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  using StringClient = srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
  using NavClient = srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                      srf::msgs::nav2::NavigateToPoseResult>;

  srf::msgs::String execute(TaskHandle& handle);
  // 진행·결과를 action feedback 으로: {"task_id","stage", ...fields}
  void report(const std::string& stage, srf::Json fields = srf::Json::object());
  void dispatch(const srf::Json& plan);
  void dispatch(const std::string& intent, double meters, double degrees, const std::string& direction,
                const std::string& preset, const std::string& melody, const std::string& question,
                const std::string& target, const std::string& style);
  // 계획 단계
  void begin_plan(const std::string& text, const srf::Json& plan, const std::vector<std::string>& steps);
  std::size_t add_step(const std::string& name);
  void step(std::size_t index, const std::string& state, srf::Json detail = srf::Json());
  void finish_plan(const std::string& state);
  void publish_plan();
  static srf::Json skills();
  static std::vector<std::string> steps_for(const srf::Json& plan);
  srf::Json checked(const srf::Json& plan);
  void notify(const std::string& message, const std::string& melody);

  // ---- 스킬 ----
  void sort(const std::string& target, const std::string& where, const std::string& when_bin_full);
  [[nodiscard]] bool verify_pick(const std::string& category, srf::Json& detail, std::string& error);
  [[nodiscard]] bool verify_place(const std::string& category, srf::Json& detail, std::string& error);
  bool press_button(const std::string& action, std::size_t step_offset, std::string& error);
  void run(const srf::Json& plan);
  void explore();
  void remember_place(const std::string& name, const std::string& role);
  void go_to(const std::string& name);
  bool save_map(std::string name, std::string& saved_as);
  bool navigate_to_marker(const std::string& marker, std::string& error);
  std::optional<std::string> vla_execute(const std::string& goal_json, std::string& error);
  void nav_behavior(const std::string& intent);
  void schedule(const srf::Json& plan);
  std::string play_melody(const std::string& name, std::string& error);
  void start_drive(double meters, double sign);
  void start_turn(const std::string& direction, double degrees);
  void wait_drive();
  void drive_tick();
  void drive_tick_linear();
  void drive_tick_turn();
  void stop_drive();
  void send_arm_preset(const std::string& preset);
  void dance(const std::string& style);
  std::string ask(const std::string& name, const std::string& goal, double timeout_s, std::string& error,
                  const std::function<bool()>& stop);
  std::string safety_stop_reason(const std::string& tool) const;
  [[nodiscard]] bool cancelled() const { return action_cancel_.load(); }

  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<NavClient> nav_;
  std::unique_ptr<StringClient> vla_;
  std::unique_ptr<StringClient> explore_;
  std::map<std::string, std::unique_ptr<StringClient>> behaviors_;  // hide → nav/hide, approach → nav/approach
  // 탐사 파라미터: 최대 시간(s) · VLM 에 묻는 간격(s, CPU 로 한 번 2~3초) · 같은 물체로 합칠 거리(m)
  srf::Parameter<double> explore_max_seconds_;
  srf::Parameter<double> explore_observe_period_;
  srf::Parameter<double> explore_merge_radius_;
  std::unique_ptr<TaskServer> server_;
  std::unique_ptr<TaskServer> preview_server_;
  std::map<std::string, std::unique_ptr<StringClient>> asks_;  // llm/parse, vlm/query|select|detect

  // 지금 실행 중인 goal (feedback 보낼 곳)과 마지막 결과
  std::mutex task_mutex_;
  TaskHandle* current_ = nullptr;
  std::string final_json_;
  std::string last_stage_;  // report 솎기 (task_mutex_)
  double last_report_ = 0.0;
  std::atomic<std::uint64_t> next_id_{1};
  std::uint64_t task_id_ = 0;
  std::string goal_id_;  // 지금 coordinator/task goal (취소는 이 id 로)
  std::string text_;     // 그 goal 의 문장
  std::size_t step_base_ = 0;    // sequence: 지금 단계의 첫 칸 (step()·add_step() 이 더하고 뺀다)
  int sequence_depth_ = 0;       // sequence 안이면 단계 끝 "done" → "step_done"
  std::map<std::string, int> bin_counts_;  // 바구니마다 넣은 개수 (비우기 요청하면 0)

  mutable std::mutex context_mutex_;
  std::string robot_context_;
  std::atomic<bool> action_cancel_{false};
  std::atomic<double> action_front_baseline_{0.0};


  std::mutex plan_mutex_;
  srf::Json plan_ = srf::Json::object();
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;

  std::mutex markers_mutex_;
  srf::msgs::MapMarkers markers_;
  bool markers_seen_ = false;

  mutable std::mutex odom_mutex_;
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_yaw_ = 0.0;
  bool odom_seen_ = false;

  std::atomic<bool> drive_active_{false};
  std::atomic<bool> dance_cancel_{false};
  int drive_mode_ = 0;  // 0=linear, 1=turn
  double drive_sign_ = 1.0;
  double drive_target_ = 0.0;
  double drive_start_x_ = 0.0;
  double drive_start_y_ = 0.0;
  double drive_started_ = 0.0;
  double drive_last_distance_ = 0.0;
  double drive_progress_time_ = 0.0;
  double drive_timeout_ = 30.0;
  double drive_speed_ = 0.15;
  double turn_start_yaw_ = 0.0;
  double turn_target_ = 0.0;
  double turn_angular_ = 0.0;

  std::mutex move_mutex_;
  std::string move_goal_id_;
  std::string nav_goal_id_;
  std::string vla_goal_id_;
  std::string explore_goal_id_;
  std::string behavior_goal_id_;

  srf::Timer drive_timer_;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::Odometry> odom_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  // 시뮬레이터 truth(있을 때만): 카메라가 그리퍼를 못 보는 문제를 피해 pick/place를 검증한다.
  std::mutex truth_mutex_;
  std::string truth_json_;
  srf::Subscription<srf::msgs::String> truth_subscription_;
};

}  // namespace srf_recycling_ws
