#include "coordinator.hpp"

#include <ctime>

#include "srf/nodes/scheduler/cron.hpp"

#include <algorithm>
#include <any>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf/control/controller_manager.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/tf/math.hpp"

#include "srf/util/json.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

constexpr double kPi = 3.14159265358979323846;

double wrap_angle(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }

using Fields = std::initializer_list<std::pair<const char*, srf::Json>>;

// {"키", 값} 목록 → Json 객체
srf::Json fields(Fields items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

// 다른 노드가 준 JSON 문자열 → Json (JSON 이 아니면 문자열 그대로)
srf::Json parsed(const std::string& text) { return srf::Json::parse(text).value_or(srf::Json(text)); }

const char* category_word(const std::string& category) {
  if (category == "can") return "can";
  if (category == "pet") return "PET bottle";
  if (category == "paper") return "paper";
  return "item";
}

// LLM 이 흔들리는 핵심 명령은 규칙으로 먼저 고정한다. (같은 문장이 매번 다른 스킬로 가는 것 방지)
std::optional<srf::Json> rule_plan(const std::string& text) {
  std::string compact;
  for (unsigned char character : text) {
    if (!std::isspace(character)) {
      compact.push_back(static_cast<char>(std::tolower(character)));
    }
  }
  const auto has = [&compact](const char* word) { return compact.find(word) != std::string::npos; };
  const auto make = [](Fields items) { return std::optional<srf::Json>(fields(items)); };

  if (has("스케줄") && (has("뭐") || has("목록") || has("알려"))) {
    return make({{"intent", "schedule_list"}});
  }
  if (has("춤")) {
    return make({{"intent", "dance"}, {"style", "dance"}});
  }
  if (has("앞에") && (has("뭐") || has("보여"))) {
    return make({{"intent", "vlm_query"}, {"question", text}});
  }
  if (has("저장") && (has("지도") || has("지금까지") || has("한거")) && !has("분리수거")) {
    return make({{"intent", "save_map"}, {"name", ""}});
  }
  if (has("리필") && !has("분리수거")) {
    return make({{"intent", "request_supply"}});
  }
  if (has("비워") && (has("바구니") || has("통")) && !has("분리수거")) {
    return make({{"intent", "request_empty"}});
  }
  if ((has("작업매트") || has("매트") || has("작업대")) && (has("가") || has("이동"))) {
    return make({{"intent", "go_to"}, {"name", "work_mat"}});
  }
  if ((has("수거함") || has("바구니") || has("분리수거함")) && (has("가") || has("이동"))) {
    const char* bin = has("페트") ? "bin_pet" : has("종이") ? "bin_paper" : has("캔") ? "bin_can" : nullptr;
    if (bin != nullptr) {
      return make({{"intent", "go_to"}, {"name", bin}});
    }
  }
  if (has("호출패널") && (has("가") || has("이동"))) {
    return make({{"intent", "go_to"}, {"name", "call_panel"}});
  }
  if (has("충전소") && has("기억")) {
    return make({{"intent", "remember_place"}, {"name", "충전소"}, {"role", "place"}});
  }
  if (has("초기위치") && has("기억")) {
    return make({{"intent", "remember_place"}, {"name", ""}, {"role", "start"}});
  }
  // 반복/예약/시퀀스 문장은 LLM 에 맡긴다.
  if (has("매일") || has("매주") || has("평일") || has("분마다") || has("뒤에") ||
      has("하고") || has("나면") || has("그리고")) {
    return std::nullopt;
  }
  if (has("분리수거") || has("정리해")) {
    const char* target = has("페트") ? "pet" : has("종이") ? "paper" : has("캔") ? "can" : "all";
    srf::Json plan = fields({{"intent", "sort"}, {"target", target}});
    if (has("앞에") || has("지금") || has("넣어")) {
      plan["where"] = "here";
    }
    if (has("비워") || has("꽉") || has("차면") || has("치워")) {
      plan["when_bin_full"] = "request_empty";
    }
    return std::optional<srf::Json>(std::move(plan));
  }
  if (has("멈춰") || has("정지")) {
    return make({{"intent", "stop"}});
  }
  return std::nullopt;
}

}  // namespace

Coordinator::Coordinator(srf::Context& context, std::map<std::string, srf::ParamValue> parameters)
    : Node(context, "coordinator", std::move(parameters)),
      move_(std::make_unique<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION)),
      nav_(std::make_unique<NavClient>(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION)),
      vla_(std::make_unique<StringClient>(context, "vla/execute")),
      explore_(std::make_unique<StringClient>(context, "explore")),
      explore_max_seconds_(declare_parameter<double>("explore.max_seconds", 600.0, [](double v) { return v > 0.0; })),
      explore_observe_period_(declare_parameter<double>("explore.observe_period", 3.0, [](double v) { return v > 0.0; })),
      explore_merge_radius_(declare_parameter<double>("explore.merge_radius", 0.5, [](double v) { return v > 0.0; })) {
  context_subscription_ = subscribe<srf::msgs::String>(
      "robot_context", [this](const srf::msgs::String& message) {
        std::lock_guard<std::mutex> lock(context_mutex_);
        robot_context_ = message.data;
      }, srf::QOS_DEFAULT);
  odom_subscription_ = subscribe<srf::msgs::Odometry>("odom", [this](const srf::msgs::Odometry& message) {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    odom_x_ = message.pose.pose.position.x;
    odom_y_ = message.pose.pose.position.y;
    odom_yaw_ = srf::tfmath::yaw_of(message.pose.pose.orientation);
    odom_seen_ = true;
  });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>(
      "map_markers", [this](const srf::msgs::MapMarkers& message) {
        std::lock_guard<std::mutex> lock(markers_mutex_);
        markers_ = message;
        markers_seen_ = true;
      }, srf::QOS_LATCHED);
  truth_subscription_ = subscribe<srf::msgs::String>(
      "recycling/truth", [this](const srf::msgs::String& message) {
        std::lock_guard<std::mutex> lock(truth_mutex_);
        truth_json_ = message.data;
      }, srf::QOS_DEFAULT);
  behaviors_["hide"] = std::make_unique<StringClient>(context, "nav/hide");
  behaviors_["approach"] = std::make_unique<StringClient>(context, "nav/approach");
  drive_timer_ = create_timer(0.1, [this] { drive_tick(); });
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  // 새 명령이 오면 하던 작업을 취소한다 (선점) → 큐에서 바로 다음으로 새 명령을 계획·실행
  server_ = std::make_unique<TaskServer>(
      context, "coordinator/task", [this](TaskHandle& handle) { return execute(handle); },
      [this](const srf::msgs::String&) {
        std::lock_guard<std::mutex> lock(task_mutex_);
        if (current_ != nullptr) current_->request_cancel();
        return true;
      });
  publish<srf::msgs::String>("coordinator/skills", srf::msgs::String{skills().dump()}, srf::QOS_LATCHED);
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
      "coordinator/stop", [this](const srf::msgs::TriggerRequest&) {
        {
          std::lock_guard<std::mutex> lock(task_mutex_);
          if (current_ != nullptr) current_->request_cancel();
        }
        emergency_stop();
        return srf::msgs::TriggerResponse{true, "stopped"};
      });
  // 작업 취소는 action 취소 (coordinator/task 의 goal 을 cancel) — 별도 서비스 없음. 지금 goal id 는 coordinator/plan 에.
  // 미리 보기 (action): 실행하지 않고 해석·단계 목록만. 진행(thinking) → 결과 {"ok","plan","steps"}
  for (const char* name : {"llm/parse", "llm/ask", "vlm/query", "vlm/select", "vlm/detect"}) {
    asks_[name] = std::make_unique<StringClient>(context, name);
  }
  preview_server_ = std::make_unique<TaskServer>(context, "coordinator/preview", [this](TaskHandle& handle) {
    handle.publish_feedback(srf::msgs::String{R"({"stage":"thinking"})"});
    std::string error;
    const std::string text = srf::strings::trim(handle.goal().data);
    srf::Json reply;
    if (const auto ruled = rule_plan(text)) {
      reply = fields({{"ok", true}, {"source", "rule"}, {"model", "rule"}, {"plan", *ruled}});
    } else {
      reply = parsed(ask("llm/parse", text, 60.0, error,
                         [&handle] { return handle.is_cancel_requested(); }));
    }
    if (!error.empty() || !reply["ok"].as_bool()) {
      return srf::msgs::String{fields({{"ok", false}, {"error", error.empty() ? reply["error"] : srf::Json(error)}}).dump()};
    }
    srf::Json steps = srf::Json::array();
    const srf::Json plan = checked(reply["plan"]);
    for (const auto& name : steps_for(plan)) steps.push(name);
    return srf::msgs::String{fields({{"ok", true}, {"plan", plan}, {"steps", steps}}).dump()};
  });
  logger().info("Coordinator: ready (action=coordinator/task|preview, service=coordinator/stop)");
}

Coordinator::~Coordinator() {
  action_cancel_.store(true);
  drive_active_.store(false);
  server_.reset();
  preview_server_.reset();
  shutdown();
}

void Coordinator::emergency_stop() {
  dance_cancel_.store(true);
  action_cancel_.store(true);
  stop_drive();
  for (const char* service : {"vla/stop", "pick/stop", "nav/stop"}) {
    try {
      (void)context().services().call<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>(
          service, srf::msgs::TriggerRequest{});
    } catch (const std::exception&) {
    }
  }
  std::lock_guard<std::mutex> lock(move_mutex_);
  if (move_ && !move_goal_id_.empty()) move_->cancel(move_goal_id_);
  if (nav_ && !nav_goal_id_.empty()) nav_->cancel(nav_goal_id_);
  if (vla_ && !vla_goal_id_.empty()) vla_->cancel(vla_goal_id_);
  if (explore_ && !explore_goal_id_.empty()) explore_->cancel(explore_goal_id_);
  for (auto& [name, client] : behaviors_) {
    if (!behavior_goal_id_.empty()) client->cancel(behavior_goal_id_);
  }
  behavior_goal_id_.clear();
  move_goal_id_.clear();
  nav_goal_id_.clear();
  vla_goal_id_.clear();
  explore_goal_id_.clear();
}

void Coordinator::report(const std::string& requested, srf::Json fields) {
  // 취소(사람의 취소·새 명령의 선점)로 끝난 것은 실패가 아니다 → 스킬마다 고치지 않고 여기서 한 번에
  std::string stage = requested == "error" && cancelled() ? "cancelled" : requested;
  // sequence 의 중간 단계가 끝난 것은 전체 끝이 아니다 (실패·보류·취소는 그대로 전체 끝)
  if (stage == "done" && sequence_depth_ > 0) stage = "step_done";
  srf::Json out = fields.is_object() ? std::move(fields) : srf::Json::object();
  out["task_id"] = static_cast<std::int64_t>(task_id_);
  out["stage"] = stage;
  const std::string json = out.dump();
  std::lock_guard<std::mutex> lock(task_mutex_);
  const bool final = stage == "done" || stage == "error" || stage == "hold" || stage == "cancelled" ||
                     stage == "unverified";
  if (final) final_json_ = json;
  // 진행은 같은 단계면 0.3 s 에 한 번만 (nav2·VLA 피드백이 수십 Hz 라 화면·기록이 넘친다). 끝·단계 변화·계획은 늘 보낸다.
  const double t = now();
  if (!final && stage != "steps" && stage != "notice" && stage == last_stage_ && t - last_report_ < 0.3) return;
  last_stage_ = stage;
  last_report_ = t;
  if (current_ != nullptr) current_->publish_feedback(srf::msgs::String{json});
  // 누가 맡긴 작업이든(사람·스케줄) 화면이 볼 수 있게 같은 내용을 토픽으로도 (goal_id·문장 포함)
  srf::Json broadcast = parsed(json);
  broadcast["goal_id"] = goal_id_;
  broadcast["text"] = text_;
  publish<srf::msgs::String>("coordinator/status", srf::msgs::String{broadcast.dump()});
}

srf::msgs::String Coordinator::execute(TaskHandle& handle) {
  const std::string text = srf::strings::trim(handle.goal().data);
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    current_ = &handle;
    final_json_.clear();
    task_id_ = next_id_.fetch_add(1);
    goal_id_ = handle.goal_id();
    text_ = srf::strings::trim(handle.goal().data);
  }
  action_cancel_.store(false);
  dance_cancel_.store(false);
  {
    std::lock_guard<std::mutex> lock(context_mutex_);
    action_front_baseline_.store(parsed(robot_context_)["lidar"]["front"].as_double(0.0));
  }
  // 취소 요청을 하던 동작에도 전한다
  std::atomic<bool> finished{false};
  std::thread watcher([&] {
    while (!finished.load()) {
      if (handle.is_cancel_requested() && !action_cancel_.load()) emergency_stop();
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
  report("thinking", fields({{"text", text}}));
  std::string error;
  srf::Json reply;
  if (const auto ruled = rule_plan(text)) {
    reply = fields({{"ok", true}, {"source", "rule"}, {"model", "rule"}, {"plan", *ruled}});
  } else {
    reply = parsed(ask("llm/parse", text, 60.0, error, [this, &handle] { return handle.is_cancel_requested(); }));
  }
  if (!error.empty() || !reply["ok"].as_bool()) {
    report("error", fields({{"error", error.empty() ? reply["error"].as_string("llm 실패") : error}}));
  } else {
    const srf::Json plan = checked(reply["plan"]);
    report("plan", fields({{"source", reply["source"]}, {"model", reply["model"]}, {"plan", plan}}));
    {
      std::lock_guard<std::mutex> lock(plan_mutex_);
      plan_ = fields({{"text", text}});
    }
    dispatch(plan);
    // 취소돼 스킬이 끝 보고 없이 돌아온 경우 (주행·춤 등) → 화면이 '실행 중' 에 머물지 않게 여기서 한 번에
    bool reported = false;
    {
      std::lock_guard<std::mutex> lock(task_mutex_);
      reported = !final_json_.empty();
    }
    if (!reported && (cancelled() || handle.is_cancel_requested())) {
      report("cancelled", fields({{"tool", plan["intent"]}}));
    }
  }
  finished.store(true);
  watcher.join();
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    const std::string stage = parsed(final_json_)["stage"].as_string("done");
    finish_plan(handle.is_cancel_requested() ? "cancelled"
                : stage == "done"            ? "done"
                : stage == "hold" || stage == "unverified" ? "hold"
                                             : "failed");
  }
  std::lock_guard<std::mutex> lock(task_mutex_);
  current_ = nullptr;
  if (final_json_.empty()) final_json_ = fields({{"task_id", static_cast<std::int64_t>(task_id_)}, {"stage", "done"}}).dump();
  return srf::msgs::String{final_json_};
}

void Coordinator::wait_drive() {
  while (drive_active_.load() && !cancelled()) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  if (cancelled()) stop_drive();
}

bool Coordinator::navigate_to_marker(const std::string& marker, std::string& error) {
  srf::msgs::MapMarker target;
  std::string actual = marker;
  {
    std::lock_guard<std::mutex> lock(markers_mutex_);
    if (markers_seen_) {
      // 바구니/매트/패널 중심은 로봇이 들어갈 수 없는 물체 위치다. 앞(approach) 마커로 간다.
      static const std::set<std::string> kNeedApproach{"work_mat", "bin_can", "bin_pet", "bin_paper",
                                                        "call_panel", "button_supply", "button_empty"};
      if (kNeedApproach.count(marker) != 0 &&
          srf::nodes::find_marker(markers_, marker + "_approach") != nullptr) {
        actual = marker + "_approach";
      }
    }
    const auto* found = markers_seen_ ? srf::nodes::find_marker(markers_, actual) : nullptr;
    if (found == nullptr) {
      error = "지도 마커가 없다: " + actual;
      return false;
    }
    target = *found;
  }
  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header = srf::msgs::Header{now(), target.frame_id.empty() ? "map" : target.frame_id};
  goal.pose.pose = target.pose;
  report("navigating", fields({{"marker", actual}}));
  try {
    const auto handle = nav_->send_goal(goal, [this, actual](const srf::msgs::nav2::NavigateToPoseFeedback& feedback) {
      report("navigating", fields({{"marker", actual}, {"remaining", feedback.distance_remaining}}));
    });
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      nav_goal_id_ = handle->goal_id();
    }
    const auto result = handle->result(180.0);
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      nav_goal_id_.clear();
    }
    if (result.status == srf::GoalStatus::Succeeded) return true;
    if (result.status == srf::GoalStatus::Accepted) {  // 시간 안에 끝을 안 알렸다 → 뒤늦게 움직이지 않게 취소
      nav_->cancel(handle->goal_id());
      error = "이동 응답 없음 (180 s): " + actual;
      return false;
    }
    error = cancelled() ? "취소" : "이동 실패: " + actual;
    if (const auto* nav = std::any_cast<srf::msgs::nav2::NavigateToPoseResult>(&result.result);
        nav != nullptr && !nav->error_msg.empty()) {
      error += " (" + nav->error_msg + ")";
    }
  } catch (const std::exception& exception) {
    error = std::string("nav 없음: ") + exception.what();
  }
  return false;
}

std::optional<std::string> Coordinator::vla_execute(const std::string& goal_json, std::string& error) {
  try {
    const auto handle = vla_->send_goal(srf::msgs::String{goal_json}, [this](const srf::msgs::String& feedback) {
      report("vla", fields({{"vla", parsed(feedback.data)}}));
    });
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      vla_goal_id_ = handle->goal_id();
    }
    const auto result = handle->result(120.0);
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      vla_goal_id_.clear();
    }
    if (result.status == srf::GoalStatus::Accepted) {  // 응답 없음 → 취소하고 멈춘다
      vla_->cancel(handle->goal_id());
      error = "VLA 응답 없음 (120 s)";
      return std::nullopt;
    }
    const auto* data = std::any_cast<srf::msgs::String>(&result.result);
    const std::string json = data != nullptr ? data->data : std::string{};    const srf::Json reply = parsed(json);
    if (result.status == srf::GoalStatus::Succeeded && reply["ok"].as_bool()) return json;
    error = cancelled() ? "취소" : reply["error"].as_string("vla 실패");
  } catch (const std::exception& exception) {
    error = std::string("vla 노드 없음: ") + exception.what();
  }
  return std::nullopt;
}

// 스케줄 스킬 → scheduler 서비스 (등록·수정·조회는 바로 끝나는 요청이라 서비스, 실행되는 작업은 action 으로 나에게 온다)
void Coordinator::schedule(const srf::Json& plan) {
  const std::string intent = plan["intent"].as_string();
  const std::string method = intent.substr(std::string("schedule_").size());
  srf::Json request = srf::Json::object();
  request["name"] = plan["name"];
  std::string when = plan["when"].as_string();
  // "@in 10m" 은 LLM 이 날짜 계산을 틀리지 않게 받는 상대 시각 → 지금 + 그만큼 = @at
  if (when.rfind("@in", 0) == 0) {
    const std::string amount = srf::strings::trim(when.substr(3));
    const auto number = srf::strings::to_int(amount.substr(0, amount.size() - 1));
    const char unit = amount.empty() ? 'm' : amount.back();
    const long long seconds = number ? *number * (unit == 'h' ? 3600 : unit == 's' ? 1 : 60) : -1;
    if (seconds <= 0) {
      report("error", fields({{"tool", intent}, {"error", "시각 형식이 아니다: " + when}}));
      return;
    }
    // 분 단위로 올림 (@at 은 분까지)
    const std::time_t at = (std::time(nullptr) + seconds + 59) / 60 * 60;
    when = "@at " + srf::nodes::local_minute(at);
  }
  if (method == "add") {
    request["cron"] = when;
    request["goal"] = plan["task"];
  } else if (method == "update") {
    if (!when.empty()) request["cron"] = when;
    if (plan.contains("task")) request["goal"] = plan["task"];
    if (plan.contains("enabled")) request["enabled"] = plan["enabled"];
  } else if (method == "history") {
    request["limit"] = 10;
  }
  step(0, "running");
  srf::Json reply;
  try {
    reply = parsed(context().services().call<srf::msgs::String, srf::msgs::String>("scheduler/" + method,
                                                                                     srf::msgs::String{request.dump()}).data);
  } catch (const std::exception& error) {
    step(0, "failed");
    report("error", fields({{"tool", intent}, {"error", std::string("scheduler 노드 없음: ") + error.what()}}));
    return;
  }
  if (!reply["ok"].as_bool()) {
    step(0, "failed", reply["error"]);
    report("error", fields({{"tool", intent}, {"error", reply["error"].as_string("실패")}}));
    return;
  }
  // 사람이 읽을 답 한 줄씩
  std::string answer;
  const auto job_line = [](const srf::Json& j) {
    return j["name"].as_string() + ": " + j["cron"].as_string() + " → " + j["goal"].as_string() +
           (j["enabled"].as_bool(true) ? "" : " (꺼짐)") + (j["next_run"].as_string().empty() ? "" : " · 다음 " + j["next_run"].as_string()) +
           (j["last_state"].as_string().empty() ? "" : " · 마지막 " + j["last_state"].as_string()) +
           (j["running"].as_bool() ? " · 지금 실행 중" : "");
  };
  if (reply.contains("job")) answer = job_line(reply["job"]);
  for (const auto& j : reply["jobs"].as_array()) answer += (answer.empty() ? "" : "\n") + job_line(j);
  for (const auto& r : reply["runs"].as_array()) {
    answer += (answer.empty() ? "" : "\n") + r["started"].as_string() + " " + r["job"].as_string() + " " + r["state"].as_string() +
              " (" + std::to_string(r["seconds"].as_int()) + " s)";
  }
  if (method == "list" && answer.empty()) answer = "등록된 스케줄이 없다";
  if (method == "history" && answer.empty()) answer = "기록이 없다";
  step(0, "done");
  srf::Json out = fields({{"tool", intent}, {"answer", answer.empty() ? method + " ok" : answer}, {"result", reply}});
  report("done", std::move(out));
}

// 숨기·접근 (nav_behavior action): 진행은 feedback, 끝은 result, 취소는 emergency_stop 이 goal 취소
void Coordinator::nav_behavior(const std::string& intent) {
  try {
    const auto handle = behaviors_.at(intent)->send_goal(srf::msgs::String{"{}"}, [this, intent](const srf::msgs::String& feedback) {
      srf::Json progress = parsed(feedback.data);
      progress["tool"] = intent;
      report("executing", std::move(progress));
    });
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      behavior_goal_id_ = handle->goal_id();
    }
    const auto result = handle->result(120.0);
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      behavior_goal_id_.clear();
    }
    const auto* data = std::any_cast<srf::msgs::String>(&result.result);
    srf::Json reply = parsed(data != nullptr ? data->data : std::string{});
    if (result.status == srf::GoalStatus::Succeeded && reply["ok"].as_bool()) {
      report("done", fields({{"tool", intent}}));
      return;
    }
    const std::string error = result.status == srf::GoalStatus::Accepted ? "응답 없음 (120 s)" : reply["error"].as_string("실패");
    if (result.status == srf::GoalStatus::Accepted) behaviors_.at(intent)->cancel(handle->goal_id());
    report("error", fields({{"tool", intent}, {"error", error}}));
  } catch (const std::exception& exception) {
    report("error", fields({{"tool", intent}, {"error", std::string("nav_behavior 노드 없음: ") + exception.what()}}));
  }
}

// 분리수거 미션: 대상이 없어질 때까지 [매트로 → 고르기 → 집기 → 바구니로 → 넣기]. 보류는 멈추고 이유를 남긴다.
// 호출 버튼 누르기: 패널 접근 자세로 이동 → VLA press (버튼 마커가 목표). step_offset = 이 일의 첫 단계 칸
bool Coordinator::press_button(const std::string& action, std::size_t step_offset, std::string& error) {
  const std::string button = "button_" + action;
  step(step_offset, "running");
  if (!navigate_to_marker("call_panel_approach", error)) {
    step(step_offset, "failed", srf::Json(error));
    return false;
  }
  step(step_offset, "done");
  step(step_offset + 1, "running");
  report("pressing", fields({{"button", button}}));
  const std::string instruction = action == "supply" ? "press the supply button" : "press the empty bins button";
  if (!vla_execute(fields({{"kind", "press"}, {"instruction", instruction}, {"bin", button}}).dump(), error)) {
    step(step_offset + 1, "failed", srf::Json(error));
    error = "버튼 누르기 실패: " + error;
    return false;
  }
  step(step_offset + 1, "done");
  if (action == "empty") bin_counts_.clear();  // 작업자가 비운다
  notify(action == "supply" ? "리필을 요청했어요" : "바구니 비우기를 요청했어요", "beep");
  return true;
}

void Coordinator::sort(const std::string& target, const std::string& where, const std::string& when_bin_full) {
  srf::Json placed = srf::Json::object();
  srf::Json holds = srf::Json::array();
  // 끝 보고: 넣은 개수·보류 목록 + extra
  const auto summary = [&](Fields extra) {
    srf::Json out = fields({{"tool", "sort"}, {"target", target}, {"placed", placed}, {"holds", holds}});
    for (const auto& [key, value] : extra) out[key] = value;
    return out;
  };
  constexpr int kMaxItems = 12;  // 무한 반복 방지 (매트 하나에 이보다 많이 놓이지 않는다)
  for (int round = 0; round < kMaxItems; ++round) {
    std::string error;
    if (cancelled()) {
      report("error", summary({{"error", "취소"}}));
      return;
    }
    const bool here = where == "here";
    if (here && round > 0) break;  // "앞에 있는 것" 은 하나만
    const std::string r = "#" + std::to_string(round + 1) + " ";
    const std::size_t s_nav = add_step(r + (here ? "지금 자리에서" : "작업 매트로 이동")),
                      s_select = add_step(r + "VLM 고르기 (보류면 멈춤)"), s_pick = add_step(r + "VLA 집기"),
                      s_pick_verify = add_step(r + "집기 확인 (새 관측)"),
                      s_bin = add_step(r + "바구니로 이동"), s_place = add_step(r + "VLA 넣기"),
                      s_verify = add_step(r + "배치 확인 (새 관측)");
    step(s_nav, "running");
    if (!here && !navigate_to_marker("work_mat_approach", error)) {
      step(s_nav, "failed", srf::Json(error));
      report("error", summary({{"error", error}}));
      return;
    }
    step(s_nav, "done");
    step(s_select, "running");
    srf::Json selected;
    int select_attempts = 0;
    // 인식 실패(특히 absent)는 새 관측으로 최대 2회 더 시도한다 (발제 재시도 규칙).
    for (; select_attempts < 3; ++select_attempts) {
      report("selecting", fields({{"round", round + 1}, {"target", target}, {"attempt", select_attempts + 1}}));
      selected = parsed(ask("vlm/select", fields({{"target", target}}).dump(), 60.0, error,
                            [this] { return cancelled(); }));
      if (!error.empty()) break;
      const std::string decision = selected["decision"].as_string("hold");
      const std::string reason = selected["reason"].as_string("unknown");
      if (decision == "select" || reason != "absent") break;
      if (select_attempts < 2) {
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
      }
    }
    if (!error.empty()) {
      report("error", summary({{"error", error}}));
      return;
    }
    const std::string decision = selected["decision"].as_string("hold");
    const std::string reason = selected["reason"].as_string("unknown");
    step(s_select, decision == "select" ? "done" : reason == "absent" ? "done" : "failed",
         fields({{"decision", decision}, {"reason", reason}, {"attempts", static_cast<std::int64_t>(select_attempts)}}));
    if (decision != "select") {
      holds.push(selected);
      if (reason == "absent") {  // 더 없다 → 끝
        report("done", summary({{"finished", "absent"}}));
      } else {                   // 모호·불확실 → 뒤 동작을 막고 사람에게 알린다 (발제 필수)
        notify("보류: " + reason + " — 사람이 확인해 주세요", "alarm");
        report("hold", summary({{"reason", reason}, {"vlm", selected}}));
      }
      return;
    }
    const std::string category = selected["target"]["category"].as_string("can");
    // 그 바구니가 꽉 찼나 (넣은 개수 vs 마커 capacity). 집기 전에 정한다 — 쥔 채로 버튼을 누르지 않게.
    // ponytail: 개수는 이 coordinator 가 넣은 것만 센다 (사람이 넣거나 비운 것은 모른다). 카메라로 채움을 재면 그걸로.
    const std::string bin = "bin_" + category;
    int capacity = 5;
    {
      std::lock_guard<std::mutex> lock(markers_mutex_);
      if (const auto* m = srf::nodes::find_marker(markers_, bin)) {
        capacity = static_cast<int>(srf::nodes::marker_property_number(m->properties, "capacity").value_or(5));
      }
    }
    if (bin_counts_[bin] >= capacity) {
      if (when_bin_full != "request_empty") {
        notify(bin + " 이 꽉 찼어요 — 비워 주세요", "alarm");
        report("hold", summary({{"reason", "bin_full"}, {"bin", bin}, {"count", bin_counts_[bin]}, {"capacity", capacity}}));
        return;
      }
      const std::size_t s_call = add_step(r + "바구니 꽉 참 → 호출 패널로 이동");
      (void)add_step(r + "VLA 로 '비우기' 버튼 누르기");
      if (!press_button("empty", s_call, error)) {
        report("error", summary({{"error", error}}));
        return;
      }
      if (!here && !navigate_to_marker("work_mat_approach", error)) {  // 다시 매트로 (고른 물체를 집으러)
        report("error", summary({{"error", error}}));
        return;
      }
      continue;  // 자리를 옮겼으니 다시 고른다
    }
    if (selected["target_xyz"].as_array().size() != 3) {
      report("hold", summary({{"reason", "no_depth"}, {"vlm", selected}}));
      return;
    }
    step(s_pick, "running");
    bool picked = false;
    int pick_attempts = 0;
    // 집기 실패는 현재 상태를 다시 보며 최대 2회 더 시도한다 (발제 재시도 규칙).
    for (; pick_attempts < 3; ++pick_attempts) {
      report("picking", fields({{"category", category}, {"vlm", selected},
                                {"attempt", static_cast<std::int64_t>(pick_attempts + 1)}}));
      picked = vla_execute(fields({{"kind", "pick"}, {"instruction", std::string("pick up the ") + category_word(category)},
                                   {"target_xyz", selected["target_xyz"]}, {"bin", "bin_" + category}})
                               .dump(),
                           error)
                   .has_value();
      if (picked && !cancelled()) {
        // 정책이 멈췄다고 끝난 게 아니다: 새 관측으로 손에 쥐었는지 확인한다 (발제 결과 확인).
        srf::Json verification;
        std::string verify_error;
        picked = verify_pick(category, verification, verify_error);
        if (!picked) {
          error = verify_error.empty() ? "집기 확인 실패" : verify_error;
          report("pick_unverified", fields({{"category", category}, {"attempt", static_cast<std::int64_t>(pick_attempts + 1)},
                                            {"vlm", verification}}));
        } else {
          step(s_pick_verify, "done", verification);
        }
      }
      if (picked || cancelled()) break;
      if (pick_attempts < 2) {
        // 다시 본다: 놓친 뒤 물체가 굴렀거나 처음 위치가 틀렸을 수 있다. 같은 분류면 새 위치로 고친다.
        std::string observe_error;
        const srf::Json again = parsed(ask("vlm/select", fields({{"target", target}}).dump(), 60.0, observe_error,
                                           [this] { return cancelled(); }));
        if (observe_error.empty() && again["decision"].as_string("hold") == "select" &&
            again["target_xyz"].as_array().size() == 3 && again["target"]["category"].as_string() == category) {
          selected = again;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
    }
    if (!picked) {
      step(s_pick, "failed", fields({{"error", error}, {"attempts", static_cast<std::int64_t>(pick_attempts + 1)}}));
      report("error", summary({{"error", "집기 실패: " + error}}));
      return;
    }
    step(s_pick, "done", fields({{"attempts", static_cast<std::int64_t>(pick_attempts + 1)}}));
    // 캔을 든 채 팔을 앞에 두면 라이다/충돌 모니터가 막혀 Nav2가 recovery에 빠진다.
    // 바구니로 가기 전에 팔을 접어(stow) 라이다 앞을 비운다. 그리퍼는 유지한다.
    send_arm_preset("stow");
    step(s_bin, "running");
    if (!navigate_to_marker("bin_" + category + "_approach", error)) {
      report("error", summary({{"error", error}}));
      return;
    }
    step(s_bin, "done");
    step(s_place, "running");
    bool placed_ok = false;
    int place_attempts = 0;
    for (; place_attempts < 3; ++place_attempts) {
      report("placing", fields({{"category", category}, {"attempt", static_cast<std::int64_t>(place_attempts + 1)}}));
      placed_ok = vla_execute(fields({{"kind", "place"},
                                      {"instruction", std::string("put the ") + category_word(category) + " in the " + category + " bin"},
                                      {"bin", "bin_" + category}})
                                  .dump(),
                              error)
                      .has_value();
      if (placed_ok || cancelled()) break;
      if (place_attempts < 2) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
      }
    }
    if (!placed_ok) {
      step(s_place, "failed", fields({{"error", error}, {"attempts", static_cast<std::int64_t>(place_attempts + 1)}}));
      report("error", summary({{"error", "넣기 실패: " + error}}));
      return;
    }
    step(s_place, "done", fields({{"attempts", static_cast<std::int64_t>(place_attempts + 1)}}));
    // 새 관측으로 바구니 안/그리퍼 분리를 확인한다. 못 하면 성공으로 세지 않는다.
    step(s_verify, "running");
    srf::Json verification;
    std::string verify_error;
    if (!verify_place(category, verification, verify_error)) {
      step(s_verify, "unverified", fields({{"error", verify_error}, {"vlm", verification}}));
      report("unverified", summary({{"reason", "verify_failed"}, {"category", category}, {"vlm", verification}}));
      return;
    }
    step(s_verify, "done", verification);
    placed[category] = placed[category].as_double() + 1;
    ++bin_counts_[bin];
    report("placed", summary({{"verified", true}}));
  }
  report("done", summary({{"finished", "limit"}}));
}

bool Coordinator::verify_pick(const std::string& category, srf::Json& detail, std::string& error) {
  // 시뮬레이터 truth가 있으면 그것으로 검증한다. D435가 그리퍼를 못 보는 위치라
  // VLM yes/no 는 pick 성공을 자주 놓친다. 실기(truth 없음)에서는 아래 VLM으로 간다.
  {
    std::string truth;
    {
      std::lock_guard<std::mutex> lock(truth_mutex_);
      truth = truth_json_;
    }
    if (!truth.empty()) {
      const auto document = srf::Json::parse(truth);
      if (document && document->is_object()) {
        for (const auto& item : (*document)["items"].as_array()) {
          if (item["category"].as_string() != category) continue;
          if (item["state"].as_string() == "held") {
            detail = fields({{"source", "sim_truth"}, {"answer", "held"}});
            return true;
          }
        }
        detail = fields({{"source", "sim_truth"}, {"answer", "not held"}});
        return false;
      }
    }
  }
  const std::string question =
      "Is the robot holding the " + std::string(category_word(category)) + " in its gripper? Answer yes or no.";
  error.clear();
  const std::string answer = ask("vlm/query", question, 30.0, error, [this] { return cancelled(); });
  if (!error.empty()) {
    return false;
  }
  std::string lowered = answer;
  for (char& character : lowered) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  const bool verified = lowered.find("yes") != std::string::npos ||
                        lowered.find("true") != std::string::npos ||
                        lowered.find("예") != std::string::npos;
  detail = fields({{"question", question}, {"answer", answer}, {"verified", verified}});
  return verified;
}

bool Coordinator::verify_place(const std::string& category, srf::Json& detail, std::string& error) {
  {
    std::string truth;
    {
      std::lock_guard<std::mutex> lock(truth_mutex_);
      truth = truth_json_;
    }
    if (!truth.empty()) {
      const auto document = srf::Json::parse(truth);
      if (document && document->is_object()) {
        for (const auto& item : (*document)["items"].as_array()) {
          if (item["category"].as_string() != category) continue;
          if (item["state"].as_string() == "bin" && item["bin"].as_string() == category) {
            detail = fields({{"source", "sim_truth"}, {"answer", "in_bin"}});
            return true;
          }
        }
        detail = fields({{"source", "sim_truth"}, {"answer", "not_in_bin"}});
        return false;
      }
    }
  }
  const std::string question =
      "Is the " + std::string(category_word(category)) + " inside the " + category + " bin? Answer yes or no.";
  error.clear();
  const std::string answer = ask("vlm/query", question, 30.0, error, [this] { return cancelled(); });
  if (!error.empty()) {
    return false;
  }
  std::string lowered = answer;
  for (char& character : lowered) {
    character = static_cast<char>(std::tolower(static_cast<unsigned char>(character)));
  }
  const bool verified = lowered.find("yes") != std::string::npos ||
                        lowered.find("true") != std::string::npos ||
                        lowered.find("예") != std::string::npos;
  detail = fields({{"question", question}, {"answer", answer}, {"verified", verified}});
  return verified;
}

// 탐사: 지도를 새로 만들며(SLAM) 프론티어를 따라 돌아다니고, 본 것을 지도 마커로 계속 고친다.
void Coordinator::explore() {
  const double max_seconds = explore_max_seconds_.value();
  const double observe_period = explore_observe_period_.value();
  const double merge_radius = explore_merge_radius_.value();
  struct Seen {
    std::string name, category, label;
    double x = 0.0, y = 0.0, z = 0.0;
    int count = 0;
  };
  std::vector<Seen> seen;
  int rounds = 0, vlm_errors = 0;
  // 1) SLAM 을 지도 만들기로 (map_catalog 가 옛 지도와 그 마커를 내린다)
  report("mapping", fields({{"slam", "mapping"}}));
  step(0, "running");
  try {
    const auto ok = context().services().call<srf::msgs::String, srf::msgs::Bool>("map_catalog/set_slam_mode",
                                                                               srf::msgs::String{"mapping"});
    if (!ok.data) {
      step(0, "failed");
      report("error", fields({{"tool", "explore"}, {"error", "SLAM 을 지도 만들기로 바꾸지 못했다"}}));
      return;
    }
  } catch (const std::exception& error) {
    report("error", fields({{"tool", "explore"}, {"error", std::string("map_catalog 없음: ") + error.what()}}));
    return;
  }
  step(0, "done");
  // 2) 프론티어 탐사 주행
  step(1, "running");
  step(2, "running");
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::String, srf::msgs::String, srf::msgs::String>> run;
  try {
    run = explore_->send_goal(srf::msgs::String{fields({{"max_seconds", max_seconds}}).dump()},
                              [this](const srf::msgs::String& feedback) {
                                report("exploring", fields({{"explore", parsed(feedback.data)}}));
                              });
    std::lock_guard<std::mutex> lock(move_mutex_);
    explore_goal_id_ = run->goal_id();
  } catch (const std::exception& error) {
    report("error", fields({{"tool", "explore"}, {"error", std::string("explore 노드 없음: ") + error.what()}}));
    return;
  }
  // 3) 가는 동안 보고, 본 것을 지도 마커로
  const auto observe = [&] {
    std::string error;
    const srf::Json detected = parsed(ask("vlm/detect", "{}", 60.0, error, [this] { return cancelled(); }));
    ++rounds;
    if (!error.empty() || detected.contains("error")) {
      ++vlm_errors;
      report("observing", fields({{"round", rounds}, {"error", error.empty() ? detected["error"] : srf::Json(error)}}));
      return;
    }
    srf::msgs::MapMarkers changed;
    changed.header = srf::msgs::Header{now(), "map"};
    int added = 0, updated = 0;
    for (const auto& object : detected["objects"].as_array()) {
      const auto& p = object["map_xyz"].as_array();
      if (p.size() != 3) continue;  // map 좌표가 없으면 (SLAM 이 아직 안 붙음) 건너뛴다
      const std::string category = object["category"].as_string("unknown");
      const double x = p[0].as_double(), y = p[1].as_double(), z = p[2].as_double();
      auto match = std::find_if(seen.begin(), seen.end(), [&](const Seen& s) {
        return s.category == category && std::hypot(s.x - x, s.y - y) < merge_radius;
      });
      if (match == seen.end()) {
        Seen fresh;
        fresh.category = category;
        fresh.label = object["label"].as_string();
        fresh.name = "seen_" + category + "_" + std::to_string(seen.size() + 1);
        seen.push_back(fresh);
        match = std::prev(seen.end());
        ++added;
      } else {
        ++updated;
      }
      // 본 위치들의 평균 (볼 때마다 조금씩 고쳐진다)
      match->x = (match->x * match->count + x) / (match->count + 1);
      match->y = (match->y * match->count + y) / (match->count + 1);
      match->z = (match->z * match->count + z) / (match->count + 1);
      ++match->count;
      if (match->label.empty()) match->label = object["label"].as_string();
      srf::msgs::MapMarker marker;
      marker.name = match->name;
      marker.kind = "observed";
      marker.frame_id = "map";
      marker.pose.position = {match->x, match->y, match->z};
      marker.pose.orientation.w = 1.0;
      marker.scale = {0.1, 0.1, 0.1};
      marker.properties = {{"category", match->category}, {"label", match->label},
                           {"seen", std::to_string(match->count)}, {"source", "vlm"}};
      changed.markers.push_back(std::move(marker));
    }
    if (!changed.markers.empty()) {
      try {
        (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", changed);
      } catch (const std::exception& exception) {
        report("observing", fields({{"round", rounds}, {"error", std::string("map_marker 없음: ") + exception.what()}}));
        return;
      }
    }
    report("observing", fields({{"round", rounds}, {"added", added}, {"updated", updated},
                                {"markers", static_cast<std::int64_t>(seen.size())}}));
  };
  srf::Json explored;
  // explore 는 max_seconds 안에 끝을 알린다. 그보다 1분 더 지나도 소식이 없으면 응답 없음 (노드가 죽었다)
  const double deadline = now() + max_seconds + 60.0;
  while (true) {
    const auto outcome = run->result(observe_period);
    if (outcome.status == srf::GoalStatus::Accepted && now() > deadline) {
      explore_->cancel(run->goal_id());
      report("error", fields({{"tool", "explore"}, {"error", "탐사 응답 없음"}, {"markers", static_cast<std::int64_t>(seen.size())}}));
      return;
    }
    if (cancelled()) {
      explore_->cancel(run->goal_id());
      report("error", fields({{"tool", "explore"}, {"error", "취소"}, {"markers", static_cast<std::int64_t>(seen.size())}}));
      return;
    }
    if (outcome.status != srf::GoalStatus::Accepted) {
      const auto* data = std::any_cast<srf::msgs::String>(&outcome.result);
      explored = parsed(data != nullptr ? data->data : std::string("{}"));
      break;
    }
    observe();
  }
  observe();  // 마지막 자리에서 한 번 더
  {
    std::lock_guard<std::mutex> lock(move_mutex_);
    explore_goal_id_.clear();
  }
  step(1, explored["ok"].as_bool() ? "done" : "failed", explored["reason"]);
  step(2, "done", fields({{"markers", static_cast<std::int64_t>(seen.size())}, {"rounds", rounds}}));
  // 3) 프론티어가 다 없어졌으면(닫힌 공간) 지도·마커를 저장하고 알린다
  std::string saved_as;
  if (explored["reason"].as_string() == "complete") {
    step(3, "running");
    if (save_map("", saved_as)) {
      step(3, "done", srf::Json(saved_as));
      notify("탐사 끝: 닫힌 공간 — 지도 '" + saved_as + "' 와 마커 " + std::to_string(seen.size()) + "개 저장", "success");
    } else {
      step(3, "failed");
      notify("탐사는 끝났는데 지도 저장에 실패했다", "alarm");
    }
  } else {
    step(3, "skipped", srf::Json("닫힌 공간이 아니다 (" + explored["reason"].as_string() + ") — 저장하려면 '저장해'"));
  }
  srf::Json list = srf::Json::array();
  for (const auto& s : seen) {
    list.push(fields({{"name", s.name}, {"category", s.category}, {"label", s.label}, {"seen", s.count},
                      {"x", s.x}, {"y", s.y}}));
  }
  report("done", fields({{"tool", "explore"}, {"explore", explored}, {"markers", list}, {"rounds", rounds},
                         {"vlm_errors", vlm_errors}, {"saved", saved_as}}));
}

// llm 이 고를 수 있는 스킬 (이름·인자·설명·예시). 여기 없는 것은 실행하지 않는다.
srf::Json Coordinator::skills() {
  // required: 안전한 기본값이 없는 인자 — 빠지면 coordinator 가 실행하지 않는다 (checked)
  const auto arg = [](const char* type, const char* description, std::vector<const char*> choices = {},
                      bool required = false) {
    srf::Json out = fields({{"type", type}, {"description", description}});
    for (const auto* c : choices) out["enum"].push(c);
    if (required) out["required"] = true;
    return out;
  };
  // examples: (사람 말 → 이 스킬의 출력) 쌍. 작은 모델은 설명보다 예시를 따라 한다.
  const auto skill = [](const char* name, const char* description, srf::Json args,
                        std::vector<std::pair<const char*, const char*>> examples) {
    srf::Json out = fields({{"name", name}, {"description", description}, {"args", std::move(args)}});
    out["examples"] = srf::Json::array();
    for (const auto& [say, plan] : examples) {
      out["examples"].push(fields({{"say", say}, {"plan", srf::Json::parse(plan).value_or(srf::Json())}}));
    }
    return out;
  };
  srf::Json list = srf::Json::array();
  list.push(skill("drive", "move or turn the base. left/right turns in place by degrees (default 90)",
                  fields({{"direction", arg("string", "", {"forward", "backward", "left", "right"}, true)},
                          {"meters", arg("number", "distance in METERS for forward/backward (50cm = 0.5)")},
                          {"degrees", arg("number", "angle for left/right")}}),
                  {{"앞으로 1m 가", R"({"intent":"drive","direction":"forward","meters":1})"},
                   {"뒤로 20센티 가", R"({"intent":"drive","direction":"backward","meters":0.2})"},
                   {"왼쪽으로 90도 돌아", R"({"intent":"drive","direction":"left","degrees":90})"}}));
  list.push(skill("stop", "stop everything now (current task, base, arm)", srf::Json::object(),
                  {{"멈춰", R"({"intent":"stop"})"}}));
  list.push(skill("arm_preset", "move the arm to a preset pose",
                  fields({{"preset", arg("string", "", {"home", "stow"}, true)}}),
                  {{"팔 접어", R"({"intent":"arm_preset","preset":"stow"})"},
                   {"팔 펴", R"({"intent":"arm_preset","preset":"home"})"}}));
  list.push(skill("buzzer", "play a sound or melody on the buzzer (singing = melody)",
                  fields({{"melody", arg("string", "", {"beep", "success", "alarm", "mario_death"}, true)}}),
                  {{"삐 소리 내", R"({"intent":"buzzer","melody":"beep"})"},
                   {"노래 불러줘", R"({"intent":"buzzer","melody":"success"})"}}));
  list.push(skill("dance", "body motion for fun (moves the base and arm)",
                  fields({{"style", arg("string", "", {"dance", "spin", "wiggle", "bow", "celebrate", "show", "wave"}, true)}}),
                  {{"춤춰", R"({"intent":"dance","style":"dance"})"}, {"인사해", R"({"intent":"dance","style":"bow"})"}}));
  list.push(skill("vlm_query", "ask the camera VLM about what the robot sees right now (only questions the camera "
                               "can answer; not weather, time or general knowledge)",
                  fields({{"question", arg("string", "the question in the user's words", {}, true)}}),
                  {{"앞에 뭐가 보여?", R"({"intent":"vlm_query","question":"앞에 뭐가 보여?"})"}}));
  list.push(skill("sort", "recycling mission: pick recyclables and put each into its bin. where=work_mat: go to the work "
                          "mat and repeat until none is left; where=here: only the one in front of the robot now. "
                          "when_bin_full: what to do if the bin for an item is full (request_empty = press the call "
                          "button to ask a worker to empty bins, then continue; stop = stop and tell)",
                  fields({{"target", arg("string", "", {"can", "pet", "paper", "all"}, true)},
                          {"where", arg("string", "default work_mat", {"work_mat", "here"})},
                          {"when_bin_full", arg("string", "default stop", {"stop", "request_empty"})}}),
                  {{"캔 넣어", R"({"intent":"sort","target":"can"})"},
                   {"캔 분리수거해", R"({"intent":"sort","target":"can"})"},
                   {"페트병 분리수거해", R"({"intent":"sort","target":"pet"})"},
                   {"종이 분리수거해", R"({"intent":"sort","target":"paper"})"},
                   {"전부 분리수거해", R"({"intent":"sort","target":"all"})"},
                   {"분리수거 진행해", R"({"intent":"sort","target":"all"})"},
                   {"앞에 있는 캔을 주워 분리수거해", R"({"intent":"sort","target":"can","where":"here"})"},
                   {"분리수거하다가 통이 꽉 차면 치워 달라고 요청해", R"({"intent":"sort","target":"all","when_bin_full":"request_empty"})"},
                   {"페트병 정리하고 바구니가 차면 비워 달라고 해", R"({"intent":"sort","target":"pet","when_bin_full":"request_empty"})"}}));
  list.push(skill("request_supply", "ask a worker to bring more items to the work mat (refill): go to the call panel and "
                                    "press the supply button with the gripper", srf::Json::object(),
                  {{"작업 리필 요청해", R"({"intent":"request_supply"})"}, {"물건 더 가져다 달라고 해", R"({"intent":"request_supply"})"}}));
  list.push(skill("request_empty", "ask a worker to empty the bins: go to the call panel and press the empty button",
                  srf::Json::object(), {{"바구니 비워 달라고 요청해", R"({"intent":"request_empty"})"}}));
  list.push(skill("sequence", "several skills one after another, in order (only when the user asks for more than one "
                              "thing, e.g. 'A and then B'). steps = the skill objects",
                  fields({{"steps", arg("array", "skill objects in order (not sequence)", {}, true)}}),
                  {{"분리수거하고 다 처리하고 나면 작업 리필 요청해",
                    R"({"intent":"sequence","steps":[{"intent":"sort","target":"all"},{"intent":"request_supply"}]})"},
                   {"캔 다 넣고 충전소로 가", R"({"intent":"sequence","steps":[{"intent":"sort","target":"can"},{"intent":"go_to","name":"충전소"}]})"}}));
  list.push(skill("explore", "drive around, build a new map with SLAM and record what the camera sees as map markers; "
                             "saves the map automatically when the area is closed",
                  srf::Json::object(), {{"주변을 둘러보며 환경을 조사해", R"({"intent":"explore"})"}}));
  list.push(skill("save_map", "save the current map and its markers (stops exploring first)",
                  fields({{"name", arg("string", "map name the user said; empty = automatic name")}}),
                  {{"지금까지 한 거 저장해", R"({"intent":"save_map","name":""})"},
                   {"지도를 작업장으로 저장해", R"({"intent":"save_map","name":"작업장"})"}}));
  list.push(skill("remember_place",
                  "remember the robot's current position as a NEW named place (map marker) with the name the user "
                  "said. role start = the initial position of this map: when the map is loaded later, the robot "
                  "assumes it starts there",
                  fields({{"name", arg("string", "the new place name in the user's words (role start: empty = start)")},
                          {"role", arg("string", "start = initial position, place = ordinary place (default)", {"place", "start"})}}),
                  {{"여기를 충전소로 기억해", R"({"intent":"remember_place","name":"충전소","role":"place"})"},
                   {"이 자리를 작업대라고 기억해", R"({"intent":"remember_place","name":"작업대","role":"place"})"},
                   {"지금 위치를 기억해", R"({"intent":"remember_place","name":"","role":"place"})"},
                   {"지금 위치를 초기 위치로 기억해", R"({"intent":"remember_place","name":"","role":"start"})"}}));
  list.push(skill("go_to", "navigate to a known place (a name from the known places list; the start position is the "
                           "place whose role is start)",
                  fields({{"name", arg("string", "a map marker name from the known places", {}, true)}}),
                  {{"작업대로 가", R"({"intent":"go_to","name":"작업대"})"}}));
  list.push(skill("hide", "move somewhere not visible from here (behind cover)", srf::Json::object(),
                  {{"숨어", R"({"intent":"hide"})"}}));
  list.push(skill("approach", "drive forward close to the wall/object ahead", srf::Json::object(),
                  {{"앞에 붙어", R"({"intent":"approach"})"}}));
  // 스케줄 (scheduler 노드): 정해진 시각에 task 문장을 나(coordinator)에게 다시 보낸다
  const char* kWhen = "when to run: crontab 'min hour day month weekday' (weekday 0=Sun), @daily, @hourly, "
                      "'@at YYYY-MM-DD HH:MM' (once), or '@in 10m' / '@in 2h' (once, from now)";
  list.push(skill("schedule_add", "register a repeating or one-time task (crontab-like). task = the command sentence to run then",
                  fields({{"name", arg("string", "short unique id, english snake_case", {}, true)},
                          {"when", arg("string", kWhen, {}, true)},
                          {"task", arg("string", "the command to run at that time, in the user's words", {}, true)}}),
                  {{"매일 아침 9시에 분리수거해", R"({"intent":"schedule_add","name":"daily_sort","when":"0 9 * * *","task":"전부 분리수거해"})"},
                   {"평일 오후 6시 반마다 지도 저장해", R"({"intent":"schedule_add","name":"weekday_save","when":"30 18 * * 1-5","task":"지금까지 한 거 저장해"})"},
                   {"30분마다 주변을 조사해", R"({"intent":"schedule_add","name":"explore_30m","when":"*/30 * * * *","task":"주변을 둘러보며 환경을 조사해"})"},
                   {"매주 월요일 오전 8시에 지도 저장해", R"({"intent":"schedule_add","name":"monday_save","when":"0 8 * * 1","task":"지도 저장해"})"},
                   {"10분 뒤에 충전소로 가", R"({"intent":"schedule_add","name":"dock_10m","when":"@in 10m","task":"충전소로 가"})"}}));
  list.push(skill("schedule_update", "change a registered schedule (when, task, or turn it on/off)",
                  fields({{"name", arg("string", "a name from the Schedules list", {}, true)},
                          {"when", arg("string", kWhen)},
                          {"task", arg("string", "new command sentence")},
                          {"enabled", arg("boolean", "false = pause, true = resume")}}),
                  {{"daily_sort 를 10시로 바꿔", R"({"intent":"schedule_update","name":"daily_sort","when":"0 10 * * *"})"},
                   {"아침 분리수거 스케줄 잠깐 꺼", R"({"intent":"schedule_update","name":"daily_sort","enabled":false})"}}));
  list.push(skill("schedule_remove", "delete a registered schedule",
                  fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                  {{"아침 분리수거 스케줄 지워", R"({"intent":"schedule_remove","name":"daily_sort"})"}}));
  list.push(skill("schedule_list", "tell the registered schedules (next run, last result, running now)", srf::Json::object(),
                  {{"스케줄 뭐 있어?", R"({"intent":"schedule_list"})"}}));
  list.push(skill("schedule_history", "tell past runs of schedules (success, failure, time)",
                  fields({{"name", arg("string", "a name from the Schedules list; empty = all")}}),
                  {{"아침 분리수거 잘 됐어?", R"({"intent":"schedule_history","name":"daily_sort"})"}}));
  list.push(skill("schedule_run", "run a registered schedule now (force)",
                  fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                  {{"daily_sort 지금 돌려", R"({"intent":"schedule_run","name":"daily_sort"})"}}));
  list.push(skill("schedule_cancel", "stop a running scheduled task (force)",
                  fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                  {{"돌고 있는 스케줄 취소해", R"({"intent":"schedule_cancel","name":"daily_sort"})"}}));
  return list;
}

void Coordinator::publish_plan() {
  std::string json;
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    json = plan_.dump();
  }
  publish<srf::msgs::String>("coordinator/plan", srf::msgs::String{json}, srf::QOS_LATCHED);
  report("steps", fields({{"plan", parsed(json)}}));
}

void Coordinator::begin_plan(const std::string& text, const srf::Json& plan, const std::vector<std::string>& steps) {
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    plan_ = fields({{"task_id", static_cast<std::int64_t>(task_id_)}, {"goal_id", goal_id_}, {"text", text}, {"intent", plan["intent"]},
                    {"args", plan}, {"state", "running"}});
    plan_["steps"] = srf::Json::array();
    for (const auto& name : steps) plan_["steps"].push(fields({{"name", name}, {"state", "pending"}}));
  }
  publish_plan();
}

std::size_t Coordinator::add_step(const std::string& name) {
  std::size_t index = 0;
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    index = plan_["steps"].as_array().size();
    plan_["steps"].push(fields({{"name", name}, {"state", "pending"}}));
  }
  publish_plan();
  return index - step_base_;  // step() 이 step_base_ 를 더한다 (sequence 의 한 단계 안에서도 같은 번호로)
}

void Coordinator::step(std::size_t relative, const std::string& state, srf::Json detail) {
  const std::size_t index = step_base_ + relative;  // sequence 면 지금 단계의 첫 칸부터
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    srf::Json steps = plan_["steps"];
    if (index >= steps.as_array().size()) return;
    srf::Json updated = srf::Json::array();
    for (std::size_t i = 0; i < steps.as_array().size(); ++i) {
      srf::Json item = steps.as_array()[i];
      if (i == index) {
        item["state"] = state;
        if (!detail.is_null()) item["detail"] = detail;
      }
      updated.push(std::move(item));
    }
    plan_["steps"] = std::move(updated);
  }
  publish_plan();
}

void Coordinator::finish_plan(const std::string& state) {
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    if (!plan_.contains("steps")) return;
    plan_["state"] = state;
    // 끝까지 못 간 단계: 진행 중이던 것은 실패(또는 취소), 남은 것은 건너뜀
    srf::Json updated = srf::Json::array();
    for (const auto& item : plan_["steps"].as_array()) {
      srf::Json copy = item;
      const std::string s = copy["state"].as_string();
      if (s == "running") copy["state"] = state == "done" ? "done" : state == "cancelled" ? "cancelled" : "failed";
      else if (s == "pending") copy["state"] = "skipped";
      updated.push(std::move(copy));
    }
    plan_["steps"] = std::move(updated);
  }
  std::string json;
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    json = plan_.dump();
  }
  publish<srf::msgs::String>("coordinator/plan", srf::msgs::String{json}, srf::QOS_LATCHED);
}

// 지금 위치를 이름 붙인 지도 마커로 (map 좌표, 방향 포함)
void Coordinator::remember_place(const std::string& requested, const std::string& role) {
  const bool start = role == "start";
  const std::string name = !requested.empty() ? requested : start ? std::string("start") : "place_" + std::to_string(task_id_);
  step(0, "running");
  srf::msgs::MapMarker marker;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_footprint", std::nullopt, 0.2);
    marker.pose.position = {t.transform.translation.x, t.transform.translation.y, 0.0};
    marker.pose.orientation = t.transform.rotation;
  } catch (const std::exception& error) {
    step(0, "failed", srf::Json(error.what()));
    report("error", fields({{"tool", "remember_place"}, {"error", std::string("지금 위치를 모른다 (map TF): ") + error.what()}}));
    return;
  }
  step(0, "done", fields({{"x", marker.pose.position.x}, {"y", marker.pose.position.y}}));
  step(1, "running");
  marker.name = name;
  marker.kind = start ? "home" : "place";
  marker.frame_id = "map";
  marker.properties = {{"source", "user"}};
  if (start) {
    // 출발 위치는 지도에 하나: 다른 role=start 마커는 role 을 뗀다 (map_catalog 가 지도를 불러올 때 이 자리를 initialpose 로)
    marker.properties.push_back({"role", "start"});
    srf::msgs::MapMarkers demoted;
    {
      std::lock_guard<std::mutex> lock(markers_mutex_);
      for (auto other : markers_.markers) {
        if (other.name == name || srf::nodes::marker_property(other.properties, "role") != "start") continue;
        other.properties.erase(std::remove_if(other.properties.begin(), other.properties.end(),
                                              [](const auto& kv) { return kv.key == "role"; }),
                               other.properties.end());
        demoted.markers.push_back(other);
      }
    }
    if (!demoted.markers.empty()) {
      try {
        (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", demoted);
      } catch (const std::exception&) {
      }
    }
  }
  srf::msgs::MapMarkers upsert;
  upsert.header = srf::msgs::Header{now(), "map"};
  upsert.markers.push_back(marker);
  try {
    (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", upsert);
  } catch (const std::exception& error) {
    step(1, "failed");
    report("error", fields({{"tool", "remember_place"}, {"error", std::string("map_marker 없음: ") + error.what()}}));
    return;
  }
  step(1, "done");
  report("done", fields({{"tool", "remember_place"}, {"name", name}, {"role", start ? "start" : "place"},
                         {"x", marker.pose.position.x}, {"y", marker.pose.position.y}}));
}

void Coordinator::go_to(const std::string& name) {
  step(0, "running");
  bool known = false;
  {
    std::lock_guard<std::mutex> lock(markers_mutex_);
    known = srf::nodes::find_marker(markers_, name) != nullptr;
  }
  if (!known) {
    step(0, "failed");
    report("error", fields({{"tool", "go_to"}, {"error", "모르는 장소: " + name}}));
    return;
  }
  step(0, "done");
  step(1, "running");
  std::string error;
  if (!navigate_to_marker(name, error)) {
    step(1, "failed", srf::Json(error));
    report("error", fields({{"tool", "go_to"}, {"name", name}, {"error", error}}));
    return;
  }
  step(1, "done");
  report("done", fields({{"tool", "go_to"}, {"name", name}}));
}

// 지금 지도(SLAM 이든 불러온 것이든)와 마커를 maps 폴더에 저장 (map_catalog 가 markers.yaml 도 같이)
bool Coordinator::save_map(std::string name, std::string& saved_as) {
  if (name.empty()) {
    const std::time_t t = std::time(nullptr);
    char stamp[32];
    std::strftime(stamp, sizeof(stamp), "map_%Y%m%d_%H%M%S", std::localtime(&t));
    name = stamp;
  }
  srf::msgs::nav2::SaveMapRequest request;
  request.map_url = name;
  request.map_topic = "map";
  try {
    const auto response = context().services().call<srf::msgs::nav2::SaveMapRequest, srf::msgs::nav2::SaveMapResponse>(
        "map_catalog/save_map", request);
    saved_as = name;
    return response.result;
  } catch (const std::exception&) {
    return false;
  }
}

// llm 계획 → 단계 목록을 먼저 보이고 실행
// LLM 계획 검사: 스킬 표의 필수 인자(required)가 빠졌거나 없는 장소면 실행하지 않는다 (기본값·지어낸 값으로 움직이지 않게).
srf::Json Coordinator::checked(const srf::Json& plan) {
  const std::string intent = plan["intent"].as_string("unsupported");
  if (intent == "sequence") {
    const auto& list = plan["steps"].as_array();
    if (list.empty()) return fields({{"intent", "unsupported"}, {"reason", "sequence 에 단계가 없다"}, {"llm", plan}});
    std::size_t n = 0;
    for (const auto& sub : list) {
      ++n;
      if (sub["intent"].as_string() == "sequence") {
        return fields({{"intent", "unsupported"}, {"reason", "sequence 안에 sequence"}, {"llm", plan}});
      }
      const srf::Json ok = checked(sub);
      if (ok["intent"].as_string() == "unsupported") {
        return fields({{"intent", "unsupported"},
                       {"reason", std::to_string(n) + "번째 단계: " + ok["reason"].as_string(sub["reason"].as_string())},
                       {"llm", plan}});
      }
    }
    return plan;
  }
  // 스케줄 시각: crontab·@at·@in 형식이 아니면 등록하지 않는다 (scheduler 와 같은 해석기)
  if ((intent == "schedule_add" || intent == "schedule_update") && !plan["when"].as_string().empty() &&
      plan["when"].as_string().rfind("@in", 0) != 0) {
    std::string error;
    if (!srf::nodes::Cron::parse(plan["when"].as_string(), error)) {
      return fields({{"intent", "unsupported"}, {"reason", "시각 형식이 crontab 이 아니다: " + plan["when"].as_string() + " (" + error + ")"},
                     {"llm", plan}});
    }
  }
  // 환각 막기: 없는 장소로는 가지 않는다 (LLM 이 지어낸 이름) → 아는 장소를 알려 준다
  if (intent == "go_to") {
    const std::string name = plan["name"].as_string();
    std::string known;
    bool found = false;
    {
      std::lock_guard<std::mutex> lock(markers_mutex_);
      for (const auto& m : markers_.markers) {
        found = found || m.name == name;
        known += (known.empty() ? "" : ", ") + m.name;
      }
    }
    if (!name.empty() && !found) {
      return fields({{"intent", "unsupported"},
                     {"reason", "모르는 장소: " + name + " (아는 장소: " + (known.empty() ? "없음" : known) + ")"},
                     {"llm", plan}});
    }
  }
  const srf::Json table = skills();  // 임시 객체를 range-for 로 돌면 C++20 에서 dangling
  for (const auto& skill : table.as_array()) {
    if (skill["name"].as_string() != intent) continue;
    for (const auto& [key, arg] : skill["args"].as_object()) {
      const auto& value = plan[key];
      if (arg["required"].as_bool() && (value.is_null() || (value.is_string() && value.as_string().empty()))) {
        return fields({{"intent", "unsupported"}, {"reason", "LLM 이 " + intent + " 의 " + key + " 를 빠뜨렸다"}, {"llm", plan}});
      }
    }
  }
  return plan;
}

// 계획 → 단계 목록. 실행(dispatch)과 미리 보기(coordinator/preview)가 같이 쓴다 → 미리 본 것과 실제가 같다.
std::vector<std::string> Coordinator::steps_for(const srf::Json& plan) {
  const std::string intent = plan["intent"].as_string("unsupported");
  const std::string name = plan["name"].as_string();
  if (intent == "explore") {
    return {"SLAM 지도 만들기 시작", "프론티어 탐사 주행", "VLM 관찰 → 지도 마커 (주행하는 동안 반복)",
            "닫힌 공간이면 지도·마커 자동 저장 + 알림"};
  }
  if (intent == "sort") {
    const bool here = plan["where"].as_string() == "here";
    const std::string full = plan["when_bin_full"].as_string("stop") == "request_empty"
                                 ? " · 바구니가 차면 호출 버튼(비우기)을 누르고 계속"
                                 : " · 바구니가 차면 멈추고 알림";
    return {here ? "앞에 있는 " + plan["target"].as_string("all") + " 하나: VLM 고르기 → VLA 집기 → 바구니로 이동 → VLA 넣기" + full
                 : "대상(" + plan["target"].as_string("all") + ")이 없어질 때까지 반복 — 회차마다: 작업 매트로 이동 → VLM 고르기"
                   "(보류면 멈춤) → VLA 집기 → 바구니로 이동 → VLA 넣기" + full};
  }
  if (intent == "request_supply" || intent == "request_empty") {
    return {"호출 패널로 이동", std::string("VLA 로 '") + (intent == "request_supply" ? "리필" : "비우기") + "' 버튼 누르기"};
  }
  if (intent == "sequence") {
    std::vector<std::string> out;
    std::size_t n = 0;
    for (const auto& sub : plan["steps"].as_array()) {
      ++n;
      for (const auto& name : steps_for(sub)) out.push_back(std::to_string(n) + ") " + name);
    }
    return out;
  }
  if (intent == "remember_place") {
    const bool start = plan["role"].as_string() == "start";
    return {"지금 위치 읽기 (map TF)", std::string(start ? "출발 위치로 " : "") + "지도 마커 저장: " +
                                         (name.empty() ? std::string(start ? "start" : "(자동 이름)") : name)};
  }
  if (intent == "go_to") return {"장소 찾기: " + name, "이동 (Nav2)"};
  if (intent == "save_map") return {"지도·마커 저장: " + (name.empty() ? std::string("(자동 이름)") : name)};
  if (intent == "unsupported") return {"할 수 없는 요청: " + plan["reason"].as_string()};
  std::string args;  // 그 밖의 스킬은 한 단계: "drive (direction=forward, meters=0.3)"
  for (const auto& [key, value] : plan.as_object()) {
    if (key == "intent") continue;
    args += (args.empty() ? "" : ", ") + key + "=" + (value.is_string() ? value.as_string() : value.dump());
  }
  return {intent + (args.empty() ? "" : " (" + args + ")")};
}

// llm 계획 → 단계 목록을 먼저 보이고 실행
void Coordinator::dispatch(const srf::Json& plan) {
  const std::string intent = plan["intent"].as_string("unsupported");
  std::string text;
  {
    std::lock_guard<std::mutex> lock(plan_mutex_);
    text = plan_["text"].as_string();
  }
  begin_plan(text, plan, steps_for(plan));
  run(plan);
}

// 계획 하나를 실행 (sequence 면 단계마다 다시 run). 단계 칸 번호는 step_base_ 부터.
void Coordinator::run(const srf::Json& plan) {
  const std::string intent = plan["intent"].as_string("unsupported");
  const std::string name = plan["name"].as_string();
  if (intent == "sequence") {
    const auto& list = plan["steps"].as_array();
    std::size_t base = step_base_;
    ++sequence_depth_;
    for (std::size_t i = 0; i < list.size(); ++i) {
      step_base_ = base;
      {
        std::lock_guard<std::mutex> lock(task_mutex_);
        final_json_.clear();
      }
      report("sequence", fields({{"index", static_cast<std::int64_t>(i + 1)}, {"of", static_cast<std::int64_t>(list.size())},
                                 {"step", list[i]}}));
      run(list[i]);
      base += steps_for(list[i]).size();
      bool stopped = cancelled();
      {
        std::lock_guard<std::mutex> lock(task_mutex_);
        stopped = stopped || !final_json_.empty();  // 실패·보류·취소는 끝으로 남는다 (성공은 step_done)
      }
      if (stopped) {
        --sequence_depth_;
        step_base_ = 0;
        return;
      }
    }
    --sequence_depth_;
    step_base_ = 0;
    report("done", fields({{"tool", "sequence"}, {"steps", static_cast<std::int64_t>(list.size())}}));
    return;
  }
  if (intent == "request_supply" || intent == "request_empty") {
    const std::string action = intent == "request_supply" ? "supply" : "empty";
    std::string error;
    if (press_button(action, 0, error)) {
      report("done", fields({{"tool", intent}, {"button", "button_" + action}}));
    } else {
      report("error", fields({{"tool", intent}, {"error", error}}));
    }
    return;
  }
  if (intent == "explore") {
    explore();
    return;
  }
  if (intent == "sort") {
    step(0, "running");
    sort(srf::strings::lower(plan["target"].as_string("all")), plan["where"].as_string("work_mat"),
         plan["when_bin_full"].as_string("stop"));
    return;
  }
  if (intent == "remember_place") {
    remember_place(name, plan["role"].as_string());
    return;
  }
  if (intent == "go_to") {
    go_to(name);
    return;
  }
  if (intent == "save_map") {
    step(0, "running");
    std::string saved_as;
    if (save_map(name, saved_as)) {
      step(0, "done", srf::Json(saved_as));
      report("done", fields({{"tool", "save_map"}, {"name", saved_as}}));
    } else {
      step(0, "failed");
      report("error", fields({{"tool", "save_map"}, {"error", "지도 저장 실패 (map_catalog/save_map)"}}));
    }
    return;
  }
  if (intent.rfind("schedule_", 0) == 0) {
    schedule(plan);
    return;
  }
  if (intent == "unsupported") {
    step(0, "failed", plan["reason"]);
    report("error", fields({{"tool", "unsupported"}, {"error", plan["reason"].as_string("할 수 있는 스킬이 아니다")}}));
    return;
  }
  step(0, "running");
  dispatch(intent, plan["meters"].as_double(), plan["degrees"].as_double(), plan["direction"].as_string(),
           plan["preset"].as_string(), plan["melody"].as_string(), plan["question"].as_string(),
           plan["target"].as_string(), plan["style"].as_string());
}

// 사람에게 알린다: feedback(notice) + 부저
void Coordinator::notify(const std::string& message, const std::string& melody) {
  report("notice", fields({{"message", message}}));
  if (!melody.empty()) {
    std::string error;
    (void)play_melody(melody, error);
  }
}

void Coordinator::dispatch(const std::string& intent, double meters,
                        double degrees, const std::string& direction,
                        const std::string& preset, const std::string& melody,
                        const std::string& question, const std::string& target,
                        const std::string& style) {
  if (intent == "drive") {
    const std::string heading = srf::strings::lower(direction.empty() ? "forward" : direction);
    if (heading == "left" || heading == "right") {
      start_turn(heading, degrees > 0.0 ? degrees : 90.0);
      wait_drive();
      return;
    }
    if (heading != "forward" && heading != "backward") {
      report("error", fields({{"error", "direction은 forward|backward|left|right"}}));
      return;
    }
    if (!(meters > 0.0)) {
      report("error", fields({{"error", "drive에 meters가 없다"}}));
      return;
    }
    start_drive(std::clamp(meters, 0.05, 5.0), heading == "forward" ? 1.0 : -1.0);
    wait_drive();
    return;
  }
  if (intent == "arm_preset") {
    const std::string mode = srf::strings::lower(preset);
    if (mode != "home" && mode != "stow") {
      report("error", fields({{"error", "preset은 home|stow"}}));
      return;
    }
    send_arm_preset(mode);
    return;
  }
  if (intent == "stop") {
    emergency_stop();
    report("done", fields({{"tool", "stop"}}));
    return;
  }
  if (intent == "dance") {
    dance(srf::strings::lower(style.empty() ? "dance" : style));
    return;
  }
  if (intent == "buzzer") {
    const std::string name = srf::strings::lower(melody.empty() ? "beep" : melody);
    std::string error;
    (void)play_melody(name, error);
    if (!error.empty()) {
      report("error", fields({{"error", "버저 실패: " + error}}));
      return;
    }
    report("done", fields({{"tool", "buzzer"}, {"melody", name}}));
    return;
  }
  if (intent == "hide" || intent == "approach") {
    nav_behavior(intent);
    return;
  }
  if (intent == "vlm_query") {
    // 자유 질문은 일반 VLM(gemma3, llm/ask)이 카메라 프레임을 보고 답한다.
    // 물체 선택·개수·bbox 같은 구조화 작업은 pick/explore 가 vlm/select·vlm/detect(SmolVLM)로 따로 부른다.
    std::string error;
    const std::string raw = ask("llm/ask", question, 60.0, error, [this] { return cancelled(); });
    if (!error.empty()) {
      report("error", fields({{"error", error}}));
      return;
    }
    const srf::Json reply = srf::Json::parse(raw).value_or(srf::Json());
    if (reply.is_object() && !reply["ok"].as_bool(true)) {
      report("error", fields({{"error", reply["error"].as_string("VLM 답 실패")}}));
      return;
    }
    const std::string answer = reply.is_object() ? reply["answer"].as_string(raw) : raw;
    report("done", fields({{"tool", "vlm_query"}, {"answer", answer}}));
    return;
  }
  report("error", fields({{"tool", intent}, {"error", "실행할 수 없는 스킬: " + intent}}));
}

void Coordinator::dance(const std::string& style) {
  dance_cancel_.store(false);
  stop_drive();
  const bool use_arm = style == "show" || style == "wave";
  const auto switch_arm = [&](bool manual) {
    srf::control::SwitchControllerRequest request;
    request.start_controllers =
        manual ? std::vector<std::string>{"arm_command_controller"}
               : std::vector<std::string>{"joint_trajectory_controller"};
    request.stop_controllers =
        manual ? std::vector<std::string>{"joint_trajectory_controller"}
               : std::vector<std::string>{"arm_command_controller"};
    request.strictness = 0;
    try {
      (void)context().services().call<srf::control::SwitchControllerRequest,
                                      srf::control::SwitchControllerResponse>(
          "controller_manager/switch_controller", request);
    } catch (const std::exception&) {
    }
  };
  if (use_arm) {
    switch_arm(true);
  }
  if (style == "celebrate") {
    std::string error;
    (void)play_melody("success", error);
  } else if (style == "show") {
    std::string error;
    (void)play_melody("party", error);
  }
  const auto started = std::chrono::steady_clock::now();
  double duration = 4.0;
  if (style == "spin" || style == "wiggle" || style == "celebrate") {
    duration = 3.0;
  } else if (style == "bow") {
    duration = 2.0;
  } else if (style == "show") {
    duration = 8.0;
  } else if (style == "wave") {
    duration = 3.0;
  }  report("dancing", fields({{"tool", "dance"}, {"style", style}}));
  int step = 0;
  while (!dance_cancel_.load()) {
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (elapsed >= duration) {
      break;
    }
    double linear = 0.0;
    double angular = 0.0;
    if (style == "spin") {
      angular = 0.9;
    } else if (style == "wiggle") {
      angular = (step % 8 < 4) ? 0.8 : -0.8;
    } else if (style == "bow") {
      linear = (step % 8 < 4) ? 0.07 : -0.07;
    } else if (style == "show") {
      // 돌아다니면서 추기: 앞뒤 + 좌우 회전을 천천히 섞는다.
      linear = 0.08 * std::sin(elapsed * 0.8);
      angular = 0.6 * std::sin(elapsed * 1.3);
    } else if (style == "wave") {
      // 제자리에서 팔만 흔든다.
      linear = 0.0;
      angular = 0.0;
    } else {
      linear = 0.07 * std::sin(elapsed * 3.0);
      angular = 0.7 * std::sin(elapsed * 6.0);
    }
    publish<srf::msgs::Twist>(
        "cmd_vel_nav",
        srf::msgs::Twist{{linear, 0.0, 0.0}, {0.0, 0.0, angular}});
    if (use_arm && step % 2 == 0) {
      // 5관절을 5Hz로 흔든다. show는 크게, wave는 손목 위주로.
      const double phase = elapsed * (style == "show" ? 4.0 : 6.0);
      const double amplitude = style == "show" ? 1.0 : 0.7;
      srf::msgs::JointState command;
      command.header.stamp = now();
      command.name = {"joint1", "joint2", "joint3", "joint4",
                      "gripper_left_joint"};
      command.position = {
          std::clamp(0.6 * amplitude * std::sin(phase), -1.2, 1.2),
          std::clamp(-0.25 + 0.25 * std::sin(phase + 1.0), -1.0, 1.0),
          std::clamp(0.45 + 0.20 * std::sin(phase + 2.0), -0.5, 1.2),
          std::clamp(0.50 + 0.30 * std::sin(phase + 3.0), -0.8, 1.5),
          0.015};
      publish<srf::msgs::JointState>("arm_joint_command", std::move(command));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    ++step;
  }
  publish<srf::msgs::Twist>(
      "cmd_vel_nav", srf::msgs::Twist{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  if (use_arm) {
    switch_arm(false);
  }
  if (dance_cancel_.load()) {    report("error", fields({{"error", "dance cancelled"}}));
    return;
  }  report("done", fields({{"tool", "dance"}, {"style", style}, {"seconds", duration}}));
}

void Coordinator::start_drive(double meters, double sign) {
  double x = 0.0;
  double y = 0.0;
  bool seen = false;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    x = odom_x_;
    y = odom_y_;
    seen = odom_seen_;
  }
  if (!seen) {    report("error", fields({{"error", "odom이 아직 없다"}}));
    return;
  }
  stop_drive();
  drive_mode_ = 0;
  drive_sign_ = sign;
  drive_target_ = meters;
  drive_start_x_ = x;
  drive_start_y_ = y;
  drive_started_ = now();
  drive_last_distance_ = 0.0;
  drive_progress_time_ = drive_started_;
  drive_active_.store(true);  report("executing", fields({{"tool", "drive"}, {"direction", sign >= 0.0 ? "forward" : "backward"}, {"meters", meters}}));
}

void Coordinator::start_turn(const std::string& direction, double degrees) {
  double yaw = 0.0;
  bool seen = false;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    yaw = odom_yaw_;
    seen = odom_seen_;
  }
  if (!seen) {    report("error", fields({{"error", "odom이 아직 없다"}}));
    return;
  }
  const double angle = std::clamp(degrees, 5.0, 360.0);
  stop_drive();
  drive_mode_ = 1;
  drive_sign_ = direction == "left" ? 1.0 : -1.0;
  turn_start_yaw_ = yaw;
  turn_target_ = angle * kPi / 180.0;
  turn_angular_ = 0.8 * drive_sign_;
  drive_started_ = now();
  drive_last_distance_ = 0.0;
  drive_progress_time_ = drive_started_;
  drive_active_.store(true);  report("executing", fields({{"tool", "turn"}, {"direction", direction}, {"degrees", angle}}));
}

void Coordinator::drive_tick() {
  if (!drive_active_.load()) {
    return;
  }
  const std::string safety = safety_stop_reason("drive");
  if (!safety.empty()) {
    stop_drive();    report("error", fields({{"error", "안전 정지: " + safety}}));
    return;
  }
  if (now() - drive_started_ > drive_timeout_) {
    stop_drive();    report("error", fields({{"error", "drive timeout"}}));
    return;
  }
  if (drive_mode_ == 1) {
    drive_tick_turn();
  } else {
    drive_tick_linear();
  }
}

void Coordinator::drive_tick_linear() {
  double x = 0.0;
  double y = 0.0;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    x = odom_x_;
    y = odom_y_;
  }
  const double distance = std::hypot(x - drive_start_x_, y - drive_start_y_);
  if (distance >= drive_target_) {
    stop_drive();    report("done", fields({{"tool", "drive"}, {"distance", distance}}));
    return;
  }
  // 충돌 모니터/벽에 막히면 명령은 나가는데 odom이 안 늘어난다. 2초 정체면 멈춘다.
  if (distance > drive_last_distance_ + 0.01) {
    drive_last_distance_ = distance;
    drive_progress_time_ = now();
  } else if (now() - drive_progress_time_ > 2.0) {
    stop_drive();    report("error", fields({{"error", "drive stalled (collision?)"}, {"distance", distance}}));
    return;
  }
  publish<srf::msgs::Twist>(
      "cmd_vel_nav",
      srf::msgs::Twist{{drive_speed_ * drive_sign_, 0.0, 0.0}, {0.0, 0.0, 0.0}});
}

void Coordinator::drive_tick_turn() {
  double yaw = 0.0;
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    yaw = odom_yaw_;
  }
  const double turned = std::abs(wrap_angle(yaw - turn_start_yaw_));
  if (turned + 0.02 >= turn_target_) {
    stop_drive();    report("done", fields({{"tool", "turn"}, {"degrees", turned * 180.0 / kPi}}));
    return;
  }
  if (turned > drive_last_distance_ + 0.02) {
    drive_last_distance_ = turned;
    drive_progress_time_ = now();
  } else if (now() - drive_progress_time_ > 2.0) {
    stop_drive();    report("error", fields({{"error", "turn stalled (collision?)"}, {"degrees", turned * 180.0 / kPi}}));
    return;
  }
  publish<srf::msgs::Twist>(
      "cmd_vel_nav",
      srf::msgs::Twist{{0.0, 0.0, 0.0}, {0.0, 0.0, turn_angular_}});
}

void Coordinator::stop_drive() {
  if (drive_active_.exchange(false)) {
    publish<srf::msgs::Twist>("cmd_vel_nav",
                                srf::msgs::Twist{{0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}});
  }
}

void Coordinator::send_arm_preset(const std::string& preset) {
  if (!move_) {    report("error", fields({{"error", "MoveIt client 없음"}}));
    return;
  }
  // VLA/pick이 arm_command_controller를 켜 둘 수 있다. MoveIt 전에 trajectory로 되돌린다.
  {
    srf::control::SwitchControllerRequest request;
    request.start_controllers = {"joint_trajectory_controller"};
    request.stop_controllers = {"arm_command_controller"};
    request.strictness = 0;
    try {
      (void)context().services().call<srf::control::SwitchControllerRequest,
                                      srf::control::SwitchControllerResponse>(
          "controller_manager/switch_controller", request);
    } catch (const std::exception&) {
    }
  }
  srf::msgs::moveit::MoveGroupGoal goal;
  goal.preset = preset;
  goal.plan_only = false;
  goal.cartesian = true;
  goal.grip = -1.0;
  try {
    const auto handle = move_->send_goal(
        goal, [this](const srf::msgs::moveit::MoveGroupFeedback& feedback) {          report("moveit", fields({{"tool", "arm_preset"}, {"progress", feedback.progress}, {"state", feedback.state}}));
        });
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      move_goal_id_ = handle->goal_id();
    }    report("executing", fields({{"tool", "arm_preset"}, {"preset", preset}}));
    // MoveGroup 결과가 올 때까지 워커에서 기다린다. 도중에 정지 요청이 오면
    // handle_command의 fast-path가 goal을 취소하고, 여기서는 결과만 정리한다.
    const auto result = handle->result(60.0);
    {
      std::lock_guard<std::mutex> lock(move_mutex_);
      if (move_goal_id_ == handle->goal_id()) {
        move_goal_id_.clear();
      }
    }
    if (result.status == srf::GoalStatus::Succeeded) {      report("done", fields({{"tool", "arm_preset"}, {"preset", preset}}));
      return;
    }
    if (result.status == srf::GoalStatus::Accepted) {  // 응답 없음 → 취소
      move_->cancel(handle->goal_id());
      report("error", fields({{"tool", "arm_preset"}, {"error", "MoveIt 응답 없음 (60 s)"}}));
      return;
    }
    std::string detail = "MoveIt 실패";
    if (result.result.has_value()) {
      try {
        const auto* move_result =
            std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result.result);
        if (move_result != nullptr && !move_result->error_msg.empty()) {
          detail = move_result->error_msg;
        }
      } catch (const std::bad_any_cast&) {
      }
    }    report("error", fields({{"error", detail}}));
  } catch (const std::exception& error) {    report("error", fields({{"error", error.what()}}));
  }
}

std::string Coordinator::play_melody(const std::string& name, std::string& error) {
  try {
    const auto response =
        context().services().call<srf::msgs::String, srf::msgs::TriggerResponse>(
            "buzzer/melody", srf::msgs::String{name});
    if (!response.success) {
      error = response.message;
      return {};
    }
    return response.message;
  } catch (const std::exception& exception) {
    error = exception.what();
    return {};
  }
}

std::string Coordinator::safety_stop_reason(const std::string& tool) const {
  std::string context;
  {
    std::lock_guard<std::mutex> lock(context_mutex_);
    context = robot_context_;
  }
  if (context.empty()) {
    return {};
  }  const srf::Json state = parsed(context);
  const auto number = [](double value) {
    char buffer[32];
    std::snprintf(buffer, sizeof(buffer), "%.1f", value);
    return std::string(buffer);
  };
  const std::optional<double> battery =
      state["battery"]["percent"].is_number() ? std::optional<double>(state["battery"]["percent"].as_double()) : std::nullopt;
  if (battery && *battery < 10.0) {
    return "배터리 부족 (" + number(*battery) + "%)";
  }  const std::optional<double> arm_temperature =
      state["arm"]["max_temperature"].is_number() ? std::optional<double>(state["arm"]["max_temperature"].as_double()) : std::nullopt;
  if (arm_temperature && *arm_temperature >= 75.0) {
    return "매니퓰레이터 과열 (" + number(*arm_temperature) + "°C)";
  }  const std::optional<double> front =
      state["lidar"]["front"].is_number() ? std::optional<double>(state["lidar"]["front"].as_double()) : std::nullopt;
  const bool moving = tool == "drive" || tool == "nav" || tool == "vla";
  // 팔이 라이다 전방을 가리는 경우가 있어, 시작 시점보다 새로 가까워진 경우만
  // 장애물로 판단한다. (정지 상태에서 0.05m로 보이는 것은 팔 occlusion)
  const double baseline = action_front_baseline_.load();
  if (moving && front && *front > 0.0 && baseline > 0.0 &&
      *front < 0.12 && *front < baseline - 0.04) {
    return "전방 장애물 (" + number(*front) + " m)";
  }
  return {};
}

// 다른 노드의 String action 에 goal 을 보내고 결과를 기다린다. 멈춤 조건(stop)·시간 초과면 goal 을 취소한다.
std::string Coordinator::ask(const std::string& name, const std::string& goal, double timeout_s, std::string& error,
                             const std::function<bool()>& stop) {
  try {
    const auto handle = asks_.at(name)->send_goal(srf::msgs::String{goal});
    if (!handle->accepted()) {
      error = name + " 이 goal 을 받지 않았다";
      return {};
    }
    for (double waited = 0.0;; waited += 0.1) {
      const auto result = handle->result(0.1);
      if (result.status != srf::GoalStatus::Accepted) {
        const auto* data = std::any_cast<srf::msgs::String>(&result.result);
        if (data == nullptr) error = name + " 결과 없음 (" + std::to_string(static_cast<int>(result.status)) + ")";
        return data != nullptr ? data->data : std::string{};
      }
      if (stop && stop()) {
        handle->cancel();
        error = "취소";
        return {};
      }
      if (waited > timeout_s) {
        handle->cancel();
        error = name + " 응답 없음 (" + std::to_string(static_cast<int>(timeout_s)) + " s)";
        return {};
      }
    }
  } catch (const std::exception& exception) {
    error = name + " 노드 없음: " + exception.what();
    return {};
  }
}

}  // namespace srf_recycling_ws
