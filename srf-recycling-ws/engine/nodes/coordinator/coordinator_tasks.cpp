// direct task: 모델 없이 coordinator 가 바로 실행한다
#include <algorithm>
#include <cmath>
#include <ctime>
#include <thread>

#include "coordinator.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/scheduler/cron.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

namespace {

srf::Json make(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json parsed(const std::string& text) { return srf::Json::parse(text).value_or(srf::Json(text)); }

}  // namespace

Coordinator::Outcome Coordinator::go_to(const std::string& place) {
  Outcome outcome = navigate(place);
  if (outcome.ok) outcome.detail = make({{"answer", place + " 에 왔어요"}});
  return outcome;
}

// 지금 위치를 이름 붙인 지도 마커로 (map 좌표, 방향 포함). role start = 이 지도의 출발 위치 (지도에 하나)
Coordinator::Outcome Coordinator::remember_place(const std::string& requested, const std::string& role) {
  const bool start = role == "start";
  const std::string name = !requested.empty() ? requested : start ? std::string("start")
                                                                  : "place_" + std::to_string(std::time(nullptr));
  srf::msgs::MapMarker marker;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_footprint", std::nullopt, 0.2);
    marker.pose.position = {t.transform.translation.x, t.transform.translation.y, 0.0};
    marker.pose.orientation = t.transform.rotation;
  } catch (const std::exception& error) {
    return {false, std::string("지금 위치를 모른다 (map TF): ") + error.what(), {}};
  }
  marker.name = name;
  marker.kind = start ? "home" : "place";
  marker.frame_id = "map";
  marker.properties = {{"source", "user"}};
  srf::msgs::MapMarkers upsert;
  upsert.header = srf::msgs::Header{now(), "map"};
  if (start) {
    marker.properties.push_back({"role", "start"});
    std::lock_guard<std::mutex> lock(state_mutex_);
    for (auto other : markers_.markers) {  // 다른 출발 위치는 role 을 뗀다
      if (other.name == name || srf::nodes::marker_property(other.properties, "role") != "start") continue;
      other.properties.erase(std::remove_if(other.properties.begin(), other.properties.end(),
                                            [](const auto& kv) { return kv.key == "role"; }),
                             other.properties.end());
      upsert.markers.push_back(other);
    }
  }
  upsert.markers.push_back(marker);
  try {
    (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", upsert);
  } catch (const std::exception& error) {
    return {false, std::string("map_marker 없음: ") + error.what(), {}};
  }
  return {true, {}, make({{"name", name}, {"role", start ? "start" : "place"}, {"x", marker.pose.position.x},
                          {"y", marker.pose.position.y}, {"answer", name + " 을(를) 기억했어요"}})};
}

Coordinator::Outcome Coordinator::save_map(std::string name) {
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
    if (!response.result) return {false, "지도 저장 실패 (map_catalog/save_map)", {}};
  } catch (const std::exception& error) {
    return {false, std::string("map_catalog 없음: ") + error.what(), {}};
  }
  return {true, {}, make({{"name", name}, {"answer", "지도 '" + name + "' 를 저장했어요"}})};
}

// 탐사: SLAM 지도 만들기 + 프론티어 주행 + 몇 초마다 vlm/detect → 본 것을 지도 마커로 (가까운 같은 분류는 평균)
Coordinator::Outcome Coordinator::explore() {
  const double max_seconds = explore_max_seconds_.value();
  const double observe_period = explore_observe_period_.value();
  const double merge_radius = explore_merge_radius_.value();
  struct Seen {
    std::string name, category, label;
    double x = 0.0, y = 0.0, z = 0.0;
    int count = 0;
    int missed = 0;  // 보여야 하는 자리를 봤는데 없었던 연속 횟수
  };
  std::vector<Seen> seen;
  int rounds = 0, vlm_errors = 0;
  try {
    const auto ok = context().services().call<srf::msgs::String, srf::msgs::Bool>("map_catalog/set_slam_mode",
                                                                                 srf::msgs::String{"mapping"});
    if (!ok.data) return {false, "SLAM 을 지도 만들기로 바꾸지 못했다", {}};
  } catch (const std::exception& error) {
    return {false, std::string("map_catalog 없음: ") + error.what(), {}};
  }
  report("progress", make({{"explore", "mapping"}}));
  using RunHandle = std::shared_ptr<srf::ClientGoalHandle<srf::msgs::String, srf::msgs::String, srf::msgs::String>>;
  RunHandle run;
  std::string run_id;
  const auto start_run = [&](double seconds) -> std::string {  // 탐사 goal 을 (다시) 보낸다. 실패면 이유
    try {
      run = explore_->send_goal(srf::msgs::String{make({{"max_seconds", seconds}}).dump()},
                                [this](const srf::msgs::String& feedback) { report("progress", make({{"explore", parsed(feedback.data)}})); });
    } catch (const std::exception& error) {
      return std::string("explore 노드 없음: ") + error.what();
    }
    run_id = run->goal_id();
    std::lock_guard<std::mutex> lock(cancels_mutex_);
    cancels_[run_id] = [run] { run->cancel(); };
    return {};
  };
  if (const std::string failed = start_run(max_seconds); !failed.empty()) return {false, failed, {}};
  const auto started_at = std::chrono::steady_clock::now();
  const auto observe = [&] {
    std::string error;
    const auto detected = call(*vlm_detect_, srf::Json::object(), 60.0, error);
    ++rounds;
    if (!detected || detected->contains("error")) {
      ++vlm_errors;
      return;
    }
    srf::msgs::MapMarkers changed;
    changed.header = srf::msgs::Header{now(), "map"};
    // 이미 찍은 마커 자리를 지금 카메라가 보고 있는데 (화면 안·0.3~1.6 m) 같은 자리에 아무것도 안 잡히면 없어진 것 → 3번 연속이면 마커를 지운다.
    //   shortcut: 분류가 달라도 가까우면 "있다"로 본다 (merge_radius + 0.1 m), 가려져서 안 보인 것도 없다고 셀 수 있다. 3번 연속 조건으로 완화.
    std::optional<srf::msgs::Transform> optical_from_map;
    try {
      optical_from_map = tf_buffer_.lookup_transform("camera_color_optical_frame", "map", std::nullopt, 0.1).transform;
    } catch (const std::exception&) {
    }
    srf::msgs::MapMarkers removed_check;
    if (optical_from_map) {
      for (auto it = seen.begin(); it != seen.end();) {
        const auto p = srf::tfmath::apply(*optical_from_map, srf::msgs::Point{it->x, it->y, it->z});
        const bool in_view = p.z > 0.3 && p.z < 1.6 && std::abs(p.x / p.z) < 0.55 && std::abs(p.y / p.z) < 0.27;
        bool found = false;
        for (const auto& object : (*detected)["objects"].as_array()) {
          const auto& q = object["map_xyz"].as_array();
          found = found || (q.size() == 3 && std::hypot(q[0].as_double() - it->x, q[1].as_double() - it->y) < merge_radius + 0.1);
        }
        it->missed = !in_view || found ? 0 : it->missed + 1;
        if (it->missed >= 3) {
          try {
            (void)context().services().call<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{it->name});
          } catch (const std::exception&) {
          }
          event("marker", "마커 " + it->name + " 삭제: 그 자리를 3번 다시 봤는데 없다");
          it = seen.erase(it);
        } else {
          ++it;
        }
      }
    }
    for (const auto& object : (*detected)["objects"].as_array()) {
      const auto& p = object["map_xyz"].as_array();
      if (p.size() != 3) continue;  // map 좌표가 아직 없다 (SLAM 이 막 시작)
      const std::string category = object["category"].as_string("unknown");
      const double x = p[0].as_double(), y = p[1].as_double(), z = p[2].as_double();
      auto match = std::find_if(seen.begin(), seen.end(), [&](const Seen& s) {
        return s.category == category && std::hypot(s.x - x, s.y - y) < merge_radius;
      });
      if (match == seen.end()) {
        seen.push_back(Seen{"seen_" + category + "_" + std::to_string(seen.size() + 1), category, object["label"].as_string()});
        match = std::prev(seen.end());
      }
      match->x = (match->x * match->count + x) / (match->count + 1);
      match->y = (match->y * match->count + y) / (match->count + 1);
      match->z = (match->z * match->count + z) / (match->count + 1);
      ++match->count;
      srf::msgs::MapMarker marker;
      marker.name = match->name;
      marker.kind = "observed";
      marker.frame_id = "map";
      marker.pose.position = {match->x, match->y, match->z};
      marker.pose.orientation.w = 1.0;
      marker.scale = {0.1, 0.1, 0.1};
      marker.properties = {{"category", match->category}, {"label", match->label}, {"seen", std::to_string(match->count)},
                           {"source", "vlm"}};
      changed.markers.push_back(std::move(marker));
    }
    if (changed.markers.empty()) return;
    try {
      (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", changed);
    } catch (const std::exception&) {
    }
    report("progress", make({{"explore", "observing"}, {"markers", static_cast<std::int64_t>(seen.size())}}));
  };
  srf::Json explored;
  const auto deadline = started_at + std::chrono::duration<double>(max_seconds + 60.0);
  // 끼임 감시: 30 s 동안 0.15 m·0.3 rad 도 안 움직이면 탐사를 멈추고 뒤로 물러나 돌아 빠져나온 뒤 다시 탐사 (최대 5번)
  double ref_x = 0.0, ref_y = 0.0, ref_yaw = 0.0;
  bool ref_set = false;
  auto ref_time = std::chrono::steady_clock::now();
  int escapes = 0;
  while (true) {
    observe();  // 움직이는 동안 계속 VLM 에 묻는다 (한 번 묻는 데 ~3 s)
    const auto outcome = run->result(0.2);
    if (cancelled() || (outcome.status == srf::GoalStatus::Accepted && std::chrono::steady_clock::now() > deadline)) {
      run->cancel();
      std::lock_guard<std::mutex> lock(cancels_mutex_);
      cancels_.erase(run_id);
      return {false, cancelled() ? "취소" : "탐사 응답 없음", make({{"markers", static_cast<std::int64_t>(seen.size())}})};
    }
    if (outcome.status != srf::GoalStatus::Accepted) {
      const auto* data = std::any_cast<srf::msgs::String>(&outcome.result);
      explored = parsed(data != nullptr ? data->data : std::string("{}"));
      break;
    }
    double x = 0.0, y = 0.0, yaw = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      x = odom_x_;
      y = odom_y_;
      yaw = odom_yaw_;
    }
    const auto now_t = std::chrono::steady_clock::now();
    if (!ref_set || std::hypot(x - ref_x, y - ref_y) > 0.15 || std::abs(std::atan2(std::sin(yaw - ref_yaw), std::cos(yaw - ref_yaw))) > 0.3) {
      ref_x = x;
      ref_y = y;
      ref_yaw = yaw;
      ref_time = now_t;
      ref_set = true;
    } else if (now_t - ref_time > std::chrono::seconds(30) && escapes < 5) {
      ++escapes;
      event("retry", "탐사 중 끼었다 (30 s 동안 제자리) → 탐사를 멈추고 뒤로 물러나 돌아서 빠져나온 뒤 다시 탐사 (" + std::to_string(escapes) + "/5)");
      run->cancel();
      (void)run->result(5.0);
      {
        std::lock_guard<std::mutex> lock(cancels_mutex_);
        cancels_.erase(run_id);
      }
      (void)move_base(-0.30, 0.0);
      (void)move_base(0.0, escapes % 2 == 1 ? 90.0 : -90.0);
      if (cancelled()) return {false, "취소", make({{"markers", static_cast<std::int64_t>(seen.size())}})};
      const double left = max_seconds - std::chrono::duration<double>(std::chrono::steady_clock::now() - started_at).count();
      if (const std::string failed = start_run(std::max(30.0, left)); !failed.empty()) return {false, failed, {}};
      ref_set = false;
    }
  }
  {
    std::lock_guard<std::mutex> lock(cancels_mutex_);
    cancels_.erase(run_id);
  }
  observe();  // 마지막 자리에서 한 번 더
  srf::Json detail = make({{"explore", explored}, {"markers", static_cast<std::int64_t>(seen.size())}, {"rounds", rounds},
                           {"vlm_errors", vlm_errors}});
  // 프론티어가 다 없어졌으면 (닫힌 공간) 지도·마커를 저장한다
  if (explored["reason"].as_string() == "complete") {
    const Outcome saved = save_map("");
    detail["saved"] = saved.detail["name"];
    notify(saved.ok ? "탐사 끝: 지도 '" + saved.detail["name"].as_string() + "' 와 마커 " + std::to_string(seen.size()) + "개 저장"
                    : "탐사는 끝났는데 지도 저장에 실패했다",
           saved.ok ? "success" : "alarm");
  }
  detail["answer"] = "탐사 끝: 본 것 " + std::to_string(seen.size()) + "개";
  return {explored["ok"].as_bool(), explored["reason"].as_string(), detail};
}

Coordinator::Outcome Coordinator::drive(const srf::Json& task) {
  const std::string direction = task["direction"].as_string();
  if (direction == "left" || direction == "right") {
    const double degrees = std::clamp(task["degrees"].as_double(90.0), 5.0, 360.0);
    return move_base(0.0, direction == "left" ? degrees : -degrees);
  }
  const double meters = task["meters"].as_double();
  if (!(meters > 0.0)) return {false, "drive 에 meters 가 없다", {}};
  return move_base(std::clamp(meters, 0.05, 5.0) * (direction == "backward" ? -1.0 : 1.0), 0.0);
}

Coordinator::Outcome Coordinator::arm_preset(const std::string& preset) {
  switch_arm(false);  // VLA·춤이 arm_command_controller 를 켜 두었을 수 있다 → MoveIt 전에 trajectory 로
  srf::msgs::moveit::MoveGroupGoal goal;
  goal.preset = preset;
  goal.plan_only = false;
  goal.cartesian = true;
  goal.grip = -1.0;  // 그리퍼는 그대로
  std::string error;
  const auto result = await_goal<MoveClient, srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback>(
      *move_, goal, 60.0, error, [this](const srf::msgs::moveit::MoveGroupFeedback& feedback) {
        report("progress", make({{"moveit", feedback.state}, {"progress", feedback.progress}}));
      });
  if (!result) return {false, error, {}};
  if (result->status == srf::GoalStatus::Succeeded) {
    // MoveIt 이 성공이라고 해도 팔이 정말 그 자세인지 본다 (다른 노드가 팔을 쥐고 있었거나 컨트롤러가 안 따라가면 "완료" 가 거짓이 된다).
    // 접은 자세(stow)는 값을 알고 있다. 8 s 안에 ±0.2 rad 로 오지 않으면 실패.
    if (preset == "stow") {
      const double goal[4] = {0.0, -1.75, 1.344, 0.902};
      srf::Json joints;
      for (int i = 0; i < 40; ++i) {
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          joints = parsed(robot_context_)["arm"]["joints"];
        }
        bool close = joints.as_array().size() >= 4;
        for (std::size_t j = 0; j < 4 && close; ++j) close = std::abs(joints.as_array()[j].as_double(9.0) - goal[j]) < 0.2;
        if (close) return {true, {}, make({{"preset", preset}})};
        if (cancelled()) return {false, "취소", {}};
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
      return {false, "팔이 접히지 않았다 (MoveIt 은 성공이라 했지만 관절 " + joints.dump() + ")", {}};
    }
    return {true, {}, make({{"preset", preset}})};
  }
  const auto* move = std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result->result);
  return {false, move != nullptr && !move->error_msg.empty() ? move->error_msg : "MoveIt 실패", {}};
}

Coordinator::Outcome Coordinator::buzzer(const std::string& melody) {
  try {
    const auto response =
        context().services().call<srf::msgs::String, srf::msgs::TriggerResponse>("buzzer/melody", srf::msgs::String{melody});
    if (!response.success) return {false, "부저: " + response.message, {}};
  } catch (const std::exception& error) {
    return {false, std::string("부저 없음: ") + error.what(), {}};
  }
  return {true, {}, make({{"melody", melody}})};
}

Coordinator::Outcome Coordinator::dance(const std::string& style) {
  const bool use_arm = style == "show" || style == "wave";
  if (use_arm) switch_arm(true);
  if (style == "celebrate") (void)buzzer("success");
  if (style == "show") (void)buzzer("party");
  const double duration = style == "show" ? 8.0 : style == "bow" ? 2.0 : style == "dance" ? 4.0 : 3.0;
  const auto started = std::chrono::steady_clock::now();
  for (int tick = 0; !cancelled(); ++tick) {
    const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (t >= duration) break;
    double v = 0.0, w = 0.0;
    if (style == "spin") {
      w = 0.9;
    } else if (style == "wiggle") {
      w = tick % 8 < 4 ? 0.8 : -0.8;
    } else if (style == "bow") {
      v = tick % 8 < 4 ? 0.07 : -0.07;
    } else if (style == "show") {
      v = 0.08 * std::sin(t * 0.8);
      w = 0.6 * std::sin(t * 1.3);
    } else if (style != "wave") {
      v = 0.07 * std::sin(t * 3.0);
      w = 0.7 * std::sin(t * 6.0);
    }
    publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{{v, 0.0, 0.0}, {0.0, 0.0, w}});
    if (use_arm && tick % 2 == 0) {
      const double phase = t * (style == "show" ? 4.0 : 6.0);
      const double amplitude = style == "show" ? 1.0 : 0.7;
      srf::msgs::JointState command;
      command.header.stamp = now();
      command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
      command.position = {std::clamp(0.6 * amplitude * std::sin(phase), -1.2, 1.2),
                          std::clamp(-0.25 + 0.25 * std::sin(phase + 1.0), -1.0, 1.0),
                          std::clamp(0.45 + 0.20 * std::sin(phase + 2.0), -0.5, 1.2),
                          std::clamp(0.50 + 0.30 * std::sin(phase + 3.0), -0.8, 1.5), 0.015};
      publish<srf::msgs::JointState>("arm_joint_command", std::move(command));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{});
  if (use_arm) switch_arm(false);
  if (cancelled()) return {false, "취소", {}};
  return {true, {}, make({{"style", style}})};
}

Coordinator::Outcome Coordinator::nav_behavior(const std::string& name) {
  std::string error;
  const auto reply = call(*behaviors_.at(name), srf::Json::object(), 120.0, error,
                          [this, &name](const srf::Json& feedback) { report("progress", make({{"behavior", name}, {"progress", feedback}})); });
  if (!reply) return {false, error, {}};
  if (!(*reply)["ok"].as_bool()) return {false, (*reply)["error"].as_string("실패"), {}};
  return {true, {}, *reply};
}

// 스케줄 task → scheduler 서비스 (등록·수정·조회는 바로 끝난다. 정해진 때가 되면 scheduler 가 coordinator/task 로 문장을 보낸다)
Coordinator::Outcome Coordinator::schedule(const srf::Json& task) {
  const std::string name = task["task"].as_string();
  const std::string method = name.substr(std::string("schedule_").size());
  srf::Json request = srf::Json::object();
  request["name"] = task["name"];
  std::string when = task["when"].as_string();
  // "@in 10m" (LLM 이 날짜 계산을 틀리지 않게 받는 상대 시각) → 지금 + 그만큼 = "@at"
  if (when.rfind("@in", 0) == 0) {
    const std::string amount = srf::strings::trim(when.substr(3));
    const auto number = srf::strings::to_int(amount.substr(0, amount.empty() ? 0 : amount.size() - 1));
    const char unit = amount.empty() ? 'm' : amount.back();
    const long long seconds = number ? *number * (unit == 'h' ? 3600 : unit == 's' ? 1 : 60) : -1;
    if (seconds <= 0) return {false, "시각 형식이 아니다: " + when, {}};
    const std::time_t at = (std::time(nullptr) + seconds + 59) / 60 * 60;  // @at 은 분까지
    when = "@at " + srf::nodes::local_minute(at);
  }
  if (method == "add") {
    request["cron"] = when;
    request["goal"] = task["command"];
  } else if (method == "update") {
    if (!when.empty()) request["cron"] = when;
    if (task.contains("command")) request["goal"] = task["command"];
    if (task.contains("enabled")) request["enabled"] = task["enabled"];
  } else if (method == "history") {
    request["limit"] = 10;
  }
  srf::Json reply;
  try {
    reply = parsed(context().services().call<srf::msgs::String, srf::msgs::String>("scheduler/" + method,
                                                                                   srf::msgs::String{request.dump()}).data);
  } catch (const std::exception& error) {
    return {false, std::string("scheduler 노드 없음: ") + error.what(), {}};
  }
  if (!reply["ok"].as_bool()) return {false, reply["error"].as_string("실패"), {}};
  const auto line = [](const srf::Json& j) {
    return j["name"].as_string() + ": " + j["cron"].as_string() + " → " + j["goal"].as_string() +
           (j["enabled"].as_bool(true) ? "" : " (꺼짐)") + (j["next_run"].as_string().empty() ? "" : " · 다음 " + j["next_run"].as_string()) +
           (j["last_state"].as_string().empty() ? "" : " · 마지막 " + j["last_state"].as_string()) +
           (j["running"].as_bool() ? " · 지금 실행 중" : "");
  };
  std::string answer;
  if (reply.contains("job")) answer = line(reply["job"]);
  for (const auto& j : reply["jobs"].as_array()) answer += (answer.empty() ? "" : "\n") + line(j);
  for (const auto& r : reply["runs"].as_array()) {
    answer += (answer.empty() ? "" : "\n") + r["started"].as_string() + " " + r["job"].as_string() + " " + r["state"].as_string() +
              " (" + std::to_string(r["seconds"].as_int()) + " s)";
  }
  if (answer.empty()) answer = method == "list" ? "등록된 스케줄이 없다" : method == "history" ? "기록이 없다" : method + " ok";
  return {true, {}, make({{"answer", answer}, {"result", reply}})};
}

}  // namespace srf_recycling_ws
