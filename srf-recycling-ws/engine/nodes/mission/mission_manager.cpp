#include "mission_manager.hpp"

#include <algorithm>
#include <cctype>

#include "srf/qos.hpp"
#include <thread>

#include "srf/tf/math.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  // "중지하고 처음위치로" · "처음위치로" · "원위치" · "복귀" → 하던 것을 멈추고 출발 자리로
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류는 나누지 않는다: 보이는 것을 다 집어 종류대로 회수통에 넣는다
  if (has("분리수거") || has("recycle")) return "recycle";
  return std::nullopt;
}

std::vector<srf::msgs::Pose2D> search_route(const srf::msgs::MapMarkers& markers) {
  std::vector<std::pair<int, srf::msgs::Pose2D>> found;
  for (const auto& m : markers.markers) {
    if (m.kind != "search" || m.name.rfind("search_", 0) != 0) continue;
    try {
      found.push_back({std::stoi(m.name.substr(7)), {m.pose.position.x, m.pose.position.y, srf::tfmath::yaw_of(m.pose.orientation)}});
    } catch (const std::exception&) {  // search_ 뒤가 번호가 아니다
    }
  }
  std::sort(found.begin(), found.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
  std::vector<srf::msgs::Pose2D> route;
  for (const auto& [n, pose] : found) route.push_back(pose);
  return route;
}

std::optional<std::string> seen_wanted(const srf::Json& seen, const std::set<std::string>& wanted) {
  std::optional<std::string> best;
  double best_area = 0.0;
  if (!seen["objects"].is_array()) return best;
  for (const auto& o : seen["objects"].as_array()) {
    const std::string category = o["category"].as_string();
    if (!wanted.count(category) || !o["bbox"].is_array() || o["bbox"].as_array().size() != 4) continue;
    const auto& b = o["bbox"].as_array();
    const double area = (b[2].as_double() - b[0].as_double()) * (b[3].as_double() - b[1].as_double());
    if (area > best_area) best_area = area, best = category;
  }
  return best;
}

MissionManager::MissionManager(srf::Context& context) : Node(context, "mission_manager") {
  register_recycle_action_codec();
  publish_status("idle", "", "");
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  through_ = std::make_unique<ThroughClient>(context, srf::msgs::nav2::NAVIGATE_THROUGH_POSES_ACTION);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  seen_subscription_ = subscribe<srf::msgs::String>("object_detector/seen", [this](const srf::msgs::String& m) {
    const auto seen = srf::Json::parse(m.data);
    if (!seen) return;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto category = seen_wanted(*seen, wanted_);
    // 한 장만으로는 멈추지 않는다 (검출기 헛것): 같은 종류가 두 장 잇달아 (RealSense·Pi 번갈아) 보이면
    if (category && *category == candidate_) found_ = category;
    candidate_ = category.value_or("");
  });
  server_ = std::make_unique<Server>(
      context, "recycle", [this](Handle& handle) { return run(handle); },
      [this](const srf::msgs::String& goal) {
        // 한 번에 하나. 단 "처음위치로" 는 하던 미션을 멈추게 하고 받는다 (run 이 generation 을 올린다)
        return parse_command(goal.data) == "home" || active_.load() == 0;
      });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("recycle/stop", [this](const srf::msgs::TriggerRequest&) {
    if (active_.load() == 0) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    ++generation_;
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  logger().info("MissionManager: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

srf::msgs::String MissionManager::run(Handle& handle) {
  const std::string text = handle.goal().data;
  const auto command = parse_command(text);
  srf::Json result = srf::Json::object();
  result["command"] = command.value_or("");
  const auto finish = [&](const std::string& state, const std::string& detail) {
    publish_status(state, command.value_or(""), detail);
    result["ok"] = state == "done";
    result[state == "done" ? "detail" : "error"] = detail;
    return srf::msgs::String{result.dump()};
  };
  if (!command) return finish("failed", "모르는 명령: \"" + text + "\" (분리수거해 · 중지하고 처음위치로, 중지는 recycle/stop)");
  const int generation = ++generation_;  // 하던 run 은 이걸 보고 멈춘다
  ++active_;
  struct Leave {
    std::atomic<int>& n;
    ~Leave() { --n; }
  } leave{active_};
  logger().info("MissionManager: 명령 %s (\"%s\")", command->c_str(), text.c_str());
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::string error;
  const auto ended = [&](Drive d, const std::string& what) {
    return finish(d == Drive::Stopped ? "stopped" : "failed", what + (d == Drive::Stopped ? ": 중지" : ": " + error));
  };

  if (*command == "home") {
    set_watch(false);
    const auto home = std::find_if(markers.markers.begin(), markers.markers.end(), [](const auto& m) {
      return m.name == "robot_home" ||
             std::any_of(m.properties.begin(), m.properties.end(), [](const auto& kv) { return kv.key == "role" && kv.value == "start"; });
    });
    if (home == markers.markers.end()) return finish("failed", "처음 위치 (robot_home) 마커가 없다");
    publish_status("running", *command, "처음 위치로");
    const srf::msgs::Pose2D goal{home->pose.position.x, home->pose.position.y, srf::tfmath::yaw_of(home->pose.orientation)};
    const auto d = drive(handle, generation, {goal}, false, error);
    return d == Drive::Arrived ? finish("done", "처음 위치에 왔다") : ended(d, "처음 위치로");
  }

  // 분리수거해
  const auto route = search_route(markers);
  if (route.empty()) return finish("failed", "탐색 경로가 없다 — 미션-마커 [+ 탐색 점]");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    wanted_ = {"can", "pet", "paper"};  // shortcut: 넣은 것을 아직 안 센다 — 넣기 단계에서 빼 간다
  }
  set_watch(true);  // 처음부터 켠다 — 가는 길의 물체도 마커가 돼야 scan_object_filter 가 로컬 costmap 에서 지운다 (1번까지는 찾아도 안 멈춘다: look=false)
  std::this_thread::sleep_for(std::chrono::seconds(2));  // shortcut: 첫 검출 (왕복 ~0.6 s) 이 마커를 올릴 시간 — 고정 대기, 검출 첫 결과를 기다리게 바꿀 수 있다
  publish_status("running", *command, "탐색 경로 1번으로");
  auto d = drive(handle, generation, {route.front()}, false, error);
  if (d != Drive::Arrived) return ended(d, "탐색 경로 1번으로");
  const std::vector<srf::msgs::Pose2D> rest(route.begin() + 1, route.end());
  if (!rest.empty()) {
    publish_status("running", *command, "탐색 중: 1 → " + std::to_string(route.size()) + "번");
    d = drive(handle, generation, rest, true, error);
  }
  if (d == Drive::Found) {
    std::string category;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      category = found_.value_or("");
    }
    // shortcut: 1단계는 여기서 끝 — 다가가기·눕히기·정렬·집기 (2단계) 가 이어받는다 (검출은 켠 채로)
    return finish("done", "찾았다: " + category + " — 멈췄다 (집기는 다음 단계)");
  }
  set_watch(false);
  return d == Drive::Arrived ? finish("done", "탐색 경로 끝 — 대상을 못 찾았다") : ended(d, "탐색");
}

MissionManager::Drive MissionManager::drive(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look,
                                      std::string& error) {
  srf::msgs::Pose2D start;
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
    start = {t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
  } catch (const std::exception& e) {
    error = std::string("로봇 위치 (map←base_link) 가 없다: ") + e.what();
    return Drive::Failed;
  }
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
    found_.reset();
    candidate_.clear();
  }
  const auto plan = plan_route(markers, start, goals, error);
  if (!plan) return Drive::Failed;
  const auto nav = through_->send_goal(through_poses_goal(*plan, srf::msgs::Header{now(), "map"}));
  if (!nav->accepted()) {
    error = "bt_navigator 가 거부";
    return Drive::Failed;
  }
  while (true) {
    if (!alive(handle, generation)) {
      (void)nav->cancel();
      return Drive::Stopped;
    }
    if (look) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (found_) {
        (void)nav->cancel();
        return Drive::Found;
      }
    }
    const auto done = nav->result(0.1);
    if (done.status == srf::GoalStatus::Accepted) continue;
    // bt_navigator 는 길을 못 내도 Succeeded 로 끝내고 결과의 error_code 에 담는다 — 그것도 실패다
    const auto* r = std::any_cast<srf::msgs::nav2::NavigateThroughPosesResult>(&done.result);
    if (done.status == srf::GoalStatus::Succeeded && r && r->error_code == srf::msgs::nav2::NavigateThroughPosesResult::NONE) return Drive::Arrived;
    error = r && !r->error_msg.empty() ? r->error_msg : "bt_navigator 가 멈췄다 (code " + std::to_string(r ? r->error_code : -1) + ")";
    return Drive::Failed;
  }
}

void MissionManager::set_watch(bool on) {
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_watch", srf::msgs::SetBoolRequest{on});
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 검출 %s 실패: %s", on ? "켜기" : "끄기", e.what());  // 카메라 없는 실행 (enable_camera=false)
  }
}

void MissionManager::publish_status(const std::string& state, const std::string& command, const std::string& detail) {
  srf::Json out = srf::Json::object();
  out["state"] = state;
  out["command"] = command;
  out["detail"] = detail;
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

}  // namespace srf_recycling_ws
