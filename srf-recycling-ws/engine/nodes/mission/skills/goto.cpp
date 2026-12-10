// 이동 스킬 (끝이 있는 것, 바퀴 · 팔 · 그리퍼): {"skill":"goto","x":…,"y":…,"yaw"?} 또는 {"skill":"goto","marker":이름} → 그 자리로.
//   길은 분리수거 주행과 같은 drive() (nav_cell 셀·게이트 경로 → navigate_through_poses, 갇히면 물러나기 · 막은 것은 팔로 치우기) 를 그대로 쓴다.
//   그래서 팔 · 그리퍼도 쥔다 (처음 위치로 스킬과 같다). 중지하면 drive() 가 보낸 경로를 취소한다
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
double round_to(double v, double unit) { return std::round(v / unit) * unit; }
}  // namespace

std::optional<srf::msgs::Pose2D> goto_goal(const srf::Json& args, const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& from, std::string& error) {
  std::optional<srf::msgs::Pose2D> goal;
  if (const std::string name = args["marker"].as_string(); !name.empty()) {
    for (const auto& m : markers.markers)
      if (m.name == name) goal = srf::msgs::Pose2D{m.pose.position.x, m.pose.position.y, srf::tfmath::yaw_of(m.pose.orientation)};
    if (!goal) return error = "마커 없음: " + name, std::nullopt;
  } else if (args["x"].is_number() && args["y"].is_number()) {
    const double x = args["x"].as_double(), y = args["y"].as_double();
    goal = srf::msgs::Pose2D{x, y, std::atan2(y - from.y, x - from.x)};  // 방향을 안 주면 가는 쪽을 본다
  } else {
    return error = "목표가 없다 — {\"x\", \"y\", \"yaw\"?} 또는 {\"marker\": 이름}", std::nullopt;
  }
  if (args["yaw"].is_number()) goal->theta = args["yaw"].as_double();
  return goal;
}

MissionManager::SkillEnd MissionManager::skill_goto(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  const auto here = [&]() -> std::optional<srf::msgs::Pose2D> {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
      return srf::msgs::Pose2D{t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  };
  const auto start = here();
  if (!start) return {"failed", "로봇 위치 (map←base_link) 가 없다"};
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::string error;
  const auto goal = goto_goal(args, markers, *start, error);
  if (!goal) return {"failed", error};
  char where[64];
  std::snprintf(where, sizeof(where), "(%.2f, %.2f)", goal->x, goal->y);
  const std::string label = args["marker"].as_string().empty() ? where : args["marker"].as_string() + " " + where;
  auto target = srf::Json::object();
  target["x"] = round_to(goal->x, 0.001);
  target["y"] = round_to(goal->y, 0.001);
  target["yaw"] = round_to(goal->theta, 0.001);
  if (!args["marker"].as_string().empty()) target["marker"] = args["marker"].as_string();
  result["target"] = target;
  publish_status("running", "goto", label + " 로 이동");
  set_phase("이동", label);
  // 진행 글: 남은 거리 (0.2 s 마다) — drive() 는 끝날 때까지 돌려주지 않는다
  std::atomic<bool> moving{true};
  std::thread progress([&] {
    while (moving) {
      if (const auto p = here()) {
        char text[96];
        std::snprintf(text, sizeof(text), "%s 까지 %.2f m", label.c_str(), std::hypot(goal->x - p->x, goal->y - p->y));
        skills_.detail("goto", text);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
  });
  const double t0 = now();
  Drive d = Drive::Failed;
  try {
    d = drive(handle, generation, {*goal}, false, error);
  } catch (...) {
    moving = false;
    progress.join();
    throw;
  }
  moving = false;
  progress.join();
  result["reached"] = d == Drive::Arrived;
  result["took_s"] = round_to(now() - t0, 0.1);
  if (const auto p = here()) {
    auto xy = srf::Json::array();
    xy.push(round_to(p->x, 0.001));
    xy.push(round_to(p->y, 0.001));
    result["final_xy"] = xy;
    result["final_yaw"] = round_to(p->theta, 0.001);
    result["err_m"] = round_to(std::hypot(goal->x - p->x, goal->y - p->y), 0.001);
    result["yaw_err_deg"] = round_to(std::abs(std::remainder(goal->theta - p->theta, 2.0 * kPi)) * 180.0 / kPi, 0.1);
  }
  if (d == Drive::Arrived) return {"done", label + " 에 왔다"};
  if (d == Drive::Stopped) return {"stopped", "이동: 중지"};
  return {"failed", "이동: " + error};
}

}  // namespace srf_recycling_ws
