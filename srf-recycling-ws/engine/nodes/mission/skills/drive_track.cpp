// 주행 트래킹 스킬 (계속 도는 것, 카메라만) — 사용자 2026-12-10 "주행중에 주행중트래킹을 켜놓고 그냥 흔들림 최소한으로 해서 트래킹" ·
//   "주행자세에서 joint1만 가지고 움직이면서 돌자, 어차피 (카메라에) 바닥부터 위까지 보이니깐".
//   주행 자세 (poses.cruise) 의 joint2~4 는 그대로, joint1 만 돌려 물체를 트래킹과 같은 노란 + 가로에 둔다. 물체 고르기 · 검출 사이 이어가기
//   (odom 자리 · 트랙 id) 는 트래킹의 Tracker (track_see) 를 그대로 쓴다. 관절은 트래킹과 같은 arm_servo/joint_target (→ joint_state_mux 40).
//   흔들림: + 에서 deadband 안이면 안 움직이고, 목표 각은 저역 통과, joint1 은 속도 제한 (joint1_follow). center_after_s 넘게 못 보면 가운데로 천천히.
//   팔 자원은 안 쥔다 (goto 가 팔을 쥐어서 쥐면 같이 못 돈다) — 대신 비켜 준다: arm() (MoveIt) 이 팔을 움직이는 동안 (goto 가 길 막은 것을 치울 때 등) ·
//   goto · home 밖의 팔 스킬 (트래킹 · 자세 · 행동 · 분리수거 …) 이 도는 동안 · 팔이 주행 자세가 아닐 때 (수납 등) 는 내지 않는다.
#include <algorithm>
#include <cmath>

#include "nodes/mission/mission_manager.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kCruiseTol = 0.1;  // joint2~4 가 주행 자세에서 이 안 (rad) 일 때만 낸다 — 다른 자세 (수납 등) 를 arm_servo 로 끌어오지 않는다
}  // namespace

double joint1_aim(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj, const std::array<double, 2>& ray, double footprint_z) {
  constexpr double h = 1e-3;
  const double e = servo_error(q, link5_camera, obj, ray, footprint_z)[0];
  auto q2 = q;
  q2[0] += h;
  const double slope = (servo_error(q2, link5_camera, obj, ray, footprint_z)[0] - e) / h;
  return std::abs(slope) < 0.2 ? q[0] : q[0] - e / slope;  // 기울기가 거의 없다 (물체가 joint1 축 위) — 그대로
}

std::array<double, 2> joint1_follow(double q, double aim, double want, double deadband, double smooth, double max_step) {
  aim += smooth * (want - aim);  // 저역 통과 — 검출 상자 · 깊이가 튀어도 목표는 조금만
  const double err = aim - q;
  if (std::abs(err) <= deadband) return {q, aim};  // 데드밴드: 그 자리
  return {q + std::clamp(err - std::copysign(deadband, err), -max_step, max_step), aim};  // 데드밴드 밖으로 나간 만큼만 (멈췄다 튀지 않게), 속도 제한
}

srf::msgs::String MissionManager::drive_track(Handle& handle, const srf::Json& args) {
  srf::Json result = srf::Json::object();
  result["command"] = "drive_track";
  if (const auto why = skills_.start("drive_track", now()); !why.empty()) {
    skills_.reject("drive_track", why, now());
    publish_skills();
    result["ok"] = false;
    result["state"] = "rejected";
    result["error"] = "거부: " + why;
    return srf::msgs::String{result.dump()};
  }
  logger().info("MissionManager: [스킬] 주행 트래킹 시작");
  drive_track_stop_ = false;
  publish_skills();
  set_watch(true);  // 검출기를 켠다
  const std::string target = args["target"].is_number() ? std::to_string(args["target"].as_int()) : args["target"].as_string();
  // shortcut: 정책 · 주행 자세는 시작 때 한 번 복사 — 같이 도는 goto 가 시작하며 pol_ · poses_ 를 다시 읽는다 (track_see 는 pol_.track 숫자만 읽는다).
  //   정책을 바꾸면 주행 트래킹을 껐다 켠다
  const auto dp = pol_.drive_track;
  const double pan = pol_.head.pan_limit_rad;
  std::array<double, 4> cruise{};
  std::string error;
  try {
    std::lock_guard<std::mutex> lock(poses_mutex_);
    cruise = pose("cruise");
  } catch (const std::exception& e) {
    error = e.what();
  }
  const auto actual = [&]() -> std::optional<std::array<double, 4>> {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joints_) return std::nullopt;
    return std::array<double, 4>{(*joints_)[0], (*joints_)[1], (*joints_)[2], (*joints_)[3]};
  };
  const auto in_cruise = [&](const std::array<double, 4>& q) {
    for (std::size_t k = 1; k < 4; ++k)
      if (std::abs(q[k] - cruise[k]) > kCruiseTol) return false;
    return true;
  };
  if (error.empty()) {  // 팔이 놀고 있고 주행 자세가 아니면 MoveIt 으로 주행 자세에 (다른 스킬이 팔을 쥐었으면 그 스킬이 돌려놓을 때까지 기다린다)
    const auto q = actual();
    if (skills_.holder("팔").empty() && (!q || !in_cruise(*q)) && !arm_pose(handle, generation_.load(), {}, "cruise", error)) error = "주행 자세로 못 간다: " + error;
  }
  Tracker tr;
  tr.wanted = target;
  tr.standoff = pol_.track.standoff_m;
  if (error.empty()) (void)track_begin(tr, error);
  bool paused = true;  // 비켜 주는 중 — 다시 낼 때 실제 joint1 에서 시작 (튀지 않게)
  std::string pause_why;
  double aim = 0.0, step = 0.0;
  int reversals = 0;  // joint1 걸음이 0.005 rad 넘게 앞 틱과 거꾸로 간 횟수 (출렁임)
  for (int tick = 0; error.empty() && !drive_track_stop_ && !handle.is_cancel_requested() && !closing_; ++tick) {
    track_see(tr);
    const auto holder = skills_.holder("팔");
    const auto q = actual();
    const std::string why_not = arm_moving_.load() > 0                                       ? "팔이 움직이는 중 (MoveIt)"
                                : !(holder.empty() || holder == "goto" || holder == "home") ? holder + " 가 팔을 쓰는 중"
                                : !q || !in_cruise(*q)                                      ? "팔이 주행 자세가 아니다"
                                                                                            : "";
    if (!why_not.empty()) {
      if (!paused || why_not != pause_why) logger().info("MissionManager: [주행 트래킹] 비켜 준다 — %s", why_not.c_str());
      paused = true, pause_why = why_not;
      if (tick % 10 == 0) skills_.detail("drive_track", "쉰다: " + why_not);
      continue;
    }
    if (paused) {
      if (!pause_why.empty()) logger().info("MissionManager: [주행 트래킹] 다시 낸다 (joint1 %.3f 에서)", (*q)[0]);
      tr.q[0] = aim = (*q)[0];
      paused = false, pause_why.clear(), step = 0.0;
    }
    const auto where = track_where(tr);
    const bool lost = !where || track_lost_s(tr) > dp.center_after_s;
    const std::array<double, 4> q4{tr.q[0], cruise[1], cruise[2], cruise[3]};
    const auto ray = track_ray(tr.cross);
    const double want = lost ? cruise[0] : std::clamp(joint1_aim(q4, tr.link5_camera, *where, ray, tr.footprint_z), -pan, pan);
    const auto [next, a] = lost ? joint1_follow(tr.q[0], aim, want, 0.0, 1.0, dp.center_speed * 0.05)  // 틱 50 ms
                                : joint1_follow(tr.q[0], aim, want, dp.deadband_deg * kPi / 180.0, dp.smooth, dp.max_joint_speed * 0.05);
    if (std::abs(next - tr.q[0]) > 0.005 && (next - tr.q[0]) * step < 0.0) ++reversals;
    if (next != tr.q[0]) step = next - tr.q[0];
    aim = a;
    tr.q = {next, cruise[1], cruise[2], cruise[3]};
    srf::msgs::JointState command;
    command.name = {"joint1", "joint2", "joint3", "joint4"};  // 그리퍼는 arm_servo 가 마지막 명령값을 지킨다
    command.position = {tr.q[0], tr.q[1], tr.q[2], tr.q[3]};
    publish<srf::msgs::JointState>("arm_servo/joint_target", command, srf::QOS_COMMAND);  // arm_servo → joint_state_mux (40) — 트래킹과 같은 길
    drive_track_sent_ = now();
    if (tick % 20 == 0)
      logger().info("MissionManager: [주행 트래킹] %s · joint1 낸 %.3f 실제 %.3f 목표 %.3f · + 에서 가로 %.1f° · 거꾸로 %d", lost ? "가운데로" : tr.category_seen.c_str(),
                    tr.q[0], (*q)[0], want, where ? servo_error(tr.q, tr.link5_camera, *where, ray, tr.footprint_z)[0] * 180.0 / kPi : 0.0, reversals);
    if (tick % 10) continue;
    auto stats = track_stats(tr);
    stats["joint1"] = std::round(tr.q[0] * 1000.0) / 1000.0;
    stats["reversals"] = static_cast<std::int64_t>(reversals);
    skills_.result("drive_track", stats);
    skills_.detail("drive_track", !tr.confirmed ? (target.empty() ? "+ 둘레에서 고르는 중" : target + " 를 찾는 중")
                                  : lost        ? tr.category_seen + " 를 못 본다 — 가운데로"
                                                : tr.category_seen + (track_lost_s(tr) < 0.5 ? " 를 joint1 로 + 에 둔다" : " 를 기억한 자리로 (안 보임)"));
  }
  track_end(tr);
  const auto stats = track_stats(tr);
  for (const auto& [k, v] : stats.as_object()) result[k] = v;
  result["reversals"] = static_cast<std::int64_t>(reversals);
  result["ok"] = error.empty();
  result["state"] = error.empty() ? "stopped" : "failed";
  result[error.empty() ? "detail" : "error"] = error.empty() ? std::string("주행 트래킹: 중지") : error;
  const double took = skills_.finish("drive_track", error.empty() ? "중지" : "실패", result, now());
  if (!skills_.camera_busy("drive_track")) set_watch(false);  // 감지 · 트래킹이 쓰는 중이면 켜 둔다
  logger().info("MissionManager: [스킬] 주행 트래킹 시작 → %s (%.1f s)%s%s", error.empty() ? "중지" : "실패", took, error.empty() ? "" : " — ", error.c_str());
  publish_skills();
  return srf::msgs::String{result.dump()};
}

}  // namespace srf_recycling_ws
