// 다가가기 스킬 (바퀴 · 팔 · 카메라): {"target": 형태 마커 이름 (shape_N)} → 그리퍼가 쥘 수 있는 자리 · 방향으로 가서 선다.
//   길은 drive() (nav_cell 셀 · 게이트 → navigate_through_poses). 물체 가운데가 몸 정면 lockon.pick_x_m 에 오게 선다.
//   누운 (길쭉한) 것은 긴 축을 몸 앞 방향으로 — 손가락이 몸 옆으로 닫히니 폭을 가로질러 쥔다 (카메라에서 보면 세로로 놓인다).
//   서 있거나 둥근 것은 어느 쪽에서 가도 되니 지금 쪽에서. 선 뒤 긴 축이 15° 넘게 어긋났으면 제자리에서 돌아 맞춘다
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kFineTurn = 0.3;  // rad/s — 미세 보정 회전. 기본 1.6 은 작은 보정도 ±15° 지나쳐 3 번 다 왔다 갔다 했다 (seed 42, 2026-12-13)
std::string prop(const srf::msgs::MapMarker& m, const char* key) {
  for (const auto& kv : m.properties)
    if (kv.key == key) return kv.value;
  return {};
}
}  // namespace

void MissionManager::shape_watch(bool on) {
  try {
    (void)call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", srf::msgs::SetBoolRequest{on});
    shape_watch_on_ = on;
  } catch (const std::exception& e) {
    logger().warn("MissionManager: 형태 감지 %s 실패: %s", on ? "켜기" : "끄기", e.what());
  }
}

std::vector<MissionManager::Shape> MissionManager::shapes() {
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  std::vector<Shape> out;
  for (const auto& m : markers.markers)
    if (m.name.rfind("shape_", 0) == 0)
      out.push_back({m.name, prop(m, "class"), m.pose.position, srf::tfmath::yaw_of(m.pose.orientation), m.scale, prop(m, "pose") == "standing", std::atoi(prop(m, "seen").c_str())});
  return out;
}

// 기다리는 시계는 로봇 시간 (now — 시뮬레이터가 넘겨주는 시계, 배속을 따른다. 실기에서는 실제 시간과 같다).
//   단 YOLO 검출 서버는 시뮬레이터 밖이라 응답이 실제 시간 0.3~0.6 s — 10 배속의 로봇 2 s 는 실제 0.2 s 라 결과가 오기 전에 끝난다: 검출은 실제 1 s 는 기다린다
void MissionManager::wait_shape(const std::string& name, double timeout_s) {
  const double until = now() + timeout_s;
  const int from = shape_of(name).value_or(Shape{}).seen;
  while (now() < until && shape_of(name).value_or(Shape{}).seen < from + 2) std::this_thread::sleep_for(std::chrono::milliseconds(10));
}

void MissionManager::wait_seen(double timeout_s) {
  const double until = now() + timeout_s;
  const auto wall_min = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  int from = 0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    from = seen_seq_;
  }
  for (;;) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (seen_seq_ >= from + 2) return;  // 하나는 팔이 움직일 때 찍었을 수 있다
    }
    if (now() >= until && std::chrono::steady_clock::now() >= wall_min) return;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

// name 이 비면 (버튼) 로봇에서 가장 가까운 형태 마커
std::optional<MissionManager::Shape> MissionManager::shape_of(const std::string& name) {
  std::optional<Shape> best;
  srf::msgs::Point me{};
  if (name.empty()) {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      me = {t.x, t.y, 0.0};
    } catch (const std::exception&) {
    }
  }
  for (auto& s : shapes())
    if (name.empty() ? !best || std::hypot(s.map.x - me.x, s.map.y - me.y) < std::hypot(best->map.x - me.x, best->map.y - me.y) : s.name == name) best = s;
  return best;
}

bool MissionManager::look_at(Handle& handle, int generation, const srf::msgs::Point& map_point, double standoff, double pitch_deg, double pan_rad, std::string& why) {
  srf::msgs::Point at, cam;
  double footprint_z = 0.0;
  try {
    const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), map_point);
    at = {b.x, b.y, b.z};
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    const auto v = tf_buffer_.lookup_transform("link5", "camera_color_optical_frame").transform.translation;
    cam = {v.x, v.y, v.z};
  } catch (const std::exception& e) {
    return why = std::string("TF: ") + e.what(), false;
  }
  const auto q = aim_joints(at, cam, footprint_z, standoff, pitch_deg, -2.82, 2.82, true);
  if (!q) return why = "겨눌 팔 자세가 없다", false;
  srf::msgs::moveit::MoveGroupGoal goal;
  goal.joint_goal = {std::clamp((*q)[0] + pan_rad, -pol_.search.look_pan_rad, pol_.search.look_pan_rad), (*q)[1], (*q)[2], (*q)[3]};
  goal.grip = pol_.pick.grip_open;
  goal.speed = pol_.search.look_speed;
  goal.cartesian = false;
  return arm(handle, generation, goal, why);
}

MissionManager::SkillEnd MissionManager::skill_approach(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  std::string name = args["target"].as_string();  // 비면 가장 가까운 형태 마커
  publish_status("running", "approach", "다가가기: " + name);
  set_phase("다가가기", name);
  shape_watch(true);
  const auto s = shape_of(name);
  if (!s) return {"failed", "형태 마커가 없다: " + name};
  name = s->name;
  srf::msgs::Pose2D robot;
  try {
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
  } catch (const std::exception& e) {
    return {"failed", std::string("로봇 위치가 없다: ") + e.what()};
  }
  const double stand = pol_.lockon.pick_x_m;
  // 설 자리 (map): 물체 가운데가 몸 정면 stand 에 오게. 누운 (길쭉한) 것은 긴 축 방향 — 두 방향 중 로봇에서 가까운 쪽 (반대 끝으로 돌아가면 물체를 빙 돈다),
  //   서 있거나 둥근 것은 로봇에서 물체 쪽
  //   straight: 긴 축을 안 따르고 로봇에서 물체 쪽으로 (긴 축 쪽 자리에 못 갈 때 — 붙은 뒤 정렬 스킬이 팔로 옮긴다)
  bool straight = false;
  const auto stand_pose = [&](const Shape& o, const srf::msgs::Pose2D& from) {
    const bool lie = !straight && !o.standing && o.size.x / std::max(o.size.y, 1e-3) >= pol_.pick.lying_elongation;
    const auto spot = [&](double a) { return std::hypot(o.map.x - stand * std::cos(a) - from.x, o.map.y - stand * std::sin(a) - from.y); };
    const double h = lie ? (spot(o.yaw) <= spot(o.yaw + kPi) ? o.yaw : o.yaw + kPi) : std::atan2(o.map.y - from.y, o.map.x - from.x);
    return srf::msgs::Pose2D{o.map.x - stand * std::cos(h), o.map.y - stand * std::sin(h), h};
  };
  const bool lying = !s->standing && s->size.x / std::max(s->size.y, 1e-3) >= pol_.pick.lying_elongation;
  const auto goal = stand_pose(*s, robot);
  logger().info("MissionManager: [다가가기] %s (%.2f, %.2f) %.0f×%.0f×%.0f cm %s 긴 축 %.0f° → 설 자리 (%.2f, %.2f) 방향 %.0f°", name.c_str(), s->map.x, s->map.y, s->size.x * 100,
                s->size.y * 100, s->size.z * 100, s->standing ? "서 있다" : lying ? "누웠다" : "둥글다", s->yaw * 180 / kPi, goal.x, goal.y, goal.theta * 180 / kPi);
  std::string error;
  auto d = drive(handle, generation, {goal}, false, error, &s->map);
  if (d == Drive::Failed && lying && alive(handle, generation)) {  // 긴 축 쪽 자리 (벽 옆 · 셀 밖) 에 못 갔다 → 정면으로 붙는다 (정렬은 팔로)
    logger().warn("MissionManager: [다가가기] %s 긴 축 쪽 자리에 못 갔다 (%s) → 정면으로 붙는다", name.c_str(), error.c_str());
    straight = true;
    error.clear();
    const auto tf0 = tf_buffer_.lookup_transform("map", "base_link").transform;
    d = drive(handle, generation, {stand_pose(*s, {tf0.translation.x, tf0.translation.y, srf::tfmath::yaw_of(tf0.rotation)})}, false, error, &s->map);
  }
  if (d != Drive::Arrived) return {d == Drive::Stopped ? "stopped" : "failed", "다가가기: " + (error.empty() ? std::string("중지") : error)};
  // 미세 접근: nav 의 도착 허용 오차가 커서 (실측 19 cm · 20°) 깊이로 다시 잰 마커로 설 자리를 새로 구해 → 그쪽으로 돌고 → 가고 → 방향을 맞춘다 (5 번까지, 느린 회전)
  //   손목 카메라가 물체를 보게 팔을 겨누고 (집기와 같은 자세) 깊이 몇 장이 모이길 기다린 뒤 잰다
  const auto aim_and_wait = [&](const Shape& o) {
    std::string why;
    if (look_at(handle, generation, o.map, pol_.clear.look_standoff_m, pol_.clear.look_pitch_deg, 0.0, why)) wait_shape(o.name, pol_.search.first_detect_wait_s);
    else logger().info("MissionManager: [다가가기] 겨누지 못했다: %s", why.c_str());
  };
  Shape fresh = *s;
  const auto forward = [&](double meters) {  // 똑바로 앞으로 (앞 라이다를 보며)
    const int steps = static_cast<int>(meters / 0.006);
    for (int k = 0; alive(handle, generation) && k < steps; ++k) {
      // 앞 라이다 점이 남은 거리 + 몸 앞 끝 (0.069) + 1 cm 보다 가까우면 선다 — 단, 가는 물체 자신 (서 있는 것은 라이다 높이에 걸린다) 이면 멈추지 않는다.
      //   주행의 stop_x_m (0.33) 을 쓰면 10 cm 만 가면 되는데 33 cm 안의 벽에 막혀 한 걸음도 못 가 5 번 다 제자리였다 (seed 42, 2026-12-13)
      const auto f = front();
      const auto tgt = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), fresh.map);
      if (f && f->x < (steps - k) * 0.006 + 0.08 && std::hypot(f->x - tgt.x, f->y - tgt.y) > 0.12) break;
      base(0.06);
      sim_sleep(0.1);
    }
    base(0.0);
  };
  for (int i = 0; i < 5 && alive(handle, generation); ++i) {
    aim_and_wait(fresh);
    fresh = shape_of(name).value_or(fresh);
    const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
    const srf::msgs::Pose2D at{tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
    const auto want = stand_pose(fresh, at);
    const auto e = srf::tfmath::apply(srf::tfmath::inverse(tf), srf::msgs::Point{want.x, want.y, 0.0});  // 설 자리 (몸 기준)
    const double dist = std::hypot(e.x, e.y), turn_end = std::remainder(want.theta - at.theta, 2 * kPi);
    logger().info("MissionManager: [다가가기] 미세 %d: 설 자리까지 %.0f cm (몸 앞 %.0f · 옆 %.0f), 방향 %.0f° 어긋남", i + 1, dist * 100, e.x * 100, e.y * 100, turn_end * 180 / kPi);
    if (dist < 0.03 && std::abs(turn_end) < 0.10) break;  // 2 cm · 6° — 손목 회전이 없어 몸 방향이 쥐는 방향이다
    double facing = 0.0;
    if (dist >= 0.03) {
      facing = std::atan2(e.y, e.x);
      // 설 자리가 몸 뒤쪽 (90° 넘게) 이면 돌아서 가지 않고 반대로 돌아 뒤로 간다 — 122° 돌고 못 가고 다시 −110° 돌기를 되풀이했다
      const bool behind = std::abs(facing) > kPi / 2;
      const double face = behind ? std::remainder(facing + kPi, 2 * kPi) : facing;
      if (std::abs(face) > 0.05 && !turn(handle, generation, face, std::abs(face) > 0.6 ? 1.0 : kFineTurn)) return {alive(handle, generation) ? "failed" : "stopped", "다가가기: 제자리에서 못 돌았다"};
      if (behind) back_out(handle, generation, dist);
      else forward(dist);
    }
    const auto tf2 = tf_buffer_.lookup_transform("map", "base_link").transform;
    if (const double rest = std::remainder(want.theta - srf::tfmath::yaw_of(tf2.rotation), 2 * kPi); std::abs(rest) > 0.05 && !turn(handle, generation, rest, std::abs(rest) > 0.6 ? 1.0 : kFineTurn))
      return {alive(handle, generation) ? "failed" : "stopped", "다가가기: 제자리에서 못 돌았다"};
  }
  // 팔은 접지 않는다 — 물체를 본 자세 그대로 종류 확인 · 집기로 (사용자 2026-12-13: 주행 자세로 갔다가 다시 펴는 왕복)
  const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
  const auto in_base = srf::tfmath::apply(srf::tfmath::inverse(tf), fresh.map);
  const double off = lying ? std::remainder(fresh.yaw - srf::tfmath::yaw_of(tf.rotation), kPi) : 0.0;
  logger().info("MissionManager: [다가가기] 끝 — 물체 몸 앞 (%.1f, %.1f) cm, 긴 축 어긋남 %.0f°", in_base.x * 100, in_base.y * 100, off * 180 / kPi);
  result["target"] = name;
  // 정면에 못 섰으면 (벽 옆이라 설 자리에 못 갔다 — 미세 접근이 19 cm 에서 안 줄었다) 집으러 가지 않는다: 옆 17 cm 의 물체를 팔이 못 집었다 (IK 도달 불가, seed 42)
  if (std::abs(in_base.y) > 0.06 || in_base.x < 0.12 || in_base.x > 0.32) {
    result["front_cm"] = std::round(in_base.x * 1000) / 10.0;
    result["side_cm"] = std::round(in_base.y * 1000) / 10.0;
    char text[120];
    std::snprintf(text, sizeof(text), "%s 정면에 못 섰다 (몸 앞 %.0f · 옆 %.0f cm)", name.c_str(), in_base.x * 100, in_base.y * 100);
    return {"failed", text};
  }
  result["lying"] = lying;
  result["straight"] = straight;
  result["front_cm"] = std::round(in_base.x * 1000) / 10.0;
  result["side_cm"] = std::round(in_base.y * 1000) / 10.0;
  result["axis_off_deg"] = std::round(off * 1800 / kPi) / 10.0;
  return {"done", name + " 앞에 섰다"};
}

}  // namespace srf_recycling_ws
