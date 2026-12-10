// 치우기 스킬 (끝이 있는 것, 팔 · 바퀴 · 그리퍼 · 카메라): 몸 앞을 막은 것 (라이다) 에 붙어 손목 depth 로 재고 팔로 옆으로 쓴다.
//   clear_aside 는 분리수거 주행 (drive_once) 도 길을 막은 것을 치울 때 부른다
#include <algorithm>
#include <cmath>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MissionManager::SkillEnd MissionManager::skill_clear(Handle& handle, int generation) {
  publish_status("running", "clear", "앞 막은 것 치우기");
  set_phase("치우기");
  const auto blocked = blocker(pol_.clear.skill_range_m);  // 단독이라 주행 중 문턱 (drive.stop_x_m) 보다 멀리까지 본다
  if (!blocked) return {"failed", "앞에 막은 것이 없다"};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    pushed_at_.clear();
  }
  std::string error;
  if (!clear_aside(handle, generation, *blocked, error)) return {alive(handle, generation) ? "failed" : "stopped", "치우기: " + error};
  return {"done", "앞 막은 것을 치웠다"};
}

bool MissionManager::clear_aside(Handle& handle, int generation, const Blocker& b, std::string& error) {
  holding_base_ = true;
  struct Release {
    std::atomic<bool>& flag;
    ~Release() { flag = false; }
  } release{holding_base_};
  std::optional<std::array<double, 5>> before;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    before = joints_;
  }
  const auto base_xy = [&]() -> std::optional<srf::msgs::Point> {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      return srf::msgs::Point{t.x, t.y, 0.0};
    } catch (const std::exception&) {
      return std::nullopt;
    }
  };
  std::optional<srf::msgs::Point> still_from;
  int still_k = 0;
  bool stuck = false;
  // 1) 막은 점이 pol_.clear.sweep_x_m 가 되게 붙거나 물러난다 (cmd_vel_recycle 3 cm/s — 충돌 감시가 대상 앞에서 세우지 않게). 물러나는 것은 15 cm 까지.
  //    거리는 라이다 앞 점으로 잰다 — 가까이 가면 라이다가 물체의 다른 면을 봐서 마커와 짝이 안 맞을 때가 있다 (그때 "비었다" 로 보고 3번 만에 실패했다)
  for (int k = 0; k < 200; ++k) {  // 3 cm/s 로 20 s — 치우기 스킬은 0.6 m 에서 붙는다 (~14 s)
    if (!alive(handle, generation)) {
      base(0.0);
      error = "중지";
      return false;
    }
    const auto f = front();
    if (!f || f->x > std::max(pol_.drive.stop_x_m, b.front.x) + 0.10) break;  // 앞이 비었다 (밀렸다·옆면이었다). 치우기 스킬은 더 멀리서 붙는다
    const double gap = f->x - pol_.clear.sweep_x_m;
    if (std::abs(gap) <= 0.015 || (gap < 0.0 && k >= 50)) break;
    // 붙는데 몸이 1 s 동안 1 cm 도 안 움직였다 — 든 물건 · 팔이 먼저 박스에 닿았다 (헛바퀴, 2026-12-09) → 이 자리에서 쓴다
    if (const auto here = base_xy()) {
      if (!still_from || std::hypot(here->x - still_from->x, here->y - still_from->y) > 0.01) still_from = here, still_k = k;
      else if (gap > 0.0 && k - still_k >= 10) {
        stuck = true;
        logger().warn("MissionManager: %s — 앞 %.2f m 까지 붙다가 몸이 막혔다 (팔 · 든 것이 닿았다) → 이 자리에서 쓴다", b.name.c_str(), f->x);
        break;
      }
    }
    base(gap > 0.0 ? 0.03 : -0.03);
    sim_sleep(0.1);
  }
  base(0.0);
  const auto close_point = front();
  if (!close_point || (!stuck && close_point->x > pol_.clear.sweep_x_m + 0.10)) {
    logger().info("MissionManager: %s — 붙고 보니 앞이 비었다, 그냥 간다", b.name.c_str());
    return true;  // 쓸지 않았으니 횟수로 세지 않는다
  }
  auto now_blocked = blocker(pol_.clear.sweep_x_m + 0.10);
  if (!now_blocked) {  // 마커와 짝이 안 맞아도 붙기 시작한 물체로 본다 (크기·방향은 처음 본 마커)
    now_blocked = b;
    now_blocked->front = *close_point;
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto known = std::find_if(pushed_at_.begin(), pushed_at_.end(),
                              [&](const auto& p) { return std::hypot(p.first.x - now_blocked->map.x, p.first.y - now_blocked->map.y) < pol_.clear.push_spot_m; });
    if (known != pushed_at_.end() && known->second >= pol_.clear.max_same_spot) {
      error = now_blocked->name + " 를 " + std::to_string(known->second) + "번 쓸었는데 그대로 막는다";
      return false;
    }
    if (known == pushed_at_.end()) pushed_at_.emplace_back(now_blocked->map, 1);
    else ++known->second;
  }
  // 2) 쓸 자리: 위치는 라이다 (막은 점 — 마커 가운데는 몇 cm 어긋난다), 크기·방향·높이는 depth 로 잰 마커 (scale · yaw · z)
  //    → 몸에서 본 물체 폭 w 를 막은 점 둘레로 놓고, 그 옆 끝 바깥에서 들어가 물체가 몸 통로 (±pol_.drive.corridor_halfwidth_m) 밖으로 나갈 때까지 joint1 호로 쓴다
  const srf::msgs::Point front_at = now_blocked->front;
  double rel = 0.0, w = 0.10, h = 0.05;
  try {
    const double robot_yaw = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
    rel = now_blocked->yaw - robot_yaw;
    w = std::abs(now_blocked->size.x * std::sin(rel)) + std::abs(now_blocked->size.y * std::cos(rel));  // 몸 옆 (y) 으로 본 폭
    h = now_blocked->size.z;
  } catch (const std::exception&) {
  }
  if (!(w > 0.02)) w = now_blocked->category == "obstacle" ? 0.30 : 0.08;
  if (!(h > 0.01)) h = now_blocked->category == "obstacle" ? pol_.clear.box_height_m : 0.05;
  // 물체 옆 끝은 라이다 (깊이) 로 잰다: 앞 점 둘레로 이어진 가까운 점들 — 깊이가 멀리 튀는 곳이 끝 (마커 크기는 박스 폭을 0.08 로 잘못 잰 적이 있다)
  double y_lo = front_at.y - w / 2.0, y_hi = front_at.y + w / 2.0;
  bool lidar_ends = false;  // 라이다로 옆 끝을 쟀나 (못 쟀으면 위 폭 짐작)
  {
    std::optional<srf::msgs::LaserScan> scan;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      scan = scan_;
    }
    try {
      if (scan) {
        if (const auto e = front_extent(*scan, tf_buffer_.lookup_transform("base_link", scan->header.frame_id).transform, front_at)) {
          y_lo = e->first, y_hi = e->second;
          w = y_hi - y_lo;
          lidar_ends = true;
        }
      }
    } catch (const std::exception&) {
    }
  }
  // 붙은 뒤 쓸기 직전 손목 카메라 depth 로 한 번 잰다 (사용자 2026-12-10): 높이 · 몸 옆 양 끝 · 방향.
  //   팔을 앞면 위를 내려다보는 자세 (트래킹과 같은 aim_joints) 로 두고, 라이다로 잰 상자 (앞 x ~ +15 cm, y_lo ~ y_hi, 바닥 ~ 0.45 m) 를 화면 bbox 로 project 해
  //   object_detector 와 같은 locate_shape 로 덩어리를 잡는다. 못 재면 (점 부족 · 너무 가깝다 · 화면 밖) 위 라이다 값 (front_extent + box_height_m) 그대로
  std::string measured_by = "라이다", why;
  bool looked = false;  // 팔을 내려다보는 자세로 옮겼다 — 잰 뒤 쓸기 전 자세 (before) 로 되돌린다 (쓸기 시작 길은 그대로)
  const auto depth_measure = [&]() -> std::optional<detector::FoundObject> {
    double footprint_z = 0.0;
    srf::msgs::Point cam;
    try {
      footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
      const auto v = tf_buffer_.lookup_transform("link5", "camera_color_optical_frame").transform.translation;
      cam = {v.x, v.y, v.z};
    } catch (const std::exception& e) {
      why = std::string("TF: ") + e.what();
      return std::nullopt;
    }
    const srf::msgs::Point at{front_at.x + 0.05, (y_lo + y_hi) / 2.0, footprint_z + h / 2.0};
    const auto q = aim_joints(at, cam, footprint_z, pol_.clear.look_standoff_m, pol_.clear.look_pitch_deg, -2.82, 2.82);
    if (!q) {
      why = "내려다볼 팔 자세가 없다";
      return std::nullopt;
    }
    srf::msgs::moveit::MoveGroupGoal look;
    look.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
    look.grip = -1.0;  // 그리퍼 그대로 (들고 가는 것을 놓지 않게)
    look.speed = pol_.pick.arm_fast;
    look.cartesian = false;
    if (!arm(handle, generation, look, why)) return std::nullopt;
    looked = true;
    const double still = now();  // 팔이 선 뒤 찍은 color · depth 한 쌍 (3 s 까지 기다린다)
    detector::Frame frame;
    for (int k = 0; k < 30 && frame.color.width == 0 && alive(handle, generation); ++k) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (color_.header.stamp > still && depth_.header.stamp > still) frame.color = color_, frame.depth = depth_;
      }
      if (frame.color.width == 0) sim_sleep(0.1);
    }
    if (frame.color.width == 0) {
      why = "팔이 선 뒤 영상이 안 왔다";
      return std::nullopt;
    }
    frame.model = camera_;
    try {  // object_detector::look 과 같게: 영상 시각의 TF (없으면 가장 최근)
      const auto tf_at = [&](const std::string& child) {
        try {
          return tf_buffer_.lookup_transform("base_link", child, frame.color.header.stamp).transform;
        } catch (const std::exception&) {
          return tf_buffer_.lookup_transform("base_link", child).transform;
        }
      };
      frame.base_from_camera = tf_at("camera_color_optical_frame");
      frame.base_from_depth = tf_at("camera_depth_optical_frame");
      frame.gripper_z = tf_at("end_effector_link").translation.z;
    } catch (const std::exception& e) {
      why = std::string("카메라 TF: ") + e.what();
      return std::nullopt;
    }
    std::array<double, 4> bbox{1e9, 1e9, -1e9, -1e9};
    for (const double x : {front_at.x, front_at.x + 0.15})
      for (const double y : {y_lo, y_hi})
        for (const double z : {footprint_z, 0.45})
          if (const auto p = detector::project(frame, srf::msgs::Vector3{x, y, z}))
            bbox = {std::min(bbox[0], (*p)[0]), std::min(bbox[1], (*p)[1]), std::max(bbox[2], (*p)[0]), std::max(bbox[3], (*p)[1])};
    for (auto& v : bbox) v = std::clamp(v, 0.0, 1000.0);
    if (bbox[2] - bbox[0] < 5.0 || bbox[3] - bbox[1] < 5.0) {
      why = "라이다 상자가 화면 밖";
      return std::nullopt;
    }
    auto found = detector::locate_shape(frame, bbox, 0.0, 0.45);
    if (!found || found->pixels < 100) {  // pixels 0 = 덩어리를 못 잡고 가까운 면만 (크기 없음)
      why = found ? "depth 점 부족 (" + std::to_string(found->pixels) + " 화소)" : "depth 없음 (너무 가깝다 · 화면 밖)";
      return std::nullopt;
    }
    return found;
  };
  const auto m = depth_measure();
  if (looked && before) {  // 쓸기는 재기 전과 같은 자세에서 시작한다 (쓸기 동작은 그대로)
    srf::msgs::moveit::MoveGroupGoal back;
    back.joint_goal = {(*before)[0], (*before)[1], (*before)[2], (*before)[3]};
    back.grip = -1.0;
    back.speed = pol_.pick.arm_fast;
    back.cartesian = false;
    std::string ignore;
    if (!arm(handle, generation, back, ignore)) logger().warn("MissionManager: [치우기] 재고 나서 팔을 되돌리지 못했다: %s", ignore.c_str());
  }
  if (m) {
    double floor_z = 0.0;  // find_object 의 center.z = (윗면 + 바닥) / 2
    try {
      floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception&) {
    }
    const double dh = 2.0 * (m->center.z - floor_z);
    const double dw = std::abs(m->footprint[1] * std::sin(m->axis_yaw)) + std::abs(m->footprint[0] * std::cos(m->axis_yaw));  // 몸 옆 (y) 으로 본 폭
    const double lidar_mid = (y_lo + y_hi) / 2.0;
    logger().info("MissionManager: [치우기] depth 로 잰 것: 가운데 (%.3f, %.3f) · 높이 %.3f · 발자국 %.3f x %.3f · 옆 폭 %.3f · 긴 축 %.0f° (길쭉함 %.1f) · %d 화소 | 라이다 y %.3f ~ %.3f",
                  m->center.x, m->center.y, dh, m->footprint[0], m->footprint[1], dw, m->axis_yaw * 180.0 / kPi, m->elongation, m->pixels, y_lo, y_hi);
    if (dh > 0.02 && dh <= 0.45 && dw > 0.02 && dw < 0.6 && std::abs(m->center.y - lidar_mid) < 0.15) {
      // 옆 끝: depth 발자국 폭은 보이는 면만이라 비스듬하면 좁게 나온다 (시뮬 45° 박스 0.14 vs 진실 0.19) — 라이다로 잰 끝이 더 바깥이면 그쪽 (손이 물체 위로 들어가지 않게)
      const double lo = m->center.y - dw / 2.0, hi = m->center.y + dw / 2.0;
      y_lo = lidar_ends ? std::min(y_lo, lo) : lo, y_hi = lidar_ends ? std::max(y_hi, hi) : hi;
      h = dh, w = y_hi - y_lo, measured_by = "depth";
      const double off = std::abs(std::remainder(m->axis_yaw, kPi / 2.0));  // 몸 축 (0° · 90°) 에서 벗어난 만큼
      if (m->elongation > 1.5 && off > 15.0 * kPi / 180.0) logger().info("MissionManager: [치우기] 비스듬하다 (긴 축 %.0f°) — 쓸기는 그대로", m->axis_yaw * 180.0 / kPi);
    } else {
      why = "잰 값이 말이 안 된다";
    }
  }
  if (measured_by != "depth") logger().warn("MissionManager: [치우기] depth 로 못 쟀다 (%s) — 라이다 폭 · 높이 %.3f 로", why.c_str(), h);
  // 가까운 점이 많은 쪽 (물체 몸통이 있는 쪽) 으로 민다 — 덜 밀어도 통로가 빈다. 손은 반대쪽 끝 (깊이가 먼 쪽) 바깥에서 들어간다
  const double mid = (y_lo + y_hi) / 2.0;
  const double side = mid < -0.02 ? -1.0 : (mid > 0.02 ? 1.0 : (side_room(true) >= side_room(false) ? 1.0 : -1.0));
  double floor_z = 0.0;  // 바닥 높이 (base_link) — base_footprint
  try {
    floor_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  const double y_from = side > 0.0 ? y_lo - 0.04 : y_hi + 0.04;  // 미는 쪽 반대편 끝 바깥 (깊이가 먼 쪽)
  const double y_to = side * (pol_.drive.corridor_halfwidth_m + 0.03);                // 손끝이 여기까지 = 물체 안쪽 끝이 통로 밖
  // 손끝 거리 (joint1 축에서) · 높이: 앞면 3 cm 안쪽 · 물체 높이 가운데가 먼저, 팔이 못 닿으면 (바닥 가까이는 0.30 m 가 안 닿았다) 가깝게 · 조금 높게 줄여 간다
  double reach = std::clamp(front_at.x + kArmYawX + (now_blocked->category == "obstacle" ? 0.06 : 0.03), 0.22, 0.30);  // 박스는 깊게 (앞 모서리만 치면 돌기만 했다)
  double z = floor_z + std::clamp(h * 0.5, 0.015, 0.10);
  const auto angle = [&](double y) { return std::clamp(std::asin(std::clamp(y / reach, -0.99, 0.99)), -pol_.head.pan_limit_rad, pol_.head.pan_limit_rad); };
  const auto reachable = [&](double r, double height) {
    const auto ok = [&](double yaw) {
      const srf::msgs::Point p{r * std::cos(yaw) - kArmYawX, r * std::sin(yaw), height};
      for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0)
        if (arm_reaches(p, pitch * kPi / 180.0, floor_z)) return true;
      return false;
    };
    const double save = reach;
    reach = r;
    const bool both = ok(angle(y_from)) && ok(angle(y_to));
    reach = save;
    return both;
  };
  [&] {
    for (double dz = 0.0; dz <= 0.0301; dz += 0.01)
      for (double r = reach; r >= 0.199; r -= 0.02)
        if (reachable(r, z + dz)) {
          reach = r, z += dz;
          return;
        }
  }();
  const double from = angle(y_from), to = angle(y_to);
  const auto tip = [&](double yaw, double height) { return srf::msgs::Point{reach * std::cos(yaw) - kArmYawX, reach * std::sin(yaw), height}; };
  logger().info("MissionManager: %s (%s) 가 길을 막았다 (앞 %.2f m, 폭 %.2f · 높이 %.2f — %s) → 팔로 %s 으로 쓴다 (joint1 %.2f → %.2f rad, 손끝 거리 %.2f · 높이 %.2f)",
                b.name.c_str(), b.category.c_str(), front_at.x, w, h, measured_by.c_str(), side > 0 ? "왼쪽" : "오른쪽", from, to, reach, z);
  publish_status("running", "recycle", b.name + " 이 길을 막았다 → 팔로 " + (side > 0 ? "왼쪽" : "오른쪽") + "으로 쓴다");
  if (!arm_to(handle, generation, tip(from, z + 0.10), pol_.pick.grip_closed, pol_.pick.arm_fast, error)) return false;  // 위에서 들어간다 (몸 쪽으로 접히지 않게)
  if (!arm_to(handle, generation, tip(from, z), -1.0, pol_.pick.arm_fast, error)) return false;
  std::optional<std::array<double, 5>> low;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    low = joints_;
  }
  if (!low) {
    error = "팔 관절 (joint_states) 을 모른다";
    return false;
  }
  srf::msgs::moveit::MoveGroupGoal sweep;
  sweep.joint_goal = {to, (*low)[1], (*low)[2], (*low)[3]};
  sweep.speed = pol_.pick.arm_sweep;
  sweep.cartesian = false;
  if (!arm(handle, generation, sweep, error)) return false;
  sweep.joint_goal = {to, (*low)[1] - 0.4, (*low)[2], (*low)[3]};  // 든다 (어깨를 뒤로)
  sweep.speed = pol_.pick.arm_fast;
  if (!arm(handle, generation, sweep, error)) return false;
  // 3) 팔을 쓸기 전 자세로 (모르면 home)
  srf::msgs::moveit::MoveGroupGoal back;
  if (before) {
    back.joint_goal = {(*before)[0], (*before)[1], (*before)[2], (*before)[3]};
    back.grip = std::max((*before)[4], 0.0);
  } else {
    back.preset = "home";
    back.grip = pol_.pick.grip_open;
  }
  if (carrying_) back.grip = pol_.pick.grip_closed;  // 들고 있는 것을 쓸고 나서 놓지 않게
  back.cartesian = false;
  back.speed = pol_.pick.arm_fast;
  if (!arm(handle, generation, back, error)) return false;
  publish_status("running", "recycle", b.name + " 을 치웠다 → 다시 간다");
  return true;
}

}  // namespace srf_recycling_ws
