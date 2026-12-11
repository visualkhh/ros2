// 트래킹 스킬 (계속 도는 것, 팔 · 그리퍼 · 카메라) 과 그 속 화면 서보 (Tracker) — 다가가기 · 집기 접근 (approach.cpp) 도 이것으로 물체를 붙든다.
//   화면 서보 (visual servo, 사용자 2026-12-10): 물체가 손목 카메라 화면의 노란 + (그리퍼 손가락 사이, seen.gripper + offset) 에 머물게
//   화면 오차 (물체 − +, 각으로) 를 관절에 비례해서 고친다 — joint1 좌우 · joint4 위아래, joint2/3 은 카메라-물체 거리 track.standoff_m.
//   검출 사이 (깜빡임 · 0.5 s 늦음) 는 물체 자리를 odom 에 두고 트랙 id + TF (찍은 때 · 지금) 로 이어간다 — 몸이 돌거나 가도 따라간다.
//   (예전: 3D 가운데값이 move_m 넘게 바뀔 때만 aim_joints 로 다시 겨눔 — 서서 기다리고 튀었다)
#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kJumpStep = 0.02;    // 낸 관절이 틱에 이보다 많이 바뀌며 앞 틱과 거꾸로 가면 "튐" 으로 센다 (시험 숫자 — 출렁임)
constexpr double kCrossPx = 250.0;    // 시험 숫자: + 에서 이 안 (화면 1000 기준)
}  // namespace

std::array<double, 3> servo_error(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj,
                                  const std::array<double, 2>& ray, double footprint_z) {
  const auto& c0 = link5_camera.translation;
  const auto c = arm_camera_tcp(q, srf::msgs::Point{c0.x, c0.y, c0.z}, footprint_z)[0];
  // base_link → link5 회전은 Rz(joint1) · Ry(joint2+3+4) (arm_camera_tcp 와 같은 기하) — 거꾸로 돌려 광학 좌표로
  const double yaw = q[0], p = q[1] + q[2] + q[3];
  const double vx = obj.x - c.x, vy = obj.y - c.y, vz = obj.z - c.z;
  const double x1 = vx * std::cos(yaw) + vy * std::sin(yaw), y1 = -vx * std::sin(yaw) + vy * std::cos(yaw);
  const srf::msgs::Vector3 v2{x1 * std::cos(p) - vz * std::sin(p), y1, x1 * std::sin(p) + vz * std::cos(p)};
  const auto o = srf::tfmath::rotate(srf::tfmath::conjugate(link5_camera.rotation), v2);
  return {std::atan2(o.x, o.z) - std::atan(ray[0]), std::atan2(o.y, o.z) - std::atan(ray[1]), std::sqrt(vx * vx + vy * vy + vz * vz)};
}

std::array<double, 4> visual_servo_step(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj,
                                        const std::array<double, 2>& ray, double standoff, double pitch_rad, double footprint_z, double gain, double max_step) {
  // 남은 오차 r = [3·가로 각, 3·세로 각, 0.2·tanh((거리 − standoff) / 0.1) (가까이선 2/m, 멀면 0.2 로 눕는다), 0.2·(손목 숙임 − pitch), 바닥 벌점] → 감쇠 최소제곱 한 걸음 (Δq = −(JᵀJ + λI)⁻¹ Jᵀ r) 의 gain 만큼.
  //   + 에 두기가 먼저 (각에 무게 3): 팔이 닿지 않는 먼 물체 (0.8 m) 는 거리를 덜 맞추고 내려다보며 화면에 둔다 — 실기 2026-12-10 aim_joints 는 거리를 맞추려 카메라를 수평 (-1°) 으로 들어 물체가 화면 밖이었다.
  //   FK (arm_camera_tcp) 를 틱마다 ~30 번 — Pi 에서도 1 ms 안 (예전 aim_joints 격자 탐색은 Pi 에서 3 s 로 미션 스레드를 막았다)
  const auto& c0 = link5_camera.translation;
  const auto residual = [&](const std::array<double, 4>& x) {
    const auto e = servo_error(x, link5_camera, obj, ray, footprint_z);
    const auto [cam, tcp] = arm_camera_tcp(x, srf::msgs::Point{c0.x, c0.y, c0.z}, footprint_z);
    return std::array<double, 6>{3.0 * e[0], 3.0 * e[1], 0.2 * std::tanh((e[2] - standoff) / 0.1), 0.2 * (x[1] + x[2] + x[3] - pitch_rad),
                                 10.0 * std::max(0.0, footprint_z + 0.05 - cam.z), 10.0 * std::max(0.0, footprint_z + 0.03 - tcp.z)};
  };
  const auto r = residual(q);
  std::array<std::array<double, 4>, 6> J{};
  constexpr double h = 1e-4;
  for (std::size_t j = 0; j < 4; ++j) {
    auto x = q;
    x[j] += h;
    const auto rj = residual(x);
    for (std::size_t i = 0; i < 6; ++i) J[i][j] = (rj[i] - r[i]) / h;
  }
  // (JᵀJ + λI) Δ = −Jᵀ r — 4x4 가우스 소거. 한계에 닿아 더 밀려는 관절은 빼고 다시 푼다 (자르기만 하면 남은 관절이 엉뚱한 곳에 섰다).
  //   λ 0.05: joint2 · 3 · 4 가 화면 세로에 거의 같이 들어 (나쁜 조건) λ 가 작으면 서로 크게 엇갈린 걸음을 냈다
  std::array<bool, 4> free{true, true, true, true};
  std::array<double, 4> d{};
  for (int pass = 0; pass < 3; ++pass) {
    std::array<std::array<double, 5>, 4> A{};
    for (std::size_t a = 0; a < 4; ++a) {
      for (std::size_t b = 0; b < 4; ++b)
        for (std::size_t i = 0; i < 6 && free[a] && free[b]; ++i) A[a][b] += J[i][a] * J[i][b];
      A[a][a] += 0.05;
      for (std::size_t i = 0; i < 6 && free[a]; ++i) A[a][4] -= J[i][a] * r[i];
    }
    for (std::size_t k = 0; k < 4; ++k) {
      std::size_t pivot = k;
      for (std::size_t i = k + 1; i < 4; ++i)
        if (std::abs(A[i][k]) > std::abs(A[pivot][k])) pivot = i;
      std::swap(A[k], A[pivot]);
      for (std::size_t i = 0; i < 4; ++i) {
        if (i == k) continue;
        const double f = A[i][k] / A[k][k];
        for (std::size_t b = k; b < 5; ++b) A[i][b] -= f * A[k][b];
      }
    }
    for (std::size_t k = 0; k < 4; ++k) d[k] = A[k][4] / A[k][k];
    bool hit = false;
    for (std::size_t k = 0; k < 4; ++k)
      if (free[k] && ((q[k] <= kArmLower[k] + 1e-6 && d[k] < 0.0) || (q[k] >= kArmUpper[k] - 1e-6 && d[k] > 0.0))) free[k] = false, hit = true;
    if (!hit) break;
  }
  // 걸음은 gain 만큼, 가장 큰 관절이 max_step 을 넘으면 다 같이 줄인다 (방향은 그대로)
  double biggest = 0.0;
  for (const double v : d) biggest = std::max(biggest, std::abs(gain * v));
  const double scale = biggest > max_step ? max_step / biggest : 1.0;
  auto next = q;
  for (std::size_t k = 0; k < 4; ++k) next[k] = std::clamp(q[k] + gain * d[k] * scale, kArmLower[k], kArmUpper[k]);  // 팔 관절 한계 (mission_policy.hpp — arm_servo 도 이 안으로 자른다)
  return next;
}

bool MissionManager::track_begin(Tracker& tr, std::string& error) {
  try {
    tr.link5_camera = tf_buffer_.lookup_transform("link5", "camera_color_optical_frame").transform;
  } catch (const std::exception& e) {
    return error = std::string("카메라 TF (link5 → camera_color_optical_frame) 없음: ") + e.what(), false;
  }
  try {
    tr.footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  // 노란 + = 손끝 (end_effector_link) 이 화면에 비친 자리 + 조준 offset. 손끝 · 카메라는 link5 에 같이 붙어 늘 같은 자리 —
  //   검출기의 seen.gripper 는 영상 시각이 아닌 지금 TF 로 투영해 팔이 도는 동안 화면 밖까지 튀었다 (시뮬 2026-12-10: + 가 (-1024, 1007) · (2633, 1051))
  try {
    const auto tip = tf_buffer_.lookup_transform("link5", "end_effector_link").transform.translation;
    const auto& c = tr.link5_camera.translation;
    const auto o = srf::tfmath::rotate(srf::tfmath::conjugate(tr.link5_camera.rotation), srf::msgs::Vector3{tip.x - c.x, tip.y - c.y, tip.z - c.z});
    const double tanh = std::tan(camera_.color_hfov_deg * kPi / 360.0);
    const double aspect = color_.width > 0 ? static_cast<double>(color_.height) / color_.width : 9.0 / 16.0;
    tr.cross = {500.0 + 500.0 * o.x / o.z / tanh + aim_offset_px_[0], 500.0 + 500.0 * o.y / o.z / (tanh * aspect) + aim_offset_px_[1]};
  } catch (const std::exception& e) {
    return error = std::string("손끝 TF (link5 → end_effector_link) 없음: ") + e.what(), false;
  }
  logger().info("MissionManager: [트래킹] 노란 + = 화면 (%.0f, %.0f) (손끝 + offset %.0f, %.0f)", tr.cross[0], tr.cross[1], aim_offset_px_[0], aim_offset_px_[1]);
  tr.q = pose("cruise");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joints_) tr.q = {(*joints_)[0], (*joints_)[1], (*joints_)[2], (*joints_)[3]};  // 지금 자세에서 — 튀지 않게
    tr.seq = seen_seq_;
  }
  if (!tr.wanted.empty() && tr.wanted.find_first_not_of("0123456789") == std::string::npos) tr.want_id = std::stoll(tr.wanted);
  if (tr.hint) {  // 처음 볼 자리 (map) — 보기 전에는 여기를 겨눈다
    try {
      const auto odom_from_map = srf::tfmath::compose(tf_buffer_.lookup_transform("odom", "base_link").transform,
                                                      srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform));
      tr.odom = srf::tfmath::apply(odom_from_map, *tr.hint);
      tr.has = true;
    } catch (const std::exception&) {
    }
  }
  tr.started = tr.seen_at = std::chrono::steady_clock::now();
  return true;
}

void MissionManager::track_end(Tracker& tr) {
  if (tr.track_id >= 0) publish<srf::msgs::String>("object_detector/lock", srf::msgs::String{""});
}

double MissionManager::track_lost_s(const Tracker& tr) const {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - (tr.confirmed ? tr.seen_at : tr.started)).count();
}

std::optional<srf::msgs::Point> MissionManager::track_where(const Tracker& tr) {
  if (!tr.has) return std::nullopt;
  try {
    return srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("odom", "base_link").transform), tr.odom);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::array<double, 2> MissionManager::track_ray(const std::array<double, 2>& px) const {
  const double tanh = std::tan(camera_.color_hfov_deg * kPi / 360.0);
  const double aspect = color_.width > 0 ? static_cast<double>(color_.height) / color_.width : 9.0 / 16.0;
  return {(px[0] - 500.0) / 500.0 * tanh, (px[1] - 500.0) / 500.0 * tanh * aspect};
}

void MissionManager::track_see(Tracker& tr) {
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  const auto now = std::chrono::steady_clock::now();
  const auto& tp = pol_.track;
  tr.fresh.reset();
  std::vector<SeenObject> view;
  double stamp = 0.0;
  bool frame = false;
  std::optional<std::array<double, 4>> actual;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (joints_) actual = std::array<double, 4>{(*joints_)[0], (*joints_)[1], (*joints_)[2], (*joints_)[3]};
    if (seen_seq_ != tr.seq) {
      tr.seq = seen_seq_;
      view = seen_view_;
      stamp = seen_stamp_;
      frame = true;
    }
  }
  // 관절 속도 (시험 숫자): 실제 관절이 틱 사이 가장 빨리 돈 것
  if (actual && tr.actual) {
    const double dt = std::chrono::duration<double>(now - tr.actual_at).count();
    tr.speed = 0.0;
    for (std::size_t k = 0; k < 4 && dt > 1e-3; ++k) tr.speed = std::max(tr.speed, std::abs((*actual)[k] - (*tr.actual)[k]) / dt);
    tr.max_speed = std::max(tr.max_speed, tr.speed);
  }
  if (actual) tr.actual = actual, tr.actual_at = now;
  if (frame) {
    srf::msgs::Transform odom_from_base;  // 찍은 때 — 검출 3D (base_link) 는 그때 몸 기준이다
    bool tf_ok = true;
    try {
      try {
        odom_from_base = tf_buffer_.lookup_transform("odom", "base_link", stamp).transform;
      } catch (const std::exception&) {
        odom_from_base = tf_buffer_.lookup_transform("odom", "base_link").transform;
      }
    } catch (const std::exception&) {
      tf_ok = false;
    }
    const auto item = [&](const SeenObject& o) { return o.has_base && o.category != "obstacle" && o.category != "bin"; };
    const auto map_of = [&](const SeenObject& o) -> std::optional<srf::msgs::Point> {
      try {  // 마커 · hint 는 map 이다
        return srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, o.base);
      } catch (const std::exception&) {
        return std::nullopt;
      }
    };
    const SeenObject* best = nullptr;
    double best_d = 1e9;
    if (tf_ok) {
      const auto base_then = tr.has ? std::optional(srf::tfmath::apply(srf::tfmath::inverse(odom_from_base), tr.odom)) : std::nullopt;
      std::optional<srf::msgs::Point> marker;  // 대상이 마커 이름이면 그 자리 (map)
      std::string marker_kind;
      if (!tr.wanted.empty() && tr.want_id < 0) {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& k : markers_.markers)
          if (k.name == tr.wanted) {
            marker = k.pose.position;
            for (const auto& kv : k.properties)
              if (kv.key == "category") marker_kind = kv.value;
          }
      }
      for (const auto& o : view) {
        if (!item(o)) continue;
        if (tr.want_id >= 0 && o.track_id >= 0 && o.track_id != tr.want_id) continue;  // 다른 트랙으로 갈아타지 않는다 (lock on)
        double d = 1e9;
        if (tr.track_id >= 0 && o.track_id == tr.track_id) {
          d = 0.0;  // 같은 트랙
        } else if (tr.confirmed && base_then) {
          const double m = std::hypot(o.base.x - base_then->x, o.base.y - base_then->y, o.base.z - base_then->z);
          if (m < tp.match_m) d = m;  // 기억한 자리 둘레 (트랙 id 가 바뀌었거나 없다)
        } else if (tr.want_id >= 0) {
          if (o.track_id == tr.want_id) d = 0.0;
        } else if (marker) {
          const auto at = map_of(o);
          if (at && (marker_kind.empty() || marker_kind == o.category) && std::hypot(at->x - marker->x, at->y - marker->y) < tp.match_m) d = std::hypot(at->x - marker->x, at->y - marker->y);
        } else if (tr.hint) {
          const auto at = map_of(o);
          if (at && (tr.category.empty() || o.category == tr.category) && std::hypot(at->x - tr.hint->x, at->y - tr.hint->y) < tr.hint_m) d = std::hypot(at->x - tr.hint->x, at->y - tr.hint->y);
        } else if (tr.category.empty() || o.category == tr.category) {
          const double px = std::hypot(o.cx - tr.cross[0], o.cy - tr.cross[1]);
          if (px < tp.acquire_px) d = px;  // 처음: + 에 가장 가까운 것
        }
        if (d < best_d) best = &o, best_d = d;
      }
    }
    if (best) {
      const auto at = srf::tfmath::apply(odom_from_base, best->base);
      srf::msgs::Transform odom_now = odom_from_base;
      try {
        odom_now = tf_buffer_.lookup_transform("odom", "base_link").transform;
      } catch (const std::exception&) {
      }
      // 서 있다: 물체가 기억한 자리 2 cm 안 · 몸이 영상 찍은 뒤 1 cm · 0.02 rad 안 (bias 를 고쳐도 된다)
      tr.still = tr.confirmed && std::hypot(at.x - tr.odom.x, at.y - tr.odom.y) < 0.02 &&
                 std::hypot(odom_now.translation.x - odom_from_base.translation.x, odom_now.translation.y - odom_from_base.translation.y) < 0.01 &&
                 std::abs(std::remainder(srf::tfmath::yaw_of(odom_now.rotation) - srf::tfmath::yaw_of(odom_from_base.rotation), 2.0 * kPi)) < 0.02;
      if (!tr.confirmed || (best->track_id >= 0 && best->track_id == tr.track_id && std::hypot(at.x - tr.odom.x, at.y - tr.odom.y) > tp.match_m)) {
        tr.odom = at;  // 처음 · 같은 트랙이 멀리 옮겨졌다 — 바로 그 자리
      } else {
        const double kAlpha = tp.smooth;  // 깊이가 튄 장 하나로 팔이 튀지 않게 누른다 (track.smooth)
        tr.odom = {tr.odom.x + kAlpha * (at.x - tr.odom.x), tr.odom.y + kAlpha * (at.y - tr.odom.y), tr.odom.z + kAlpha * (at.z - tr.odom.z)};
      }
      if (!tr.confirmed)
        logger().info("MissionManager: [트래킹] %s (트랙 %lld) 를 잡았다 — 화면 (%.0f, %.0f) · + 에서 %.0f px · 3D (%.3f, %.3f, %.3f)", best->category.c_str(),
                      static_cast<long long>(best->track_id), best->cx, best->cy, std::hypot(best->cx - tr.cross[0], best->cy - tr.cross[1]), best->base.x, best->base.y, best->base.z);
      if (best->track_id >= 0 && best->track_id != tr.track_id) publish<srf::msgs::String>("object_detector/lock", srf::msgs::String{std::to_string(best->track_id)});  // viz LOCK
      if (best->track_id >= 0) tr.track_id = best->track_id;
      tr.has = tr.confirmed = true;
      tr.category_seen = best->category;
      tr.seen_at = now;
      tr.fresh = *best;
      tr.last_px = {best->cx, best->cy};
      tr.fresh_yaw = srf::tfmath::yaw_of(odom_from_base.rotation);
      if (tr.lost_now) logger().info("MissionManager: [트래킹] %s 를 다시 봤다", best->category.c_str());
      tr.lost_now = false;
      ++tr.hits;
      if (std::hypot(best->cx - tr.cross[0], best->cy - tr.cross[1]) < kCrossPx) ++tr.in_cross;
    }
    if (tr.confirmed) ++tr.frames;
  }
  const double lost_s = track_lost_s(tr);
  if (tr.confirmed && lost_s > tp.hold_s && !tr.lost_now) {
    ++tr.lost, tr.lost_now = true;
    logger().info("MissionManager: [트래킹] %.1f 초 동안 %s 를 못 봤다 — 기억한 자리 (TF) 를 계속 겨눈다", lost_s, tr.category_seen.c_str());
  }
  if (tr.confirmed && tr.wanted.empty() && !tr.hint && lost_s > 2.0 * tp.hold_s) {  // 고른 대상이 없으면: 놓고 + 둘레에서 다시 고른다
    logger().info("MissionManager: [트래킹] %s 를 놓았다 — 주행 자세로 돌아가 다시 고른다", tr.category_seen.c_str());
    track_end(tr);
    tr.has = tr.confirmed = false, tr.track_id = -1;
  }
}

bool MissionManager::track_tick(Tracker& tr) {
  track_see(tr);
  if (tr.joint1_only) {  // 주행 자세 (joint2~4) 그대로 joint1 만 — 주행 트래킹과 같은 흔들림 줄이기 (drive_track 정책)
    const auto& cruise = pose("cruise");
    const auto& dp = pol_.drive_track;
    const double pan = pol_.head.pan_limit_rad;
    const auto where = track_where(tr);
    // 팔 평면을 물체 쪽으로 (joint1 축 → 물체 방향). 화면 + 에 맞추던 것 (joint1_aim) 은 실기 (2026-12-10) 몸 정면 물체 (y 0.01) 에도
    //   joint1 15~17° 를 냈다 — 카메라가 그리퍼 옆에 붙어 가까운 손끝 + 와 먼 물체가 시차로 어긋난다. 집을 때 쓰는 방향 (arm_to) 과 같게
    const double want = where ? std::clamp(std::atan2(where->y, where->x + kArmYawX), -pan, pan) : tr.aim1;
    const auto [next, aim] = joint1_follow(tr.q[0], tr.aim1, want, dp.deadband_deg * kPi / 180.0, dp.smooth, dp.max_joint_speed * 0.05);  // 틱 50 ms
    tr.aim1 = aim;
    tr.q = {next, cruise[1], cruise[2], cruise[3]};
    if (++tr.ticks % 20 == 0)  // 1 s 마다: joint1 이 물체를 얼마나 따라가나 (실기 분석용)
      logger().info("MissionManager: [joint1] 낸 %.1f° · 목표 %.1f° · 물체 %s (몸 앞 %.2f, %.2f) · 못 본 지 %.1f s", next * 180.0 / kPi, want * 180.0 / kPi,
                    where ? "있음" : "없음", where ? where->x : 0.0, where ? where->y : 0.0, track_lost_s(tr));
    srf::msgs::JointState command;
    command.name = {"joint1", "joint2", "joint3", "joint4"};
    command.position = {tr.q[0], tr.q[1], tr.q[2], tr.q[3]};
    publish<srf::msgs::JointState>("arm_servo/joint_target", command, srf::QOS_COMMAND);
    return tr.has;
  }
  const auto& tp = pol_.track;
  // 관절 한 걸음: 물체 (지금 base_link) 를 + 시선 위 standoff 에. 없으면 주행 자세 쪽으로
  const auto prev = tr.q;
  if (const auto where = track_where(tr)) {
    const double tanh = std::tan(camera_.color_hfov_deg * kPi / 360.0);
    const double aspect = color_.width > 0 ? static_cast<double>(color_.height) / color_.width : 9.0 / 16.0;
    // 겨눌 화면 자리 = + − bias. bias: 본 상자 가운데가 3D (깊이 덩어리 가운데) 를 투영한 자리와 다른 만큼 (선 캔은 상자 가운데가 ~120 px 위) —
    //   팔이 맞춰 선 동안 본 장마다 10 % 씩 따라간다 (화면 오차 비례 보정, ±250 px)
    const auto px_of = [&](double ax, double ay) { return std::array<double, 2>{500.0 + 500.0 * std::tan(ax) / tanh, 500.0 + 500.0 * std::tan(ay) / (tanh * aspect)}; };
    const std::array<double, 2> aim_px{tr.cross[0] - tr.bias[0], tr.cross[1] - tr.bias[1]};
    const auto ray = track_ray(aim_px);
    //   팔 · 몸 · 물체가 서 있을 때만 (움직이는 동안은 늦게 온 상자가 뒤처져 bias 가 ±200 px 흔들렸다)
    if (tr.fresh && tr.still && tr.speed < 0.05 && std::abs(tr.error[0]) < 0.05 && std::abs(tr.error[1]) < 0.05) {
      const auto model = px_of(tr.error[0] + std::atan(ray[0]), tr.error[1] + std::atan(ray[1]));  // 3D 가 지금 비칠 자리
      for (std::size_t k = 0; k < 2; ++k) tr.bias[k] = std::clamp(tr.bias[k] + 0.1 * ((tr.fresh->cx - model[0]) * (k == 0) + (tr.fresh->cy - model[1]) * (k == 1) - tr.bias[k]), -250.0, 250.0);
    }
    tr.q = visual_servo_step(tr.q, tr.link5_camera, *where, ray, tr.standoff, tp.pitch_deg * kPi / 180.0, tr.footprint_z, tp.servo_gain, tp.max_joint_speed * 0.05);  // 틱 50 ms
    tr.error = servo_error(tr.q, tr.link5_camera, *where, ray, tr.footprint_z);
    if (++tr.ticks % 20 == 0)
      logger().info("MissionManager: [트래킹] 물체 (%.3f, %.3f, %.3f) · 팔 %.2f %.2f %.2f %.2f · + 에서 %.3f, %.3f rad · 카메라 %.2f m · 마지막 본 화면 (%.0f, %.0f) + (%.0f, %.0f) bias (%.0f, %.0f)", where->x, where->y,
                    where->z, tr.q[0], tr.q[1], tr.q[2], tr.q[3], tr.error[0], tr.error[1], tr.error[2], tr.last_px[0], tr.last_px[1], tr.cross[0], tr.cross[1], tr.bias[0], tr.bias[1]);
  } else {
    const auto& home = pose("cruise");
    for (std::size_t k = 0; k < 4; ++k) tr.q[k] += std::clamp(home[k] - tr.q[k], -tp.max_joint_speed * 0.05, tp.max_joint_speed * 0.05);
  }
  for (std::size_t k = 0; k < 4; ++k)
    if (std::abs(tr.q[k] - prev[k]) > kJumpStep && (tr.q[k] - prev[k]) * tr.step[k] < 0.0) {
      ++tr.jumps;
      break;
    }
  for (std::size_t k = 0; k < 4; ++k) tr.step[k] = tr.q[k] - prev[k];
  srf::msgs::JointState command;
  command.name = {"joint1", "joint2", "joint3", "joint4"};  // 그리퍼는 arm_servo 가 마지막 명령값을 지킨다
  command.position = {tr.q[0], tr.q[1], tr.q[2], tr.q[3]};
  publish<srf::msgs::JointState>("arm_servo/joint_target", command, srf::QOS_COMMAND);  // arm_servo → joint_state_mux (40)
  return tr.has;
}

srf::Json MissionManager::track_stats(const Tracker& tr) {
  const auto r3 = [](double v) { return std::round(v * 1000.0) / 1000.0; };
  srf::Json r = srf::Json::object();
  r["target"] = tr.wanted;
  r["track"] = tr.track_id;
  r["category"] = tr.category_seen;
  r["seeing"] = tr.confirmed && track_lost_s(tr) < 0.5;
  if (const auto at = track_where(tr)) {
    auto b = srf::Json::array();
    for (const double v : {at->x, at->y, at->z}) b.push(r3(v));
    r["base"] = b;
  }
  r["frames"] = static_cast<std::int64_t>(tr.frames);    // 잡은 뒤 온 검출 영상
  r["seen"] = static_cast<std::int64_t>(tr.hits);        // 그중 대상을 본 장
  r["in_cross"] = static_cast<std::int64_t>(tr.in_cross);  // 그중 + 에서 250 px 안
  r["in_cross_ratio"] = tr.frames > 0 ? r3(static_cast<double>(tr.in_cross) / tr.frames) : 0.0;
  r["in_cross_of_seen"] = tr.hits > 0 ? r3(static_cast<double>(tr.in_cross) / tr.hits) : 0.0;
  r["lost"] = static_cast<std::int64_t>(tr.lost);        // hold_s 넘게 못 본 횟수
  r["jumps"] = static_cast<std::int64_t>(tr.jumps);      // 낸 관절이 틱에 0.02 rad 넘게 앞 틱과 거꾸로 간 횟수 (출렁임)
  r["max_joint_speed"] = r3(tr.max_speed);                // 실제 관절 최대 속도 (rad/s)
  return r;
}

MissionManager::SkillEnd MissionManager::skill_track(Handle& handle, int generation, const std::string& target, srf::Json& result) {
  publish_status("running", "track", target.empty() ? "매니퓰레이터 오브젝트 tracking" : "매니퓰레이터 오브젝트 tracking: " + target);
  set_phase("트래킹");
  set_watch(true);  // 검출기를 켠다 — 안 켜면 영상 검출이 오지 않는다
  struct Watch {
    MissionManager& self;
    ~Watch() { self.set_watch(false); }
  } watch{*this};
  std::string error;
  if (!arm_pose(handle, generation, {}, "cruise", error)) return {alive(handle, generation) ? "failed" : "stopped", "보는 자세로 못 간다: " + error};
  Tracker tr;
  tr.wanted = target;
  tr.standoff = pol_.track.standoff_m;
  if (!track_begin(tr, error)) return {"failed", error};
  for (int tick = 0; alive(handle, generation); ++tick) {
    track_tick(tr);
    if (tick % 10) continue;
    skills_.result("track", track_stats(tr));
    skills_.detail("track", !tr.confirmed ? (target.empty() ? "+ 둘레에서 고르는 중" : target + " 를 찾는 중")
                                          : tr.category_seen + (track_lost_s(tr) < 0.5 ? " 를 + 에 두고 쫓는다" : " 를 기억한 자리로 쫓는다 (안 보임)"));
  }
  track_end(tr);
  const auto stats = track_stats(tr);
  for (const auto& [k, v] : stats.as_object()) result[k] = v;
  return {"stopped", "트래킹: 중지"};
}

}  // namespace srf_recycling_ws
