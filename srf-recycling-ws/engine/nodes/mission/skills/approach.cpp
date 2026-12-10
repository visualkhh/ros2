// 다가가기 스킬 (끝이 있는 것, 팔 · 바퀴 · 카메라): {"skill":"approach", "target": 트랙 id · 마커 이름 · "" (+ 에 가장 가까운 것), "standoff_m": 몸 정면 거리 (기본 lockon.pick_x_m)}
//   팔은 주행 자세 그대로 joint1 만 물체 쪽 (Tracker joint1_only — 주행 트래킹과 같은 흔들림 줄이기) 으로 붙든 채 바퀴로 다가가 물체가 몸 정면 standoff 에 오면 선다.
//   누운 것은 긴 축을 가로질러 쥐게 (손목 회전이 없어 몸 방향이 쥐는 방향) 긴 축이 몸 앞 방향과 pick.realign_off_rad 안이 되게 선다
//   (조교 시험: 긴 축이 몸 방사 방향과 60~90° 면 0 %). 많이 어긋나면 긴 축 끝으로 cell 경로 (Nav2) 로 돌아가 다시 붙는다.
//   approach_to 는 집기 (pick) 의 접근 — 예전 lock_on (마커 자리를 보고 고개 tilt 표 · 화면 차이를 쌓아 붙기) 을 바꾼 것
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kLookahead = 0.12;  // 누운 것: 긴 축 선 위 이만큼 앞 점을 보고 몬다 (선 따라가기)
constexpr double kRestageRad = 0.79;  // 누운 것: 긴 축이 몸 앞과 45° 넘게 어긋나면 선 따라가기로는 못 맞춘다 → 긴 축 끝으로 다시
}  // namespace

bool MissionManager::approach_to(Handle& handle, int generation, const Target& t, srf::msgs::Point& where, std::string& error, bool align, double* lie_axis,
                                 std::int64_t track_id) {
  set_phase("lockon 접근", t.name);
  lock_far_.reset();
  if (lie_axis) *lie_axis = std::numeric_limits<double>::quiet_NaN();
  const auto& lp = pol_.lockon;
  using Clock = std::chrono::steady_clock;
  const auto secs = [](double s) { return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(s)); };
  // 서는 거리: VLA 로 집을 때는 학습 데모가 시작한 거리 (pick.vla.start_m), 다가가기 스킬은 standoff_m
  const double stand_x = lock_stand_x_ > 0.0 ? lock_stand_x_ : lp.pick_x_m;
  publish_status("running", "recycle", t.name + " lock on — 손목 카메라 + 에 붙들고 다가간다");
  {  // 팔은 주행 자세로 두고 joint1 만 쓴다 (사용자 2026-12-10: "lockon 되면 매니퓰레이터 막 움직이면서 그러지")
    std::string why;
    if (!arm_pose(handle, generation, {}, "cruise", why)) return error = "주행 자세로 못 간다: " + why, false;
  }
  holding_base_ = true;
  Tracker tr;
  tr.joint1_only = true;
  struct Release {
    MissionManager& self;
    Tracker& tr;
    ~Release() {
      self.base(0.0);
      self.holding_base_ = false;
      self.track_end(tr);
    }
  } release{*this, tr};
  tr.category = t.category;
  tr.hint = seen_at_ ? *seen_at_ : t.map;  // 가는 길에 눈으로 쟀으면 그 자리
  seen_at_.reset();
  if (track_id >= 0) tr.wanted = std::to_string(track_id);
  tr.standoff = pol_.track.standoff_m;
  if (!track_begin(tr, error)) return false;
  tr.aim1 = tr.q[0];
  // 마커로 고른 것만 "마커가 지워졌으면 거기 없다" 를 본다 — 다가가기 스킬이 화면에서 고른 것 (트랙) 은 마커가 아직 없을 수 있다
  const bool has_marker = refresh(t, lp.marker_refresh_m).has_value();
  std::map<std::string, int> near_votes;  // 집는 자리 near_vote_m 안에서 눈으로 본 종류
  auto deadline = Clock::now() + secs(lp.deadline_s);
  const auto started = Clock::now();
  auto last_tick = started, best_at = started, marker_checked = started;
  double best_err = 1e9;
  bool unstuck = false, blocked_close = false, shown = false;
  srf::msgs::Vector3 moved_at{1e9, 1e9, 0.0};
  double axis_c = 0.0, axis_s = 0.0;  // 누운 긴 축 (odom) 관측 — 두 배 각 평균 (π 주기)
  int axis_n = 0;
  const auto lost_marker = [&](const srf::msgs::Point& at) {  // 마커가 지워졌다 (거기 없다) — 1 초에 한 번 본다
    if (!has_marker || Clock::now() - marker_checked < std::chrono::seconds(1)) return false;
    marker_checked = Clock::now();
    Target gone = t;
    gone.map = at;
    return !refresh(gone, lp.marker_refresh_m).has_value();
  };
  for (;;) {
    if (!alive(handle, generation)) return error = "중지", false;
    const auto now_wall = Clock::now();
    if (now_wall > deadline) return error = "lock on: " + std::to_string(static_cast<int>(lp.deadline_s)) + " 초 안에 집는 자리에 못 붙었다", false;
    track_tick(tr);
    const auto dt = now_wall - last_tick;
    last_tick = now_wall;
    srf::msgs::Transform map_from_base, odom_from_base;
    const auto w = track_where(tr);
    try {
      map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
      odom_from_base = tf_buffer_.lookup_transform("odom", "base_link").transform;
    } catch (const std::exception&) {
      base(0.0);
      continue;
    }
    if (!w) {
      base(0.0);
      continue;
    }
    where = *w;
    const auto map_at = srf::tfmath::apply(map_from_base, where);
    const double lost = track_lost_s(tr);
    const double bearing = std::atan2(where.y, where.x), gap = where.x - stand_x;
    double vx = 0.0, wz = 0.0;
    if (!tr.confirmed) {
      // 눈으로 아직 못 봤다: 마커 자리를 겨누고 본다 — 0.6 m 넘으면 그쪽으로 가며, 옆 · 뒤면 몸을 돌린다
      if (lost >= lp.lost_marker_check_s && lost_marker(map_at)) return error = "lock on: " + t.name + " 를 한 번도 못 봤다 — 서서 오래 봐도 없어 마커가 지워졌다", false;
      if (lost >= lp.lost_give_up_s) return error = "lock on: " + t.name + " 를 한 번도 못 봤다", false;
      if (std::abs(bearing) > lp.turn_only_bearing_rad) wz = std::clamp(lp.turn_gain * bearing, -lp.max_wz, lp.max_wz);
      else if (std::hypot(where.x, where.y) > 0.6) vx = std::clamp(lp.approach_gain * gap, 0.0, lp.max_vx), wz = std::clamp(lp.turn_gain * bearing, -lp.max_wz, lp.max_wz);
      else deadline += dt;  // 서서 보는 동안은 시간을 쓰지 않는다
    } else {
      if (const auto& o = tr.fresh) {
        if (!shown) {
          shown = true;
          logger().info("MissionManager: [lock] %s 눈으로 봤다 (트랙 %lld) → lock", t.name.c_str(), static_cast<long long>(tr.track_id));
          show_target(map_at, t.name);
        }
        if (std::hypot(o->base.x - stand_x, o->base.y) < lp.near_vote_m) ++near_votes[o->category];
        if (o->elongation >= pol_.pick.lying_elongation && !std::isnan(o->axis_yaw) && 2.0 * o->base.z < pol_.pick.lying_height_m) {
          const double a = o->axis_yaw + tr.fresh_yaw;
          axis_c += std::cos(2.0 * a), axis_s += std::sin(2.0 * a), ++axis_n;
        }
        // 멀면 (lock 을 쥔 채) 그 물체 앞까지 cell 경로로 — 부른 쪽이 approach 를 부르고 다시
        if (std::hypot(where.x, where.y) > pol_.approach.standoff_m + pol_.approach.close_margin_m) {
          lock_far_ = map_at;
          return error = "lock on: " + t.name + " 가 멀다 (" + std::to_string(std::hypot(where.x, where.y)).substr(0, 4) + " m) → cell 경로로", false;
        }
        if (wall_between(map_at)) {  // 사이에 지도 벽 — 그대로 붙으면 팔을 벽으로 뻗는다
          lock_far_ = map_at;
          return error = "lock on: " + t.name + " 와 몸 사이에 지도 벽 → cell 경로로", false;
        }
      }
      // 놓쳤다: 팔은 기억한 자리 (TF 예측) 를 계속 겨눈다. 오래 못 보면 · 마커가 지워졌으면 그만
      if (lost >= lp.lost_marker_check_s && lost_marker(map_at)) return error = "lock on: " + t.name + " 를 놓쳤다 — 서서 오래 봐도 없어 마커가 지워졌다", false;
      if (lost >= lp.lost_give_up_s) return error = "lock on: " + t.name + " lock 풀림 (" + std::to_string(lost).substr(0, 3) + " s 동안 못 봤다)", false;
      if (lost >= lp.lost_stare_s && pol_.pick.vla.enabled && lp.vla_handoff_m > 0.0 && std::hypot(where.x, where.y) < lp.vla_handoff_m) {
        logger().warn("MissionManager: [lock] %s 가까이 (%.2f, %.2f) 에서 안 보인다 → VLA 집기로 넘긴다", t.name.c_str(), where.x, where.y);
        if (eyed_category_.empty()) eyed_category_ = t.category;
        sim_sleep(lp.release_wait_s);
        return true;
      }
      // 누운 것: 긴 축 (odom) 이 몸 앞과 어긋난 각 phi (base_link 에서 본 긴 축, ±90°)
      double phi = std::numeric_limits<double>::quiet_NaN();
      if (axis_n >= 3) {
        const double axis = 0.5 * std::atan2(axis_s, axis_c);
        phi = std::remainder(axis - srf::tfmath::yaw_of(odom_from_base.rotation), kPi);
        if (lie_axis) *lie_axis = phi + srf::tfmath::yaw_of(map_from_base.rotation);
      }
      const bool lying = align && !std::isnan(phi);
      if (lying && (std::abs(phi) > kRestageRad || (std::abs(phi) > pol_.pick.realign_off_rad && gap < 0.05))) {
        lock_far_ = map_at;
        return error = "누운 " + t.name + " 긴 축이 몸 앞과 " + std::to_string(static_cast<int>(std::abs(phi) * 180.0 / kPi)) + "° → 긴 축 끝으로 다시", false;
      }
      // 섰다: 눈으로 본 지 0.5 s 안 · 몸 정면 stand_x (누운 것은 긴 축도 맞게)
      const bool aligned = !lying || std::abs(phi) <= pol_.pick.realign_off_rad;
      if (lost < 0.5 && aligned && std::abs(where.y) < lp.arrive_y_m && (std::abs(gap) < lp.arrive_gap_m || (blocked_close && gap < lp.blocked_gap_m))) {
        logger().info("MissionManager: %s lock on → 몸 앞 (%.3f, %.3f) 에 섰다 (몸 앞 끝에서 %.3f m)%s · 팔 %.2f,%.2f,%.2f,%.2f", t.name.c_str(), where.x, where.y, where.x - 0.069,
                      lying ? (" · 긴 축 " + std::to_string(static_cast<int>(phi * 180.0 / kPi)) + "°").c_str() : "", tr.q[0], tr.q[1], tr.q[2], tr.q[3]);
        std::string seen_c = t.category;
        for (const auto& [c, n] : near_votes)
          if (n > near_votes[seen_c]) seen_c = c;
        // 한 장으로는 마커 종류를 뒤집지 않는다. 다시 붙으면 (끌어오기 뒤) 앞에서 본 종류를 표가 모자란 새 판정으로 덮지 않는다 (seed 37 J)
        if (near_votes[seen_c] >= lp.vote_min) eyed_category_ = seen_c;
        else if (eyed_category_.empty()) eyed_category_ = t.category;
        if (eyed_category_ != t.category)
          logger().warn("MissionManager: [lock] %s 가까이서 눈으로 보니 %s 다 (%d 장 vs %s %d 장)", t.name.c_str(), eyed_category_.c_str(), near_votes[eyed_category_], t.category.c_str(), near_votes[t.category]);
        base(0.0);
        sim_sleep(lp.release_wait_s);  // arm_servo 입력이 mux 에서 풀리게 — 다음 팔 동작은 MoveIt
        return true;
      }
      if (lost >= lp.lost_stare_s) {
        // 서서 본다 (팔은 기억한 자리를 겨눈다). 그리퍼 바로 밑에 가린 것은 천천히 물러나 다시 화면에 넣는다
        if (lost >= lp.lost_backoff_s && gap < 0.10) vx = -lp.creep_vx;
        deadline += dt, best_at += dt;
      } else if (std::abs(bearing) > lp.turn_only_bearing_rad) {  // 옆 · 뒤: 몸을 그쪽으로 크게 돌린다
        wz = std::clamp(lp.turn_gain * bearing, -lp.max_wz, lp.max_wz);
        best_at += dt;
      } else {
        // 선 것: 물체 쪽으로. 누운 것: 긴 축 선 위 kLookahead 앞 점 쪽으로 (선 따라가기 — 몸 방향이 긴 축에 맞아 간다)
        double steer = bearing;
        if (lying) {
          const double ax = std::cos(phi), ay = std::sin(phi);
          const double s = std::min(-(where.x * ax + where.y * ay) + kLookahead, 0.0);  // 몸을 선에 내린 자리 + 앞
          steer = std::atan2(where.y + s * ay, where.x + s * ax);
        }
        if (std::abs(where.y) >= 0.015 || lying) wz = std::clamp(lp.turn_gain * steer, -lp.max_wz, lp.max_wz);
        if (std::abs(steer) < lp.drive_bearing_rad && std::abs(gap) >= lp.min_vx) vx = std::clamp(lp.approach_gain * gap, -0.04, lp.max_vx);
        if (vx != 0.0 && std::abs(vx) < lp.min_vx) vx = vx > 0.0 ? lp.min_vx : -lp.min_vx;
        // 멀리서 다가가는 동안은 시간을 쓰지 않는다 (전체 deadline_max_s 까지)
        if (lp.far_extend && gap > lp.far_gap_m && now_wall - started < secs(lp.deadline_max_s)) deadline += dt;
        // 막힘: 몸이 실제로 움직였으면 (map 2 cm) 막힌 것이 아니다. 3 s 동안 안 가까워지면 — 가까우면 여기서 집고, 아니면 한 번 물러나 다시
        if (std::hypot(map_from_base.translation.x - moved_at.x, map_from_base.translation.y - moved_at.y) > lp.stuck_move_m) moved_at = map_from_base.translation, best_at = now_wall;
        const double err = std::hypot(gap, where.y);
        if (err < best_err - 0.01 || err < 0.03) best_err = std::min(best_err, err), best_at = now_wall;
        if (now_wall - best_at > secs(lp.stuck_s)) {
          if (gap < lp.blocked_gap_m && std::abs(where.y) < lp.arrive_y_m) {
            logger().warn("MissionManager: [lock] %s 몸 앞 %.2f m 에서 더 못 간다 → 여기서 팔을 뻗어 집는다", t.name.c_str(), where.x);
            blocked_close = true;
          } else if (unstuck) {
            return error = "lock on: 몸이 막혀 못 붙는다 (3 s 동안 안 가까워졌다)", false;
          } else {
            logger().warn("MissionManager: [lock] %s 3 s 동안 안 가까워졌다 (몸이 막혔다) → 10 cm 물러나 다시", t.name.c_str());
            unstuck = true;
            base(0.0);
            back_out(handle, generation, lp.stuck_backoff_m);
            best_err = 1e9, best_at = Clock::now();
            continue;
          }
        }
      }
    }
    // 옆 · 뒤가 붙었다 — 돌면 몸 모서리가 닿는다: 옆이면 물러나고 뒤면 앞으로 (seed 24). 이미 다가가는 중이면 돌지만 말고 그대로 (seed 26 F)
    if (double a = 0.0; wz != 0.0 && turn_room(&a) < lp.turn_room_m) {
      wz = 0.0;
      if (vx <= 0.0) vx = std::abs(a) > kPi / 2.0 ? lp.creep_vx : -lp.creep_vx;
    }
    base(vx, wz);
  }
}

bool MissionManager::skill_target(Handle& handle, int generation, const std::string& target, Target& t, std::int64_t& id, std::string& error) {
  t = Target{};
  id = -1;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& m : markers_.markers)
      if (!target.empty() && m.name == target) {
        t = Target{m.name, "", m.pose.position, srf::tfmath::yaw_of(m.pose.orientation), m.scale};
        for (const auto& kv : m.properties)
          if (kv.key == "category") t.category = kv.value;
      }
  }
  if (t.name.empty()) {
    if (!target.empty() && target.find_first_not_of("0123456789") != std::string::npos) return error = "대상 마커가 없다: " + target, false;
    if (!target.empty()) id = std::stoll(target);
    for (int k = 0; k < 60 && t.name.empty() && alive(handle, generation); ++k) {  // 트랙 id 가 붙은 것을 3 s 까지 기다리고, 끝내 없으면 트랙 없는 것도
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      std::lock_guard<std::mutex> lock(mutex_);
      const std::array<double, 2> cross{seen_gripper_ ? (*seen_gripper_)[0] + aim_offset_px_[0] : 500.0, seen_gripper_ ? (*seen_gripper_)[1] + aim_offset_px_[1] : 500.0};
      const SeenObject* best = nullptr;
      for (const auto& o : seen_view_) {
        if (!o.has_base || o.category == "obstacle" || o.category == "bin" || (id >= 0 && o.track_id != id) || (o.track_id < 0 && k < 59)) continue;
        if (!best || std::hypot(o.cx - cross[0], o.cy - cross[1]) < std::hypot(best->cx - cross[0], best->cy - cross[1])) best = &o;
      }
      if (!best) continue;
      try {
        t = Target{"트랙 " + std::to_string(best->track_id), best->category, srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, best->base), 0.0, {}};
        id = best->track_id;
      } catch (const std::exception&) {
      }
    }
  }
  if (t.name.empty()) return error = "물체가 화면에 없다" + (target.empty() ? std::string() : " (" + target + ")"), false;
  return true;
}

MissionManager::SkillEnd MissionManager::skill_approach(Handle& handle, int generation, const srf::Json& args, srf::Json& result) {
  const std::string target = args["target"].is_number() ? std::to_string(args["target"].as_int()) : args["target"].as_string();
  const double standoff = args["standoff_m"].as_double(pol_.lockon.pick_x_m);
  publish_status("running", "approach", "다가가기" + (target.empty() ? std::string() : ": " + target));
  set_phase("다가가기", target);
  set_watch(true);
  struct Leave {
    MissionManager& self;
    ~Leave() {
      self.set_watch(false);
      self.lock_stand_x_ = 0.0;
      self.show_target(std::nullopt);
    }
  } leave{*this};
  const double t0 = now();
  result["target"] = target;
  Target t;
  std::int64_t id = -1;
  std::string error;
  if (!skill_target(handle, generation, target, t, id, error)) return {alive(handle, generation) ? "failed" : "stopped", error};
  result["category"] = t.category;
  lock_stand_x_ = standoff;
  srf::msgs::Point where;
  double axis = std::numeric_limits<double>::quiet_NaN();
  int staged = 0;
  bool ok = false, axis_staged = false;  // 긴 축 끝에 섰으면 그 축을 믿는다 — 축 끝에서 보면 깊이 덩어리가 짧아 긴 축이 45° 씩 틀려 (시뮬) 설 자리를 되풀이했다
  double ignored = 0.0;
  for (int hop = 0; hop < 4 && alive(handle, generation); ++hop) {
    error.clear();
    ok = approach_to(handle, generation, t, where, error, !axis_staged, axis_staged ? &ignored : &axis, id);
    if (ok || !alive(handle, generation) || !lock_far_) break;
    // 멀다 · 벽 너머 · 누운 긴 축이 많이 어긋났다 → 설 자리로 cell 경로 (Nav2). 누운 것은 긴 축 두 끝 중 가까운 쪽
    t.map = *lock_far_;
    srf::msgs::Pose2D robot;
    try {
      const auto tf = tf_buffer_.lookup_transform("map", "base_link").transform;
      robot = {tf.translation.x, tf.translation.y, srf::tfmath::yaw_of(tf.rotation)};
    } catch (const std::exception& e) {
      error = std::string("로봇 위치가 없다: ") + e.what();
      break;
    }
    const double d = pol_.approach.standoff_m;
    double h = std::atan2(t.map.y - robot.y, t.map.x - robot.x);
    if (!std::isnan(axis)) {
      const auto off = [&](double a) { return std::hypot(t.map.x - d * std::cos(a) - robot.x, t.map.y - d * std::sin(a) - robot.y); };
      h = off(axis) <= off(axis + kPi) ? axis : axis + kPi;
      axis_staged = true;
    }
    logger().info("MissionManager: [다가가기] %s → 설 자리 (%.2f m, %.0f°) 로 cell 경로: %s", t.name.c_str(), d, h * 180.0 / kPi, error.c_str());
    ++staged;
    error.clear();
    if (drive(handle, generation, {{t.map.x - d * std::cos(h), t.map.y - d * std::sin(h), h}}, false, error, &t.map) != Drive::Arrived) {
      if (error.empty()) error = "설 자리로 못 갔다";
      break;
    }
    // 셀 이동은 끝 방향을 맞추지 않고 선다 (시뮬: 설 자리에서 긴 축과 45° 넘게 어긋나 네 번 되풀이) — 제자리에서 h 로 돈다
    try {
      const double yaw = srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
      if (!std::isnan(axis)) (void)turn(handle, generation, std::remainder(h - yaw, 2.0 * kPi), 0.6);
    } catch (const std::exception&) {
    }
  }
  const auto r3 = [](double v) { return std::round(v * 1000.0) / 1000.0; };
  result["track"] = id;
  result["staged"] = static_cast<std::int64_t>(staged);
  result["standoff_m"] = standoff;
  result["took_s"] = std::round((now() - t0) * 10.0) / 10.0;
  if (!ok) return {alive(handle, generation) ? "failed" : "stopped", error};
  // 결과: 물체 자리 (몸 기준) · 섬 거리 차이 · 각 오차 (누운 것은 긴 축 ↔ 몸 앞, 선 것은 물체 방위)
  result["x"] = r3(where.x), result["y"] = r3(where.y), result["gap_m"] = r3(where.x - standoff);
  const bool lying = !std::isnan(axis);
  result["lying"] = lying;
  double yaw_err = std::atan2(where.y, where.x);
  try {
    if (lying) yaw_err = std::remainder(axis - srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation), kPi);
  } catch (const std::exception&) {
  }
  result["yaw_err_deg"] = std::round(yaw_err * 1800.0 / kPi) / 10.0;
  return {"done", t.name + " 앞 " + std::to_string(where.x).substr(0, 5) + " m 에 섰다" + (lying ? " (누움 — 긴 축 " + std::to_string(static_cast<int>(std::abs(yaw_err) * 180.0 / kPi)) + "°)" : "")};
}

}  // namespace srf_recycling_ws
