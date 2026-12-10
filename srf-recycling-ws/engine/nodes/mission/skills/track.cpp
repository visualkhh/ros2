// 트래킹 스킬 (계속 도는 것, 팔 · 그리퍼 · 카메라): 그리퍼 사이 (+) 에 가장 가까운 물체를 매니퓰레이터로 따라간다 — 중지할 때까지
#include <algorithm>
#include <chrono>
#include <cmath>
#include <deque>
#include <thread>

#include "nodes/mission/mission_manager.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

MissionManager::SkillEnd MissionManager::skill_track(Handle& handle, int generation, const std::string& target) {
  publish_status("running", "track", target.empty() ? "매니퓰레이터 오브젝트 tracking" : "매니퓰레이터 오브젝트 tracking: " + target);
  set_phase("트래킹");
  set_watch(true);  // 검출기를 켠다 — 안 켜면 영상 검출이 오지 않는다
  track(handle, generation, target);
  set_watch(false);
  return {"stopped", "트래킹: 중지"};
}

void MissionManager::track(Handle& handle, int generation, const std::string& wanted) {
  // 1단계 트래킹 (사용자 2026-12-09, 방식 A — 3D 로 조준): 몸은 그대로.
  //   처음에는 화면에서 노란 + (그리퍼 사이) 에 가장 가까운 상자 (깊이로 3D 가 잡힌 것) 를 고른다. 그 뒤로는 화면이 아니라 3D 자리 (base_link) 로 같은 물체를 찾는다.
  //   팔은 MoveIt 으로 한 번에 "그리퍼 축이 물체를 지나는 자세" (물체에서 standoff_m 떨어져 pitch_deg 로 내려다봄) 로 가고,
  //   서 있는 hold_s 동안 본 3D 자리 평균이 move_m 넘게 달라졌을 때만 다시 간다.
  //   (화면 차이로 joint 를 끄는 방식은 영상이 늦어 출렁였고, 팔을 내밀면 상자가 커져 다시 내미는 고리가 돌았다)
  const auto& tp = pol_.track;  // 수치는 정책 파일 track: (명령마다 다시 읽는다)
  // joint1 은 한계 (±2.82, 뒤 ±18° 는 못 간다) 안에서
  constexpr double j1_min = -2.82, j1_max = 2.82;
  std::string error;
  if (!arm_pose(handle, generation, {}, "cruise", error)) {
    if (alive(handle, generation)) logger().warn("MissionManager: [트래킹] 보는 자세로 못 간다: %s", error.c_str());
    return;
  }
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  // 카메라 · 손끝 · 물체가 한 줄이 되게 (물체가 노란 + 에 비친다) 팔을 보낸다 — 카메라 자리는 link5 에서 TF 로 (고정)
  srf::msgs::Point cam{0.0, 0.0, 0.0};
  try {
    const auto v = tf_buffer_.lookup_transform("link5", "camera_color_optical_frame").transform.translation;
    cam = {v.x, v.y, v.z};
  } catch (const std::exception& e) {
    logger().warn("MissionManager: [트래킹] 카메라 TF (link5 → camera_color_optical_frame) 없음: %s", e.what());
    return;
  }
  // track.standoff_m 은 카메라 (손목 D435) → 물체 거리. aim_joints 는 손끝 거리를 받으니 카메라 → 손끝 (link5 에 고정, ~0.1 m) 만큼 뺀다
  //   (손끝을 0.12 m 까지 들이대면 카메라가 0.2 m 안 — 물체가 화면 밖 · depth 최소거리 안으로 빠져 2 초 뒤 놓쳤다, 실기 2026-12-10)
  //   카메라 광축을 물체에 (camera_first): 카메라가 그리퍼보다 30° 숙여 달려, 0.3 m 에서 그리퍼 축을 맞추면 물체가 화면 위 끝에 잘려 3D 가 틀렸다 (시뮬 seed 42)
  const auto ct = arm_camera_tcp(pose("cruise"), cam, footprint_z);
  const double tip_standoff = std::max(0.05, tp.standoff_m - std::hypot(ct[1].x - ct[0].x, ct[1].y - ct[0].y, ct[1].z - ct[0].z));
  // at 을 바라보는 팔 자세 (없으면 로그)
  const auto solve = [&](const srf::msgs::Point& at) -> std::optional<std::array<double, 4>> {
    const auto t0 = std::chrono::steady_clock::now();
    const auto q = aim_joints(at, cam, footprint_z, tip_standoff, tp.pitch_deg, j1_min, j1_max, true);
    if (!q) {
      logger().warn("MissionManager: [트래킹] (%.2f, %.2f, %.2f) 를 바라보는 팔 자세가 없다 (joint1 %.2f ~ %.2f 밖 — 몸을 돌려야 한다 · 화면 밖 · 너무 가깝다)", at.x, at.y,
                    at.z, j1_min, j1_max);
      return std::nullopt;
    }
    const auto [eye, tcp] = arm_camera_tcp(*q, cam, footprint_z);
    logger().info("MissionManager: [트래킹] 그리퍼가 물체를 바라본다: 팔 (%.2f, %.2f, %.2f, %.2f) 손끝 (%.3f, %.3f, %.3f) · 물체까지 손끝 %.2f m · 카메라 %.2f m · 내려다봄 %.0f° (계산 %.0f ms)",
                  (*q)[0], (*q)[1], (*q)[2], (*q)[3], tcp.x, tcp.y, tcp.z, std::hypot(at.x - tcp.x, at.y - tcp.y, at.z - tcp.z),
                  std::hypot(at.x - eye.x, at.y - eye.y, at.z - eye.z), ((*q)[1] + (*q)[2] + (*q)[3]) * 180.0 / kPi,
                  std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    return q;
  };
  const auto aim = [&](const srf::msgs::Point& at) {
    const auto q = solve(at);
    if (!q) return false;
    srf::msgs::moveit::MoveGroupGoal goal;
    goal.joint_goal = {(*q)[0], (*q)[1], (*q)[2], (*q)[3]};
    goal.grip = pol_.pick.grip_open;
    goal.speed = tp.speed;
    goal.cartesian = false;
    if (!arm(handle, generation, goal, error)) {
      if (alive(handle, generation)) logger().warn("MissionManager: [트래킹] 팔이 못 간다: %s", error.c_str());
      return false;
    }
    return true;
  };
  std::optional<srf::msgs::Point> target, aimed;  // 쫓는 물체 3D 자리 (base_link) · 마지막으로 팔을 보낸 자리
  std::string category;
  std::int64_t track_id = -1;  // 쫓는 트랙 (object_detector/tracks) — 있으면 자리 · 놓침을 트랙으로 (servo)
  // 트랙의 상태 · 자리 (base_link, 지금 TF 로 예측). 목록에 없으면 nullopt (아직 안 올라왔거나 지워졌다)
  const auto track_spot = [&](std::int64_t id) -> std::optional<std::pair<std::string, srf::msgs::Point>> {
    srf::Json tracks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracks = tracks_;
    }
    for (const auto& t : tracks.as_array()) {
      const auto& at = t["at"].as_array();
      if (t["id"].as_int(-2) != id || at.size() < 3) continue;
      try {
        const auto b = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform),
                                          srf::msgs::Point{at[0].as_double(), at[1].as_double(), at[2].as_double()});
        return std::make_pair(t["state"].as_string(), b);
      } catch (const std::exception&) {
        return std::nullopt;
      }
    }
    return std::nullopt;
  };
  // 스킬 결과 (계속 갱신): 쫓는 물체 · 3D 자리 · 팔을 겨눴나
  // 대상 (입력 target): 트랙 id (숫자 — object_detector/seen 의 track.id) 또는 물체 마커 이름. 주면 그것만 따라간다 (다른 것으로 갈아타지 않는다 = lock on)
  std::int64_t want_id = -1;
  if (!wanted.empty() && wanted.find_first_not_of("0123456789") == std::string::npos) want_id = std::stoll(wanted);
  // 마커 이름 대상: 그 마커 자리 (base_link) 에서 match_m 안 같은 종류 — mutex_ 를 쥐지 않고 부른다
  const auto is_wanted = [&](const SeenObject& o) {
    if (want_id >= 0) return o.track_id == want_id;
    try {
      std::optional<srf::msgs::MapMarker> m;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto& k : markers_.markers)
          if (k.name == wanted) m = k;
      }
      if (!m) return false;
      const auto at = srf::tfmath::apply(srf::tfmath::inverse(tf_buffer_.lookup_transform("map", "base_link").transform), m->pose.position);
      std::string kind;
      for (const auto& kv : m->properties)
        if (kv.key == "category") kind = kv.value;
      return (kind.empty() || kind == o.category) && std::hypot(o.base.x - at.x, o.base.y - at.y) < tp.match_m;
    } catch (const std::exception&) {
      return false;
    }
  };
  // 스킬 결과 (계속 갱신): 대상 · 보고 있나 · 지금 3D 자리 · 팔을 겨눴나
  const auto report = [&](bool aimed_now, bool seeing = true) {
    srf::Json r = srf::Json::object();
    r["target"] = wanted;
    r["seeing"] = seeing && target.has_value();
    r["category"] = category;
    if (target) {
      auto at = srf::Json::array();
      for (const double v : {target->x, target->y, target->z}) at.push(std::round(v * 1000.0) / 1000.0);
      r["base"] = at;
    }
    r["aimed"] = aimed_now;
    r["track"] = track_id;  // 쫓는 트랙 id (-1 = 트랙 없음)
    skills_.result("track", r);
    skills_.detail("track", !target ? (wanted.empty() ? "+ 둘레에서 고르는 중" : wanted + " 를 찾는 중") : category + " 를 쫓는다" + (aimed_now ? " (팔을 겨눴다)" : ""));
  };
  report(false, false);
  bool warned = false;
  // 처음 (또는 놓친 뒤): 화면에서 + 에 가장 가까운 상자 중 3D 가 잡힌 것 (acquire_px 안)
  const auto acquire = [&](const std::vector<SeenObject>& view, const std::array<double, 2>& cross) {
    const SeenObject* best = nullptr;
    double best_d = wanted.empty() ? tp.acquire_px : 1e9;  // 대상을 주면 화면 어디든 그것만
    for (const auto& o : view) {
      const double d = std::hypot(o.cx - cross[0], o.cy - cross[1]);
      if (o.has_base && o.category != "obstacle" && o.category != "bin" && d < best_d && (wanted.empty() || is_wanted(o))) best = &o, best_d = d;
    }
    if (!best) return false;
    target = best->base, category = best->category, aimed.reset(), track_id = best->track_id;
    report(false);
    logger().info("MissionManager: [트래킹] %s 를 잡았다 — 화면 (%.0f, %.0f) · + 에서 %.0f px · 3D (%.3f, %.3f, %.3f)", category.c_str(), best->cx, best->cy, best_d,
                  target->x, target->y, target->z);
    return true;
  };
  // 같은 물체: 3D 로 쫓던 자리에서 match_m 안이거나, 화면에서 + 에서 near_px 안 (겨눈 뒤에는 + 에 있어야 한다 — 먼 캔은 깊이가 시점마다 10 cm 넘게 달랐다).
  //   그중 + 에 가장 가까운 것
  const auto match = [&](const std::vector<SeenObject>& view, const std::array<double, 2>& cross) {
    const SeenObject* best = nullptr;
    double best_d = 1e9;
    for (const auto& o : view) {
      if (!o.has_base || o.category == "obstacle" || o.category == "bin") continue;
      if (want_id >= 0 && o.track_id >= 0 && o.track_id != want_id) continue;  // 다른 트랙으로 갈아타지 않는다
      const double px = std::hypot(o.cx - cross[0], o.cy - cross[1]);
      const bool same = std::hypot(o.base.x - target->x, o.base.y - target->y) < tp.match_m || (want_id >= 0 && o.track_id == want_id) ||
                        (wanted.empty() && px < tp.near_px);  // 화면 + 둘레로 잇기는 대상이 없을 때만
      if (same && px < best_d) best = &o, best_d = px;
    }
    return best;
  };
  // 가운데값 (깊이가 튄 장은 버린다)
  const auto median = [](const std::vector<srf::msgs::Point>& samples) {
    const auto mid = [&](auto get) {
      std::vector<double> v;
      for (const auto& s : samples) v.push_back(get(s));
      std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
      return v[v.size() / 2];
    };
    return srf::msgs::Point{mid([](const srf::msgs::Point& s) { return s.x; }), mid([](const srf::msgs::Point& s) { return s.y; }),
                            mid([](const srf::msgs::Point& s) { return s.z; })};
  };
  // 가운데값 둘레 (match_m) 에 든 장 수 — 2 장 넘게 맞아야 겨눈다
  const auto supported = [&](const std::vector<srf::msgs::Point>& samples, const srf::msgs::Point& at) {
    return std::count_if(samples.begin(), samples.end(), [&](const srf::msgs::Point& s) { return std::hypot(s.x - at.x, s.y - at.y, s.z - at.z) < tp.match_m; });
  };
  const auto cross_of = [&](const std::array<double, 2>& gripper) { return std::array<double, 2>{gripper[0] + aim_offset_px_[0], gripper[1] + aim_offset_px_[1]}; };
  if (tp.servo) {
    // track.servo: MoveIt 으로 서고 가기 대신 arm_servo 로 따라간다 — 팔이 움직이는 동안의 영상도 쓴다 (3D 는 base_link 라).
    //   새 영상마다 대상 트랙 (object_detector/tracks) 의 자리 (본 자리 평균 · TF 로 지금 base_link) 가 마지막으로 겨눈 자리에서 move_m 넘게 바뀌면 다시 겨눈다.
    //   트랙이 확정되기 전 (후보) 에는 겨누지 않고, 트랙이 지워지면 놓친 것 — 검출이 깜빡여도 (유지) 놓지 않는다.
    //   트랙이 없는 물체 (마커로 안 올린 것) 만 예전처럼 최근 window_s 의 3D 가운데값 · hold_s 동안 못 보면 놓기.
    //   목표 관절은 20 Hz 로 늘 낸다 (input_timeout 전에) — 놓쳐도 마지막 자세를 지킨다. 그만두면 안 내고, arm_servo 가 서고 놓는다 (mux 가 MoveIt 으로)
    using Clock = std::chrono::steady_clock;
    std::array<double, 4> q = pose("cruise");
    std::deque<std::pair<Clock::time_point, srf::msgs::Point>> window;
    auto last_seen = Clock::now(), acquired_at = Clock::now();
    bool listed = false;  // 대상 트랙이 목록에 한 번 올라왔다 (그 뒤 없어지면 지워진 것)
    int seq;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      seq = seen_seq_;
    }
    while (alive(handle, generation)) {
      srf::msgs::JointState command;
      command.name = {"joint1", "joint2", "joint3", "joint4"};  // 그리퍼는 arm_servo 가 마지막 명령값을 지킨다
      command.position = {q[0], q[1], q[2], q[3]};
      publish<srf::msgs::JointState>("arm_servo/joint_target", command, srf::QOS_COMMAND);  // arm_servo → joint_state_mux (40)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      const auto now = Clock::now();
      std::optional<std::pair<std::string, srf::msgs::Point>> spot;
      if (target && track_id >= 0) {
        spot = track_spot(track_id);
        listed = listed || spot.has_value();
      }
      // 트랙이 지워졌다 (보여야 할 자리에서 빈 바닥 · 오래 못 봄) · 처음 hold_s 안에 목록에 안 올라왔다 → 놓쳤다
      const bool lost = track_id >= 0 ? !spot && (listed || now - acquired_at > std::chrono::duration<double>(tp.hold_s))
                                      : now - last_seen > std::chrono::duration<double>(tp.hold_s);
      if (target && lost) {
        // 마지막 자리 둘레 (match) 에서 hold_s 동안 못 봤다 → 다른 물체로 바로 튀지 않고 주행 자세로 돌아가 + 둘레에서 다시 고른다
        if (track_id >= 0) logger().info("MissionManager: [트래킹] %s 트랙 %lld 가 지워졌다 (그 자리에 없다) — 놓고 주행 자세로 돌아가 다시 고른다", category.c_str(), static_cast<long long>(track_id));
        else logger().info("MissionManager: [트래킹] %.1f 초 동안 %s 를 못 봤다 — 놓고 주행 자세로 돌아가 다시 고른다", tp.hold_s, category.c_str());
        report(false, false);
        skills_.detail("track", category + " 를 놓쳤다 → 주행 자세로 돌아가 다시 고른다");
        target.reset(), aimed.reset(), window.clear(), track_id = -1, listed = false;
        q = pose("cruise");
      }
      std::vector<SeenObject> view;
      std::optional<std::array<double, 2>> gripper;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (seen_seq_ == seq) continue;
        seq = seen_seq_;
        view = seen_view_;
        gripper = seen_gripper_;
      }
      if (!gripper) {
        if (!warned) logger().warn("MissionManager: [트래킹] 검출기가 그리퍼 화면 자리를 안 준다 — 기다린다");
        warned = true;
        continue;
      }
      if (!target) {
        if (!acquire(view, cross_of(*gripper))) continue;
        window.clear(), acquired_at = last_seen = now, listed = false;
        continue;  // 트랙이 목록에 오르면 (다음 장) 겨눈다
      }
      std::size_t used = 0;
      if (track_id >= 0) {
        if (!spot || spot->first == "tentative") continue;  // 확정 전에는 겨누지 않는다 — 헛 검출 한 장으로 팔이 튀지 않게
        target = spot->second;
      } else {
        const auto* best = match(view, cross_of(*gripper));
        if (!best) continue;
        window.emplace_back(now, best->base);
        last_seen = now;
        while (now - window.front().first > std::chrono::duration<double>(tp.window_s)) window.pop_front();
        std::vector<srf::msgs::Point> samples;
        for (const auto& w : window) samples.push_back(w.second);
        const auto mid = median(samples);
        if (supported(samples, mid) < 2) continue;  // 한 장만 (또는 서로 다른 두 장) 보고 겨누지 않는다 — 깊이가 튄 장 하나로 팔이 튀었다 (실기 2026-12-10)
        target = mid, used = samples.size();
      }
      if (aimed && std::hypot(target->x - aimed->x, target->y - aimed->y, target->z - aimed->z) < tp.move_m) continue;
      logger().info("MissionManager: [트래킹] %s 3D (%.3f, %.3f, %.3f) (%s) → 팔을 겨눈다 (servo)", category.c_str(), target->x, target->y, target->z,
                    track_id >= 0 ? ("트랙 " + std::to_string(track_id) + " " + spot->first).c_str() : (std::to_string(used) + " 장").c_str());
      const auto next = solve(*target);
      if (next) q = *next;
      aimed = target;  // 못 겨눠도 — move_m 넘게 바뀔 때까지 다시 풀지 않는다 (aim_joints 가 무겁다)
      report(next.has_value());
    }
    return;
  }
  while (alive(handle, generation)) {
    // 서 있는 hold_s 동안 본 것만 모은다 (팔이 움직이던 때 영상은 버린다 — 검출이 늦게 온다)
    int seq;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      seq = seen_seq_;
    }
    std::vector<srf::msgs::Point> samples;
    std::optional<std::array<double, 2>> gripper;
    std::vector<SeenObject> view;
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(tp.hold_s);
    while (alive(handle, generation) && std::chrono::steady_clock::now() < until) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      std::lock_guard<std::mutex> lock(mutex_);
      if (seen_seq_ == seq) continue;
      seq = seen_seq_;
      view = seen_view_;
      gripper = seen_gripper_;
      if (!target || !gripper) continue;
      if (const auto* best = match(view, cross_of(*gripper))) samples.push_back(best->base);
    }
    if (!alive(handle, generation)) break;
    if (!target) {
      if (!gripper) {
        if (!warned) logger().warn("MissionManager: [트래킹] 검출기가 그리퍼 화면 자리를 안 준다 — 기다린다");
        warned = true;
        continue;
      }
      (void)acquire(view, cross_of(*gripper));
      continue;  // 고른 뒤 hold_s 동안 표본을 모아 겨눈다
    } else if (samples.empty()) {
      logger().info("MissionManager: [트래킹] %.1f 초 동안 %s 를 못 봤다 — 놓고 주행 자세로 돌아가 다시 고른다", tp.hold_s, category.c_str());
      report(false, false);
      skills_.detail("track", category + " 를 놓쳤다 → 주행 자세로 돌아가 다시 고른다");
      target.reset(), aimed.reset();
      if (!arm_pose(handle, generation, {}, "cruise", error) && alive(handle, generation)) logger().warn("MissionManager: [트래킹] 주행 자세로 못 간다: %s", error.c_str());
      continue;
    } else if (supported(samples, median(samples)) < 2) {
      continue;  // 한 장만 (또는 서로 다른 두 장) 보고 겨누지 않는다
    } else {
      target = median(samples);
    }
    if (aimed && std::hypot(target->x - aimed->x, target->y - aimed->y, target->z - aimed->z) < tp.move_m) continue;  // 그대로 — 안 움직인다
    logger().info("MissionManager: [트래킹] %s 3D (%.3f, %.3f, %.3f) (%zu 장) → 팔을 겨눈다", category.c_str(), target->x, target->y, target->z, samples.size());
    if (aim(*target)) aimed = target, report(true);
  }
}

}  // namespace srf_recycling_ws
