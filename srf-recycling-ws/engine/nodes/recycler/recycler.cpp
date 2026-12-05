#include "recycler.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <thread>
#include <utility>

#include "recycle_codec.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/http.hpp"

namespace srf_recycling_ws {

using recycler::Detection;
using srf::msgs::Vector3;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// ---- 팔 (OpenMANIPULATOR-X, rad) ----
// 서치·운반 자세: 팔을 높이 들고 손목 카메라로 앞 바닥을 본다 ("높은 고도에서"). joint1 = 좌우 (+왼쪽), joint4 = 숙임 (+아래)
constexpr std::array<double, 4> kSearchPose{0.0, -1.0, 0.3, 0.7};
constexpr std::array<double, 3> kSearchPans{0.0, 0.6, -0.6};  // 한 자리에서 고개를 좌우로
constexpr double kPanLimit = 1.4;
constexpr double kTiltMin = -1.0, kTiltMax = 2.0;  // joint4 (공식 범위 -1.79~2.04 안쪽)
constexpr double kGripOpen = 0.019;   // 그리퍼 최대 열림 (m)
constexpr double kGripClosed = 0.0;   // 닫기 (물체가 있으면 거기서 멈춘다)
constexpr double kArmYawX = 0.08;     // joint1 축이 base_link 뒤 0.08 m (도구 방향 yaw = atan2(y, x + 0.08))

// ---- 거리 (base_link, m) ----
constexpr double kPickX = 0.20;       // 물체 중심이 이 거리 안이면 팔이 바닥까지 닿는다 (멈춰 집는다. 0.25 m 바닥은 joint3 한계 밖)
constexpr double kGraspMaxX = 0.23;  // 바닥 물체를 잡을 수 있는 가장 먼 손끝 거리 (joint3 한계)
constexpr double kPickMinX = 0.12;    // 너무 가까우면 팔이 몸에 걸린다 → 물러난다
constexpr double kPickMaxY = 0.10;    // 옆으로 이보다 벗어나면 몸을 돌려 맞춘다
constexpr double kCloseRange = 0.55;  // 이 안부터는 충돌 감시를 끈 입력(cmd_vel_recycle)으로 아주 느리게
constexpr double kBinStop = 0.20;     // 회수통 앞면이 이 거리면 멈춰 넣는다
constexpr double kItemRadius = 0.033; // 깊이 앞면 → 중심
constexpr double kFloorZ = -0.010;
constexpr double kSkipRadius = 0.12;  // 넘긴 물체와 같은 자리로 보는 거리
constexpr double kBinRadius = 0.30;   // 회수통 자리 (그 안의 물체는 대상이 아니다)

constexpr double kFrontStop = 0.24;    // 충돌 감시를 끈 바로 앞 접근에서도, 로봇이 지나갈 폭 안의 라이다 점이 이보다 가까우면 전진하지 않는다 (몸 앞 끝 ~0.14 m + 10 cm)
constexpr double kCorridor = 0.16;
constexpr double kArmMargin = 0.06;    // 라이다 점이 팔 링크 선분에서 이 안이면 자기 팔이다     // 로봇이 지나갈 폭의 절반 (몸 반폭 0.14 + 2 cm)
constexpr double kNavRange = 0.75;     // 이보다 멀면 Nav2 로 물체 앞까지 (벽을 돌아간다)
constexpr double kNavStandoff = 0.45;  // Nav2 로 설 자리: 물체에서 이만큼 앞
constexpr double kServoGain = 0.5;     // 추종: 한 영상에 화면 중앙까지의 몇 할을 맞추나
constexpr double kTurnGain = 1.2;      // 추종: 고개 각(rad) → 몸 회전 속도(rad/s)
constexpr double kServoTimeout = 60.0; // 추종 접근 시간 상한 (s)
constexpr int kServoLost = 8;          // 이만큼 연달아 못 보면 놓쳤다

constexpr int kMaxTaps = 6;           // 정렬: 쳐서 돌리기 최대 횟수
constexpr int kMaxAttempts = 3;       // 한 물체를 다시 집어 보는 횟수

std::string fixed(double v, int digits = 2) {
  char buffer[32];
  std::snprintf(buffer, sizeof(buffer), "%.*f", digits, v);
  return buffer;
}

std::string xyz(const Vector3& p) { return "(" + fixed(p.x) + "," + fixed(p.y) + "," + fixed(p.z) + ")"; }

srf::Json box_json(const std::array<double, 4>& b) {
  srf::Json out = srf::Json::array();
  for (const double v : b) out.push(static_cast<std::int64_t>(std::lround(v)));
  return out;
}

srf::msgs::String result_json(bool ok, const std::string& category, int placed, const std::string& error) {
  srf::Json out = srf::Json::object();
  out["ok"] = ok;
  out["stage"] = ok ? "done" : "failed";  // srf 스케줄러가 성공 여부를 stage 로 본다
  out["category"] = category;
  out["placed"] = static_cast<std::int64_t>(placed);
  if (!error.empty()) out["error"] = error;
  return srf::msgs::String{out.dump()};
}

}  // namespace

Recycler::Recycler(srf::Context& context, Options options)
    : Node(context, "recycler"), options_(std::move(options)) {
  register_recycle_action_codec();  // viz-web 등 다른 프로세스가 recycle goal 을 보낸다
  move_ = std::make_unique<MoveClient>(context, srf::msgs::moveit::MOVE_ACTION);
  nav_ = std::make_unique<srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                            srf::msgs::nav2::NavigateToPoseResult>>(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION);
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = m;
    color_seen_ = true;
  });
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depth_ = m;
    depth_seen_ = true;
  });
  joint_subscription_ = subscribe<srf::msgs::JointState>("joint_states", [this](const srf::msgs::JointState& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    for (std::size_t i = 0; i < m.name.size() && i < m.position.size(); ++i) {
      const std::string& n = m.name[i];
      if (n.size() == 6 && n.rfind("joint", 0) == 0 && n[5] >= '1' && n[5] <= '4') {
        joints_[static_cast<std::size_t>(n[5] - '1')] = m.position[i];
        joints_seen_ = true;
      } else if (n == "gripper_left_joint") {
        gripper_ = m.position[i];
      }
    }
  });
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
    scan_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
  server_ = std::make_unique<Server>(
      context, "recycle", [this](srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) { return run(handle); },
      [this](const srf::msgs::String&) { return !running_.load(); });  // 한 번에 하나
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("recycle/stop", [this](const srf::msgs::TriggerRequest&) {
    if (!running_.load()) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    emergency_stop();
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  publish_status("idle");
  logger().info("Recycler: ready (action=recycle, service=recycle/stop, topic=recycle/status|seen, detect=%s)",
                options_.detect_url.c_str());
}

Recycler::~Recycler() {
  emergency_stop();
  server_.reset();
  shutdown();
}

void Recycler::emergency_stop() {
  stop_.store(true);
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    if (arm_goal_) {
      try {
        (void)arm_goal_->cancel();
      } catch (const std::exception&) {
      }
    }
  }
  stop_base();
}

bool Recycler::stopping() const {
  return stop_.load() || (handle_ != nullptr && handle_->is_cancel_requested());
}

// ---------------------------------------------------------------------------
// 미션
// ---------------------------------------------------------------------------

srf::msgs::String Recycler::run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) {
  const auto category = recycler::category_of_command(handle.goal().data);
  if (!category) {
    return result_json(false, "", 0, "할 수 있는 명령은 캔·종이·페트 분리수거뿐이다: \"" + handle.goal().data + "\"");
  }
  running_.store(true);
  stop_.store(false);
  handle_ = &handle;
  category_ = *category;
  goal_id_ = handle.goal_id();
  placed_ = 0;
  skipped_.clear();
  wrong_bins_.clear();
  publish_status("running");
  logger().info("Recycler: 시작 %s (%s)", category_.c_str(), goal_id_.c_str());

  std::string error;
  bool ok = true;
  int failures = 0;
  while (!stopping()) {
    Look view;
    set_phase("search", category_ + " 찾기");
    auto target = search(category_, view, error);
    if (!target) {
      if (stopping()) break;
      if (error.empty()) break;  // 더 찾을 것이 없다 → 끝
      ok = false;
      break;
    }
    Vector3 where;
    bool picked = false;
    for (int attempt = 1; attempt <= kMaxAttempts && !picked && !stopping(); ++attempt) {
      error.clear();
      if (attempt > 1) {  // 다시: 팔을 서치 자세로 → 그 물체를 다시 화면에서 찾는다 (실패한 자세에서는 물체가 화면 밖이다)
        if (!move_joints(kSearchPose, kGripOpen, error, 1.5) || !wait(0.3)) continue;
        auto seen = look(error);
        if (!seen) continue;
        view = std::move(*seen);
        const auto again = recycler::largest(view.seen.objects, category_);
        publish_seen(view, again);
        if (!again) {
          error = "다시 볼 때 물체가 안 보인다";
          break;
        }
        *target = *again;
      }
      if (!approach_item(*target, view, where, error) || !align_item(*target, view, where, error) ||
          !pick_item(*target, view, where, error)) {
        logger().info("Recycler: %d번째 시도 실패: %s", attempt, error.c_str());
        set_phase("retry", error);
        continue;
      }
      picked = verify_pick(where, error);
      if (!picked) set_phase("retry", error);
    }
    if (stopping()) break;
    if (!picked) {
      // 이 물체는 넘긴다 (다음 서치에서 빼고 다른 것부터)
      if (const auto odom = to_odom(where)) skipped_.push_back(*odom);
      if (++failures >= 3) {
        ok = false;
        error = "연달아 3개를 집지 못했다: " + error;
        break;
      }
      (void)move_joints(kSearchPose, kGripOpen, error);
      continue;
    }
    failures = 0;
    if (!deliver(error)) {
      ok = false;
      break;
    }
    ++placed_;
    set_phase("placed", std::to_string(placed_) + "개 넣음");
  }
  stop_base();
  const bool stopped = stopping();
  std::string tail_error;
  if (!stopped) (void)move_joints(kSearchPose, -1.0, tail_error);
  handle_ = nullptr;
  running_.store(false);
  if (stopped) {
    publish_status("stopped");
    return result_json(false, category_, placed_, "중지");
  }
  publish_status(ok ? "done" : "failed");
  logger().info("Recycler: %s — %d개 넣음%s", ok ? "끝" : "실패", placed_, ok ? "" : (" (" + error + ")").c_str());
  return result_json(ok, category_, placed_, ok ? std::string{} : error);
}

// 서치: 팔을 들고 고개를 좌우로, 몸을 60° 씩 돌려 한 바퀴. 없으면 조금 나아가 다시 (최대 3 자리).
std::optional<Detection> Recycler::search(const std::string& what, Look& view, std::string& error) {
  error.clear();
  const bool bin = what == "bin";
  const auto skip = [&](const Detection& d) {
    const auto& v = view.frame;
    // 깊이로 자리를 알 수 있으면: 넘긴 물체·회수통 안 (물체) / 틀린 회수통 (회수통) 은 뺀다
    const auto at = bin ? recycler::locate_point(v, d.bbox, 0.2) : recycler::locate_object(v, d.bbox, kItemRadius);
    if (!at) return false;
    const auto odom = to_odom(*at);
    if (!odom) return false;
    if (bin) return near_known(wrong_bins_, *odom, kBinRadius);
    return near_known(skipped_, *odom, kSkipRadius) || near_known(bins_, *odom, kBinRadius);
  };
  for (int spot = 0; spot < 3; ++spot) {
    for (int heading = 0; heading < 6; ++heading) {
      for (const double pan : kSearchPans) {
        Joints pose = kSearchPose;
        pose[0] = pan;
        if (!move_joints(pose, bin ? -1.0 : kGripOpen, error, 1.5)) return std::nullopt;
        if (!wait(0.3)) return std::nullopt;
        auto seen = look(error);
        if (!seen) return std::nullopt;
        view = std::move(*seen);
        for (const auto& b : view.seen.objects) {  // 본 회수통은 기억한다 (그 안의 물체는 대상이 아니다)
          if (b.category != "bin") continue;
          if (const auto at = recycler::locate_point(view.frame, b.bbox, 0.2)) {
            if (const auto odom = to_odom(*at); odom && !near_known(bins_, *odom, kBinRadius)) bins_.push_back(*odom);
          }
        }
        const auto found = bin ? recycler::pick_bin(view.seen.objects, category_, skip) : recycler::largest(view.seen.objects, what, skip);
        publish_seen(view, found);
        if (found) {
          set_phase(bin ? "bin_found" : "found", found->category + "/" + found->label + " bbox " + box_json(found->bbox).dump());
          return found;
        }
        if (stopping()) return std::nullopt;
      }
      if (!move_base(0.0, 60.0, false, error)) {
        // 벽·상자 옆이라 돌 수 없다 (충돌 감시가 막는다): 조금 물러나 반대로 돌아 본다. 그래도 안 되면 이 방향은 건너뛴다
        if (stopping()) return std::nullopt;
        set_phase(bin ? "bin_search" : "search", "회전이 막혔다 → 물러나 반대로");
        std::string ignore;
        (void)move_base(-0.15, 0.0, true, ignore);
        if (!move_base(0.0, -60.0, false, ignore) && stopping()) return std::nullopt;
        error.clear();
      }
    }
    set_phase(bin ? "bin_search" : "search", "여기서는 없다 → 앞으로 0.5 m");
    if (!move_base(0.5, 0.0, false, error)) {
      // 앞이 막혔다 → 돌아서 다른 쪽으로 (실패로 보지 않는다)
      error.clear();
      if (!move_base(0.0, 120.0, false, error)) return std::nullopt;
    }
  }
  if (bin) error = "회수통을 찾지 못했다";
  return std::nullopt;  // 물체: error 비움 = 더 없다
}

// lock on: 팔 고개(joint1·joint4)로 bbox 를 화면 중앙에. 같은 종류 중 직전 자리에 가장 가까운 것을 이어 본다.
bool Recycler::lock_on(const std::string& what, Detection& target, Look& view, std::string& error) {
  int lost = 0;
  for (int i = 0; i < 25; ++i) {
    if (stopping()) return false;
    if (recycler::centered(target, 0.12)) return true;
    const auto aim = recycler::aim_correction(target, options_.camera.color_hfov_deg,
                                              options_.camera.color_hfov_deg * 0.75, 0.8);
    Joints pose = joints();
    pose[0] = std::clamp(pose[0] + aim.pan, -kPanLimit, kPanLimit);
    pose[3] = std::clamp(pose[3] + aim.tilt, kTiltMin, kTiltMax);
    if (!move_joints(pose, -1.0, error, 1.5)) return false;
    if (!wait(0.2)) return false;
    auto seen = look(error);
    if (!seen) return false;
    view = std::move(*seen);
    const auto next = recycler::nearest(view.seen.objects, what, target.cx(), target.cy());
    publish_seen(view, next);
    if (!next) {
      if (++lost >= 3) {
        error = "lock on: " + what + " 을(를) 놓쳤다";
        return false;
      }
      continue;
    }
    lost = 0;
    target = *next;
  }
  return recycler::centered(target, 0.2) || (error = "lock on: 화면 중앙에 맞추지 못했다", false);
}

// 접근: 멀면 (또는 벽 너머면) Nav2 로 물체 앞 자리까지 → 연속 추종(servo)으로 집을 거리까지.
bool Recycler::approach_item(Detection& target, Look& view, Vector3& where, std::string& error) {
  set_phase("approach", "접근");
  const auto at = recycler::locate_object(view.frame, target.bbox, kItemRadius);
  if (!at) {
    error = "접근: 깊이로 물체 위치를 못 구했다";
    return false;
  }
  where = *at;
  if (std::hypot(where.x, where.y) > kNavRange) {
    set_phase("approach", "Nav2 로 물체 앞까지 " + xyz(where));
    if (!navigate_near(where, kNavStandoff, error)) return false;
    // 다시 찾는다: 물체 쪽을 보고 섰다 → 서치 자세에서 가장 큰 것
    if (!move_joints(kSearchPose, kGripOpen, error, 1.5) || !wait(0.3)) return false;
    auto seen = look(error);
    if (!seen) return false;
    view = std::move(*seen);
    const auto again = recycler::largest(view.seen.objects, category_);
    publish_seen(view, again);
    if (!again) {
      error = "접근: Nav2 로 온 뒤 물체를 다시 못 찾았다";
      return false;
    }
    target = *again;
  }
  if (servo_approach(target, view, where, error)) return true;
  if (!blocked_ || stopping()) return false;
  // 곧게 가는 길이 막혔다 (다이나믹 벽 등): Nav2 로 돌아서 물체 앞에 다시 선 뒤 한 번 더
  set_phase("approach", "길이 막혔다 → Nav2 로 돌아간다");
  if (!navigate_near(where, kNavStandoff, error)) return false;
  if (!move_joints(kSearchPose, kGripOpen, error, 1.5) || !wait(0.3)) return false;
  auto seen = look(error);
  if (!seen) return false;
  view = std::move(*seen);
  const auto again = recycler::largest(view.seen.objects, category_);
  publish_seen(view, again);
  if (!again) {
    error = "접근: 돌아온 뒤 물체를 다시 못 찾았다";
    return false;
  }
  target = *again;
  return servo_approach(target, view, where, error);
}

bool Recycler::servo_approach(Detection& target, Look& view, Vector3& where, std::string& error) {
  // 화면 가장자리에 걸친 물체는 먼저 고개만 돌려 안쪽으로 (가장자리에서 바로 따라가면 한두 장 만에 화면 밖으로 놓친다)
  if (!recycler::centered(target, 0.6) && !lock_on(category_, target, view, error)) return false;
  set_phase("approach", "lock on 추종 접근");
  if (!manual_arm(true)) {
    error = "팔: arm_command_controller 로 바꾸지 못했다";
    return false;
  }
  Joints q = joints();
  const double started = now();
  int lost = 0;
  bool have_where = false;
  double blocked_since = -1.0;
  blocked_ = false;
  const auto finish = [&](bool ok) {
    stop_base();
    return ok;
  };
  while (now() - started < kServoTimeout) {
    if (stopping()) return finish(false);
    auto seen = look(error);  // 새로 찍힌 영상마다 한 번 (카메라 15 Hz)
    if (!seen) return finish(false);
    view = std::move(*seen);
    const auto next = recycler::nearest(view.seen.objects, category_, target.cx(), target.cy());
    publish_seen(view, next);
    if (!next || std::hypot(next->cx() - target.cx(), next->cy() - target.cy()) > 300.0) {
      stop_base();
      if (++lost >= kServoLost) {
        error = "lock on: 물체를 놓쳤다";
        return finish(false);
      }
      continue;
    }
    lost = 0;
    target = *next;
    if (const auto at = recycler::locate_object(view.frame, target.bbox, kItemRadius)) {
      where = *at;
      have_where = true;
    }
    // 팔 고개: 좌우(joint1)는 화면 중앙이 아니라 그리퍼가 내려갈 선 = 팔이 향하는 방향이 물체를 지나게 (카메라는 그리퍼 옆에 붙어 있다).
    //   깊이로 물체 위치를 알면 그 방위로, 모르면 화면 중앙으로. 위아래(joint4)는 물체가 화면에 계속 보이게 화면 기준.
    const auto aim = recycler::aim_correction(target, options_.camera.color_hfov_deg, options_.camera.color_hfov_deg * 0.5625, kServoGain);
    const double pan = have_where ? kServoGain * (std::atan2(where.y, where.x + kArmYawX) - q[0]) : aim.pan;
    q[0] = std::clamp(q[0] + pan, -kPanLimit, kPanLimit);
    q[3] = std::clamp(q[3] + aim.tilt, kTiltMin, kTiltMax);
    command_arm(q, kGripOpen);
    // 바퀴: 고개가 돌아간 만큼 몸을 돌린다 (고개는 다시 정면으로 돌아온다), 정면이면 깊이 거리만큼 천천히
    srf::msgs::Twist twist;
    twist.angular.z = std::clamp(kTurnGain * q[0], -0.4, 0.4);
    if (have_where) {
      const double ahead = where.x - kPickX;
      if (std::abs(q[0]) < 0.25 && ahead > 0.0) twist.linear.x = std::clamp(0.8 * ahead, 0.015, 0.06);
      if (where.x < kPickMinX) twist.linear.x = -0.03;
      if (twist.linear.x > 0.0 && front_clearance() < kFrontStop) {  // 다이나믹 벽 등 (닿으면 감점)
        twist.linear.x = 0.0;
        if (blocked_since < 0.0) blocked_since = now();
        if (now() - blocked_since > 3.0) {
          error = "앞이 막혔다 (라이다 " + fixed(front_clearance()) + " m)";
          blocked_ = true;
          return finish(false);
        }
      } else {
        blocked_since = -1.0;
      }
      set_phase("approach", "추종 물체 " + xyz(where) + " 고개 " + fixed(q[0]) + "," + fixed(q[3]));
      if (where.x <= kPickX + 0.03 && where.x >= kPickMinX && std::abs(where.y) < kPickMaxY && std::abs(q[0]) < 0.15) {
        return finish(true);
      }
    }
    publish<srf::msgs::Twist>("cmd_vel_recycle", twist);
  }
  error = "lock on 추종: 시간 안에 집을 거리에 오지 못했다";
  return finish(false);
}

bool Recycler::navigate_near(const Vector3& target, double standoff, std::string& error) {
  srf::msgs::TransformStamped map_from_base;
  try {
    map_from_base = tf_buffer_.lookup_transform("map", "base_link");
  } catch (const std::exception& e) {
    error = std::string("Nav2: map TF 없음: ") + e.what();
    return false;
  }
  const auto& t = map_from_base.transform;
  const auto p = srf::tfmath::apply(t, target);
  const double rx = t.translation.x, ry = t.translation.y;
  const double heading = std::atan2(p.y - ry, p.x - rx);
  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose.position = srf::msgs::Point{p.x - standoff * std::cos(heading), p.y - standoff * std::sin(heading), 0.0};
  goal.pose.pose.orientation = srf::tfmath::from_yaw(heading);
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                        srf::msgs::nav2::NavigateToPoseResult>> handle;
  try {
    handle = nav_->send_goal(goal);
  } catch (const std::exception& e) {
    error = std::string("Nav2 없음: ") + e.what();
    return false;
  }
  const double started = now();
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
  while (true) {
    result = handle->result(0.05);
    if (result.status != srf::GoalStatus::Accepted) break;
    if (stopping() || now() - started > 45.0) {
      try {
        (void)handle->cancel();
      } catch (const std::exception&) {
      }
      if (!stopping()) error = "Nav2: 45 s 안에 못 갔다";
      else error = "중지";
      return false;
    }
  }
  const auto* r = std::any_cast<srf::msgs::nav2::NavigateToPoseResult>(&result.result);
  if (result.status != srf::GoalStatus::Succeeded) {
    error = "Nav2 실패" + (r != nullptr && !r->error_msg.empty() ? ": " + r->error_msg : std::string{});
    return false;
  }
  return true;
}

bool Recycler::manual_arm(bool on) {
  srf::control::SwitchControllerRequest request;
  request.start_controllers = {on ? "arm_command_controller" : "joint_trajectory_controller"};
  request.stop_controllers = {on ? "joint_trajectory_controller" : "arm_command_controller"};
  try {
    return context().services().call<srf::control::SwitchControllerRequest, srf::control::SwitchControllerResponse>(
        "controller_manager/switch_controller", request).ok;
  } catch (const std::exception&) {
    return false;
  }
}

void Recycler::command_arm(const Joints& q, double grip) {
  srf::msgs::JointState command;
  command.header.stamp = now();
  command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  command.position = {q[0], q[1], q[2], q[3], grip};
  publish<srf::msgs::JointState>("arm_joint_command", command);
}

// 정렬: 그리퍼는 화면 가로로만 벌어진다 → 물체가 화면에 가로로 누워 있으면 한쪽 끝을 쳐서 세로로 돌린다.
bool Recycler::align_item(Detection& target, Look& view, Vector3& where, std::string& error) {
  for (int tap = 0; tap <= kMaxTaps; ++tap) {
    if (stopping()) return false;
    if (recycler::upright_in_view(target)) {
      if (tap > 0) set_phase("align", "세로로 섰다 (" + std::to_string(tap) + "번 침)");
      return true;
    }
    if (tap == kMaxTaps) break;
    // 물체 길이 (m): 화면 가로 길이 · 카메라에서 물체까지 거리
    const auto camera = view.frame.base_from_camera.translation;
    const double distance = std::hypot(where.x - camera.x, where.y - camera.y, where.z - camera.z);
    const double length = std::clamp(recycler::metric_size(view.frame, target.bbox, distance)[0], 0.06, 0.20);
    set_phase("align", "화면에 가로로 누웠다 → 왼쪽 끝을 앞으로 친다 (" + std::to_string(tap + 1) + "번째, 길이 " + fixed(length) + " m)");
    // 왼쪽 끝 (base_link +y) 을 앞으로 밀면 물체가 시계 방향으로 돈다 → 긴 쪽이 팔 방향(화면 세로)에 가까워진다
    const double end_y = where.y + length * 0.35;
    const double low = std::max(0.03, kFloorZ + 0.035);
    if (!grip(kGripClosed, error)) return false;
    if (!move_pose({where.x - 0.05, end_y, low + 0.08}, {60.0, 70.0, 50.0, 80.0}, -1.0, error)) return false;
    if (!move_pose({where.x - 0.05, end_y, low}, {60.0, 70.0, 50.0, 80.0}, -1.0, error)) return false;
    if (!move_pose({where.x + 0.04, end_y, low}, {60.0, 70.0, 50.0, 80.0}, -1.0, error, 0.5)) return false;
    if (!move_pose({where.x + 0.04, end_y, low + 0.10}, {60.0, 70.0, 50.0, 80.0}, -1.0, error)) return false;
    // 다시 보기: 서치 자세로 돌아가 물체를 화면 중앙에
    Joints pose = kSearchPose;
    if (!move_joints(pose, kGripOpen, error, 1.5) || !wait(0.3)) return false;
    auto seen = look(error);
    if (!seen) return false;
    view = std::move(*seen);
    auto next = recycler::nearest(view.seen.objects, category_, target.cx(), target.cy());
    if (!next) {
      error = "정렬: 친 뒤 물체를 놓쳤다";
      return false;
    }
    target = *next;
    if (!approach_item(target, view, where, error)) return false;  // 밀려났으면 다시 다가간다
  }
  error = "정렬: " + std::to_string(kMaxTaps) + "번 쳐도 세로로 서지 않았다";
  return false;
}

// pick: 물체의 세로(화면) 위쪽 부분 = 팔에서 먼 쪽을 잡는다 (들어 올렸을 때 카메라를 가리지 않게)
bool Recycler::pick_item(const Detection& target, const Look& view, const Vector3& where, std::string& error) {
  set_phase("pick", "집기 " + xyz(where));
  const auto camera = view.frame.base_from_camera.translation;
  const double distance = std::hypot(where.x - camera.x, where.y - camera.y, where.z - camera.z);
  const double length = std::clamp(recycler::metric_size(view.frame, target.bbox, distance)[1], 0.0, 0.20);
  const double bearing = std::atan2(where.y, where.x + kArmYawX);
  const double shift = std::min(0.03, length * 0.25);  // 중심에서 먼 쪽으로 (그리퍼가 물체 중심 5 cm 안이어야 문다)
  Vector3 grasp{std::min(kGraspMaxX, where.x + shift * std::cos(bearing)), where.y + shift * std::sin(bearing), std::max(0.02, where.z)};
  // 팔 각도: 손목 카메라는 그리퍼보다 30° 더 숙여 붙어 있다 → 60~70° 면 카메라가 거의 바로 아래(물체)를 본다. 안 닿으면 덜 숙인다
  const std::vector<double> pitches{60.0, 70.0, 50.0, 80.0, 40.0, 30.0, 25.0, 20.0};
  if (!grip(kGripOpen, error)) return false;
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.08}, pitches, kGripOpen, error)) return false;
  // 물체 바로 위에서 다시 본다: 가까이서 깊이로 다시 재고, 어긋났으면 고쳐서 내려간다 (그리퍼가 물체를 담는지 화면으로 확인)
  if (wait(0.3)) {
    std::string look_error;
    if (auto seen = look(look_error)) {
      const auto expected = recycler::project(seen->frame, where);
      const auto near = expected ? recycler::nearest(seen->seen.objects, category_, (*expected)[0], (*expected)[1]) : std::nullopt;
      publish_seen(*seen, near);
      if (near) {
        if (const auto at = recycler::locate_object(seen->frame, near->bbox, kItemRadius); at && std::hypot(at->x - where.x, at->y - where.y) < 0.06) {
          const double dx = at->x - where.x, dy = at->y - where.y;
          if (std::hypot(dx, dy) > 0.008) {
            set_phase("pick", "가까이서 다시 잰 위치로 고침 (" + fixed(dx * 100, 1) + "," + fixed(dy * 100, 1) + " cm)");
            grasp.x = std::min(kGraspMaxX, grasp.x + dx);
            grasp.y += dy;
            if (!move_pose({grasp.x, grasp.y, grasp.z + 0.08}, pitches, kGripOpen, error)) return false;
          }
        }
      } else {
        set_phase("pick", "물체 위에서 물체가 화면에 안 보인다 — 처음 잰 위치로 내려간다");
      }
    }
  }
  if (!move_pose(grasp, pitches, kGripOpen, error, 0.5)) return false;
  if (!grip(kGripClosed, error)) return false;
  if (!wait(0.3)) return false;
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.15}, pitches, -1.0, error, 0.5)) return false;
  return move_joints(kSearchPose, -1.0, error);
}

// 확인: 집은 자리를 다시 본다 — 그 종류 물체가 아직 그 자리에 있으면 못 집은 것
bool Recycler::verify_pick(const Vector3& where, std::string& error) {
  set_phase("verify", "집었는지 확인");
  Joints pose = kSearchPose;
  // 집은 자리를 보도록 고개를 숙인다 (손에 든 물체가 화면 위쪽을 조금 가릴 수 있다)
  pose[0] = std::atan2(where.y, where.x + kArmYawX);
  pose[3] = std::min(kTiltMax, kSearchPose[3] + 0.5);
  if (!move_joints(pose, -1.0, error) || !wait(0.3)) return false;
  auto seen = look(error);
  if (!seen) return false;
  publish_seen(*seen, std::nullopt);
  for (const auto& d : seen->seen.objects) {
    if (d.category != category_) continue;
    const auto at = recycler::locate_object(seen->frame, d.bbox, kItemRadius);
    if (at && std::hypot(at->x - where.x, at->y - where.y) < 0.06) {
      error = "확인: 물체가 아직 바닥에 있다 (못 집었다)";
      return false;
    }
  }
  set_phase("picked", "집었다");
  return move_joints(kSearchPose, -1.0, error);
}

// 회수통: 찾기 → lock on 접근 → 태그 확인 (다른 종류면 다른 회수통) → 넣기
bool Recycler::deliver(std::string& error) {
  for (int tries = 0; tries < 4; ++tries) {
    Look view;
    set_phase("bin_search", "회수통 찾기");
    auto bin = search("bin", view, error);
    if (!bin) return false;
    // lock on 접근: 회수통 앞면이 kBinStop 이 될 때까지
    Vector3 front;
    bool arrived = false;
    for (int step = 0; step < 25 && !arrived; ++step) {
      if (!lock_on("bin", *bin, view, error)) return false;
      const auto at = recycler::locate_point(view.frame, bin->bbox, 0.2);  // 앞면 (가까운 쪽 20 백분위)
      if (!at) {
        error = "회수통: 깊이로 위치를 못 구했다";
        return false;
      }
      front = *at;
      set_phase("bin_approach", "회수통 앞면 " + xyz(front));
      const double bearing = std::atan2(front.y, front.x + kArmYawX);
      const bool close = front.x < kCloseRange + 0.2;
      if (std::abs(bearing) > 0.2) {
        Joints pose = joints();
        pose[0] = 0.0;
        if (!move_base(0.0, bearing / kDeg, close, error) || !move_joints(pose, -1.0, error, 1.5) || !wait(0.2)) return false;
        auto seen = look(error);
        if (!seen) return false;
        view = std::move(*seen);
        const auto next = recycler::nearest(view.seen.objects, "bin", 500.0, bin->cy());
        if (!next) {
          error = "회수통: 몸을 돌린 뒤 놓쳤다";
          return false;
        }
        *bin = *next;
        continue;
      }
      if (front.x <= kBinStop + 0.02) {
        arrived = true;
        break;
      }
      if (!move_base(std::min(front.x - kBinStop, close ? 0.12 : 0.3), 0.0, close, error)) return false;
    }
    if (!arrived) {
      error = "회수통: 앞까지 가지 못했다";
      return false;
    }
    // 태그: 회수통 안쪽 뒷벽. 고개를 조금씩 들며 본다
    set_phase("tag", "회수통 태그 읽기");
    std::optional<int> tag;
    for (const double lift : {0.0, -0.25, -0.5}) {
      Joints pose = joints();
      pose[3] = std::clamp(pose[3] + lift, kTiltMin, kTiltMax);
      if (!move_joints(pose, -1.0, error, 1.5) || !wait(0.3)) return false;
      auto seen = look(error);
      if (!seen) return false;
      view = std::move(*seen);
      publish_seen(view, bin);
      const auto box = recycler::nearest(view.seen.objects, "bin", 500.0, 500.0);
      tag = box ? recycler::tag_in(view.seen.tags, box->bbox) : std::nullopt;
      if (!tag && view.seen.tags.size() == 1) tag = view.seen.tags.front().id;
      if (tag) break;
    }
    const std::string kind = tag ? recycler::category_of_tag(*tag) : std::string{};
    if (kind != category_) {
      set_phase("wrong_bin", tag ? "태그 " + std::to_string(*tag) + " = " + (kind.empty() ? "모름" : kind) + " → 다른 회수통"
                                 : "태그를 못 읽었다 → 다른 회수통");
      if (const auto odom = to_odom(front)) wrong_bins_.push_back(*odom);
      std::string ignore;
      (void)move_base(-0.3, 0.0, true, ignore);
      if (!move_base(0.0, 90.0, false, error)) return false;
      continue;
    }
    // place: 회수통 안쪽 가까운 절반 위 (앞면에서 8 cm 안, 앞면 높이 + 10 cm)
    set_phase("place", "태그 " + std::to_string(*tag) + " 확인 → 넣기");
    const auto top = recycler::locate_point(view.frame, {bin->bbox[0], bin->bbox[1], bin->bbox[2], bin->bbox[1] + bin->height() * 0.15}, 0.3);
    const double rim = top ? std::max(top->z, front.z) : front.z + 0.1;
    const Vector3 over{std::min(front.x + 0.08, 0.34), front.y, std::min(rim + 0.10, 0.40)};
    if (!move_pose(over, {45.0, 30.0, 60.0, 20.0, 0.0}, -1.0, error)) return false;
    if (!grip(kGripOpen, error) || !wait(0.5)) return false;
    if (!move_joints(kSearchPose, kGripOpen, error)) return false;
    if (const auto odom = to_odom({front.x + 0.1, front.y, 0.0}); odom && !near_known(bins_, *odom, kBinRadius)) bins_.push_back(*odom);
    std::string ignore;
    (void)move_base(-0.3, 0.0, true, ignore);
    return true;
  }
  error = "맞는 회수통을 찾지 못했다";
  return false;
}

// ---------------------------------------------------------------------------
// 감각
// ---------------------------------------------------------------------------

// 지금 이후에 찍힌 color·depth 를 기다렸다가 검출한다 (움직이는 도중·움직이기 전에 찍힌 영상으로 판단하지 않게).
//   영상 시각 = 찍은 시각이라, 3D 는 그 시각의 팔 자세(TF)로 계산된다.
std::optional<Recycler::Look> Recycler::look(std::string& error) {
  Look out;
  const double after = now();
  const double give_up = after + 1.5;
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (color_seen_ && depth_seen_ && color_.header.stamp >= after && depth_.header.stamp >= after) {
        out.frame.color = color_;
        out.frame.depth = depth_;
        break;
      }
    }
    if (now() > give_up) {
      error = "카메라: 1.5 s 동안 새 영상이 오지 않았다";
      return std::nullopt;
    }
    if (!wait(0.005)) {
      error = "중지";
      return std::nullopt;
    }
  }
  out.frame.model = options_.camera;
  try {
    // 영상 시각의 팔 자세. 영상이 관절 TF 보다 몇 ms 앞서 오면 (외삽 안 함) 가장 최근 자세를 쓴다
    const double stamp = out.frame.color.header.stamp;
    try {
      out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
    } catch (const std::exception&) {
      out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame).transform;
    }
  } catch (const std::exception& e) {
    error = std::string("TF base_link<-") + options_.camera_frame + ": " + e.what();
    return std::nullopt;
  }
  const auto response = srf::http::post_json(options_.detect_url, recycler::detect_request(out.frame.color), options_.detect_timeout);
  if (!response.ok) {
    error = "검출기 서버(" + options_.detect_url + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return std::nullopt;
  }
  auto seen = recycler::parse_detect_reply(response.body, error);
  if (!seen) return std::nullopt;
  out.seen = std::move(*seen);
  return out;
}

std::optional<Vector3> Recycler::to_odom(const Vector3& p) const {
  try {
    const auto t = tf_buffer_.lookup_transform("odom", "base_link");
    return srf::tfmath::apply(t.transform, p);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

std::optional<Vector3> Recycler::to_base(const Vector3& p) const {
  try {
    const auto t = tf_buffer_.lookup_transform("base_link", "odom");
    return srf::tfmath::apply(t.transform, p);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool Recycler::near_known(const std::vector<Vector3>& places, const Vector3& p, double radius) const {
  return std::any_of(places.begin(), places.end(), [&](const Vector3& q) { return std::hypot(q.x - p.x, q.y - p.y) < radius; });
}

Recycler::Joints Recycler::joints() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return joints_seen_ ? joints_ : kSearchPose;
}

// 로봇이 곧게 나아갈 길(폭 ±kCorridor) 안에서 가장 가까운 라이다 점까지 앞 거리 (라이다 좌표). 옆으로 지나치는 벽은 세지 않는다.
//   고개를 숙이면 팔·그리퍼가 라이다 높이로 내려와 자기 몸을 장애물로 본다 → 팔 링크 둘레 점은 뺀다.
double Recycler::front_clearance() const {
  // 팔 링크 위치 (라이다 좌표). 링크 사이 선분 둘레 kArmMargin 안의 점은 팔이다
  std::vector<Vector3> arm;
  for (const char* link : {"link3", "link4", "link5", "end_effector_link"}) {
    try {
      arm.push_back(tf_buffer_.lookup_transform("base_scan", link).transform.translation);
    } catch (const std::exception&) {
    }
  }
  const auto near_arm = [&](double x, double y) {
    for (std::size_t k = 0; k + 1 < arm.size(); ++k) {
      const double ax = arm[k].x, ay = arm[k].y, bx = arm[k + 1].x, by = arm[k + 1].y;
      const double len2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
      const double t = len2 > 1e-9 ? std::clamp(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / len2, 0.0, 1.0) : 0.0;
      if (std::hypot(x - (ax + t * (bx - ax)), y - (ay + t * (by - ay))) < kArmMargin) return true;
    }
    return false;
  };
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_seen_ || scan_.angle_increment == 0.0) return 10.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
    const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
    const double r = scan_.ranges[i];
    if (!std::isfinite(r) || r <= scan_.range_min) continue;
    const double x = r * std::cos(angle), y = r * std::sin(angle);
    if (x > 0.0 && std::abs(y) < kCorridor && !near_arm(x, y)) best = std::min(best, x);
  }
  return best;
}

// ---------------------------------------------------------------------------
// 움직임
// ---------------------------------------------------------------------------

bool Recycler::move_joints(const Joints& goal, double grip, std::string& error, double speed) {
  srf::msgs::moveit::MoveGroupGoal request;
  request.joint_goal.assign(goal.begin(), goal.end());
  request.grip = grip;
  request.speed = speed;
  request.cartesian = false;
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                        srf::msgs::moveit::MoveGroupResult>> handle;
  try {
    handle = move_->send_goal(request);
  } catch (const std::exception& e) {
    error = std::string("MoveIt 없음: ") + e.what();
    return false;
  }
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    arm_goal_ = handle;
  }
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
  while (true) {
    result = handle->result(0.05);
    if (result.status != srf::GoalStatus::Accepted) break;
    if (stopping()) {
      try {
        (void)handle->cancel();
      } catch (const std::exception&) {
      }
    }
  }
  {
    std::lock_guard<std::mutex> lock(arm_mutex_);
    arm_goal_.reset();
  }
  if (stopping()) {
    error = "중지";
    return false;
  }
  const auto* r = std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result.result);
  if (result.status != srf::GoalStatus::Succeeded || r == nullptr || r->error_code != srf::msgs::moveit::MoveGroupResult::NONE) {
    error = "팔: " + (r != nullptr && !r->error_msg.empty() ? r->error_msg : std::string("MoveIt 실패"));
    return false;
  }
  return true;
}

bool Recycler::move_pose(const Vector3& tcp, const std::vector<double>& pitches_deg, double grip, std::string& error, double speed) {
  // 도구 방향(yaw)은 joint1 축에서 목표 쪽. pitch 는 닿는 것을 차례로 해 본다 (IK 가 못 풀면 다음).
  const double yaw = std::atan2(tcp.y, tcp.x + kArmYawX);
  std::string last;
  for (const double pitch : pitches_deg) {
    srf::msgs::moveit::MoveGroupGoal request;
    request.target_pose.header.frame_id = "base_link";
    request.target_pose.pose.position = srf::msgs::Point{tcp.x, tcp.y, tcp.z};
    request.target_pose.pose.orientation = srf::tfmath::from_rpy(0.0, pitch * kDeg, yaw);
    request.cartesian = false;
    request.grip = grip;
    request.speed = speed;
    std::shared_ptr<srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                          srf::msgs::moveit::MoveGroupResult>> handle;
    try {
      handle = move_->send_goal(request);
    } catch (const std::exception& e) {
      error = std::string("MoveIt 없음: ") + e.what();
      return false;
    }
    {
      std::lock_guard<std::mutex> lock(arm_mutex_);
      arm_goal_ = handle;
    }
    srf::ActionResult result{srf::GoalStatus::Accepted, {}};
    while (true) {
      result = handle->result(0.05);
      if (result.status != srf::GoalStatus::Accepted) break;
      if (stopping()) {
        try {
          (void)handle->cancel();
        } catch (const std::exception&) {
        }
      }
    }
    {
      std::lock_guard<std::mutex> lock(arm_mutex_);
      arm_goal_.reset();
    }
    if (stopping()) {
      error = "중지";
      return false;
    }
    const auto* r = std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result.result);
    if (result.status == srf::GoalStatus::Succeeded && r != nullptr && r->error_code == srf::msgs::moveit::MoveGroupResult::NONE) return true;
    last = r != nullptr ? r->error_msg : std::string("MoveIt 실패");
    // 계획 단계 실패(IK)면 다른 pitch 로. 실행 중 실패(컨트롤러)면 그만둔다
    if (r != nullptr && r->error_code == srf::msgs::moveit::MoveGroupResult::CONTROLLER_FAILED) break;
  }
  error = "팔 " + xyz(tcp) + ": " + last;
  return false;
}

bool Recycler::grip(double width, std::string& error) { return move_joints(joints(), width, error, 1.5); }

// 직진(meters, - = 뒤로) 또는 제자리 회전(degrees, + = 왼쪽). odom 으로 잰다.
//   close_range: 물체·회수통 바로 앞 → cmd_vel_recycle (충돌 감시가 닿으려는 대상을 막지 않게) + 아주 느리게, 라이다 앞 10 cm 면 멈춘다
//   아니면 cmd_vel_nav (충돌 감시를 받는다)
bool Recycler::move_base(double meters, double degrees, bool close_range, std::string& error) {
  const bool turn = meters == 0.0;
  const std::string topic = close_range ? "cmd_vel_recycle" : "cmd_vel_nav";
  srf::msgs::Transform start;
  try {
    start = tf_buffer_.lookup_transform("odom", "base_link").transform;
  } catch (const std::exception& e) {
    error = std::string("odom TF 없음: ") + e.what();
    return false;
  }
  const double yaw0 = srf::tfmath::yaw_of(start.rotation);
  const double goal = turn ? std::abs(degrees) * kDeg : std::abs(meters);
  const double sign = (turn ? degrees : meters) >= 0.0 ? 1.0 : -1.0;
  const double max_linear = close_range ? 0.05 : 0.12;
  const double max_angular = close_range ? 0.3 : 0.6;
  const double started = now();
  double progressed_at = started, best = 0.0;
  while (true) {
    if (stopping()) {
      stop_base();
      error = "중지";
      return false;
    }
    srf::msgs::Transform t;
    try {
      t = tf_buffer_.lookup_transform("odom", "base_link").transform;
    } catch (const std::exception&) {
      if (!wait(0.05)) return false;
      continue;
    }
    double done = 0.0;
    if (turn) {
      done = std::abs(std::atan2(std::sin(srf::tfmath::yaw_of(t.rotation) - yaw0), std::cos(srf::tfmath::yaw_of(t.rotation) - yaw0)));
    } else {
      done = std::hypot(t.translation.x - start.translation.x, t.translation.y - start.translation.y);
    }
    if (done + (turn ? 0.02 : 0.005) >= goal) {
      stop_base();
      return true;
    }
    if (!turn && sign > 0.0 && close_range && front_clearance() < kFrontStop) {
      stop_base();
      error = "바로 앞이 막혔다 (라이다 " + fixed(front_clearance()) + " m)";
      return false;
    }
    const double time = now();
    if (done > best + (turn ? 0.02 : 0.005)) {
      best = done;
      progressed_at = time;
    } else if (time - progressed_at > 3.0) {
      stop_base();
      error = turn ? "회전이 막혔다" : "주행이 막혔다";
      return false;
    }
    if (time - started > 40.0) {
      stop_base();
      error = "주행 시간 초과";
      return false;
    }
    const double remaining = goal - done;
    srf::msgs::Twist twist;
    if (turn) {
      twist.angular.z = std::clamp(remaining * 2.0, 0.12, max_angular) * sign;
    } else {
      twist.linear.x = std::clamp(remaining * 1.5, 0.025, max_linear) * sign;
    }
    publish<srf::msgs::Twist>(topic, twist);
    if (!wait(0.05)) {
      stop_base();
      return false;
    }
  }
}

void Recycler::stop_base() {
  publish<srf::msgs::Twist>("cmd_vel_recycle", srf::msgs::Twist{});
  publish<srf::msgs::Twist>("cmd_vel_nav", srf::msgs::Twist{});
}

bool Recycler::wait(double seconds) {
  const double until = now() + seconds;
  while (now() < until) {
    if (stopping()) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return !stopping();
}

// ---------------------------------------------------------------------------
// 상태
// ---------------------------------------------------------------------------

void Recycler::set_phase(const std::string& phase, const std::string& detail) {
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    phase_ = phase;
    detail_ = detail;
  }
  logger().info("Recycler: [%s] %s", phase.c_str(), detail.c_str());
  publish_status("running");
  if (handle_ != nullptr) {
    srf::Json feedback = srf::Json::object();
    feedback["stage"] = phase;
    feedback["detail"] = detail;
    feedback["placed"] = static_cast<std::int64_t>(placed_);
    handle_->publish_feedback(srf::msgs::String{feedback.dump()});
  }
}

void Recycler::publish_status(const std::string& state) {
  srf::Json out = srf::Json::object();
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    state_ = state;
    out["state"] = state_;
    out["phase"] = phase_;
    out["detail"] = detail_;
  }
  out["category"] = category_;
  out["goal_id"] = goal_id_;
  out["placed"] = static_cast<std::int64_t>(placed_);
  out["time"] = now();
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

void Recycler::publish_seen(const Look& view, const std::optional<Detection>& target) {
  srf::Json out = srf::Json::object();
  out["objects"] = srf::Json::array();
  for (const auto& d : view.seen.objects) {
    srf::Json o = srf::Json::object();
    o["category"] = d.category;
    o["label"] = d.label;
    o["bbox"] = box_json(d.bbox);
    out["objects"].push(std::move(o));
  }
  out["tags"] = srf::Json::array();
  for (const auto& t : view.seen.tags) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["bbox"] = box_json(t.bbox);
    out["tags"].push(std::move(o));
  }
  out["target"] = target ? box_json(target->bbox) : srf::Json();
  // 그리퍼 끝(end_effector_link)이 화면 어디인가 — 카메라는 그리퍼 옆에 붙어 있어 화면 중앙과 다르다 (viz 가 표시한다)
  try {
    const auto tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
    if (const auto at = recycler::project(view.frame, tcp)) {
      out["gripper"] = srf::Json::array();
      out["gripper"].push(static_cast<std::int64_t>(std::lround((*at)[0])));
      out["gripper"].push(static_cast<std::int64_t>(std::lround((*at)[1])));
    }
  } catch (const std::exception&) {
  }
  out["width"] = static_cast<std::int64_t>(view.frame.color.width);
  out["height"] = static_cast<std::int64_t>(view.frame.color.height);
  publish<srf::msgs::String>("recycle/seen", srf::msgs::String{out.dump()});
}

}  // namespace srf_recycling_ws
