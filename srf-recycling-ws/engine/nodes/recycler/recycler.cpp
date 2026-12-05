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
constexpr double kFloorZ = -0.010;
constexpr double kSkipRadius = 0.20;  // 넘긴 물체와 같은 자리로 보는 거리 (보는 각도에 따라 잰 자리가 10 cm 넘게 달라진다)
constexpr int kMaxDetours = 2;
constexpr double kFarRange = 0.9;        // 기억한 물체가 이보다 멀면 앞 kNearStandoff 까지 Nav2
constexpr double kNearStandoff = 0.5;
constexpr double kLookAroundSpeed = 0.35;  // 둘러볼 때 회전 (rad/s) — 영상이 번지지 않게 천천히
constexpr double kSpotSpacing = 0.6;     // 둘러볼 자리 격자 (m)
constexpr double kSpotClearance = 0.25;  // 둘러볼 자리는 벽에서 이만큼
constexpr int kMaxPushes = 2;          // 길을 막은 박스를 그리퍼로 밀어 보는 횟수
constexpr double kBoxHeight = 0.205;  // 박스 높이 (m, 실측 20.5 cm)        // 한 물체에 옆으로 비켜 가 보는 횟수
constexpr double kDetourStep = 0.30;  // 비켜 갈 때 옆으로 가는 거리 (m)
constexpr double kBinRadius = 0.30;   // 회수통 자리 (그 안의 물체는 대상이 아니다)

constexpr double kFrontStop = 0.24;    // 충돌 감시를 끈 바로 앞 접근에서도, 로봇이 지나갈 폭 안의 라이다 점이 이보다 가까우면 전진하지 않는다 (몸 앞 끝 ~0.14 m + 10 cm)
constexpr double kCorridor = 0.16;
constexpr double kArmMargin = 0.06;    // 라이다 점이 팔 링크 선분에서 이 안이면 자기 팔이다     // 로봇이 지나갈 폭의 절반 (몸 반폭 0.14 + 2 cm)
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
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
    map_seen_ = true;
  }, srf::QOS_LATCHED);
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  tracked_subscription_ = subscribe<srf::msgs::String>("objects/tracked", [this](const srf::msgs::String& m) {
    // 어느 영상까지 처리했는지만 먼저 읽는다 (전체는 look() 에서)
    const auto json = srf::Json::parse(m.data);
    if (!json) return;
    std::lock_guard<std::mutex> lock(mutex_);
    tracked_ = m.data;
    tracked_frame_stamp_ = (*json)["frame_stamp"].as_double(-1.0);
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
  logger().info("Recycler: ready (action=recycle, service=recycle/stop, topic=recycle/status, 물체=objects/tracked)");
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
  visited_spots_.clear();
  start_.reset();
  try {  // 출발 자리 (지도) — 다 끝나면 돌아온다
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
    start_ = std::array<double, 3>{t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
    visited_spots_.push_back(srf::msgs::Point{t.translation.x, t.translation.y, 0.0});
  } catch (const std::exception&) {
  }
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
        if (blocked_) break;  // 곧게 가는 길이 막혔다: 이 물체는 건너뛴다 (돌아가지 않는다 — 박스·벽에 닿으면 감점)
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
  locked_track_ = 0;
  const bool stopped = stopping();
  std::string tail_error;
  if (!stopped) {
    // 복귀: 팔을 접고 출발 자리로
    (void)move_joints(kSearchPose, -1.0, tail_error);
    if (start_) {
      set_phase("return", "출발 자리로 돌아간다");
      if (!navigate_to((*start_)[0], (*start_)[1], (*start_)[2], tail_error) && !stopping()) {
        logger().warn("Recycler: 복귀 실패: %s", tail_error.c_str());
      }
    }
    (void)move_preset("stow", tail_error);
  }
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

// 서치: 기억(추적기가 지도 위에 기억한 것)에서 가장 가까운 그 종류를 고른다.
//   없으면 이 자리에서 한 바퀴 둘러보고 (그동안 추적기가 기억한다) 다시 고른다.
//   그래도 없으면 트랙 안 아직 안 둘러본 자리로 (Nav2) 가서 반복. 다 둘러봐도 없으면 nullopt (물체: error 비움 = 더 없다).
//   고른 것을 화면 안으로 가져와 (몸을 돌리고, 멀면 앞 0.5 m 까지 Nav2) 지금 보이는 검출로 돌려준다.
std::optional<Detection> Recycler::search(const std::string& what, Look& view, std::string& error) {
  error.clear();
  const bool bin = what == "bin";
  bool looked_here = false;
  while (!stopping()) {
    if (auto target = recall(what)) {
      set_phase(bin ? "bin_found" : "found", target->category + "/" + target->label + " 기억 #" + std::to_string(target->track) + " " +
                                                 xyz(*target->base));
      if (auto seen = bring_into_view(*target, what, view, error)) return seen;
      if (stopping()) return std::nullopt;
      // 가 봤는데 안 보인다: 그 자리는 넘긴다 (추적기도 곧 잊는다)
      if (const auto odom = to_odom(*target->base)) (bin ? wrong_bins_ : skipped_).push_back(*odom);
      continue;
    }
    if (!looked_here) {
      set_phase(bin ? "bin_search" : "search", "이 자리에서 한 바퀴 둘러본다");
      if (!look_around(error)) return std::nullopt;
      looked_here = true;
      continue;
    }
    const auto spot = next_spot();
    if (!spot) {
      if (bin) error = "트랙을 다 둘러봤는데 맞는 회수통이 없다";
      return std::nullopt;
    }
    set_phase(bin ? "bin_search" : "search", "안 둘러본 자리로 " + fixed(spot->x) + "," + fixed(spot->y));
    std::string ignore;
    if (!navigate_to(spot->x, spot->y, std::nullopt, ignore) && stopping()) return std::nullopt;
    looked_here = false;
  }
  return std::nullopt;
}

// 기억: 추적기의 모든 추적 물체 (화면 밖 것도) 중 그 종류에서 가장 가까운 것. 넘긴 것·회수통 안의 것·틀린 회수통은 뺀다.
std::optional<Detection> Recycler::recall(const std::string& what) {
  std::string text;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    text = tracked_;
  }
  const auto json = srf::Json::parse(text);
  if (!json) return std::nullopt;
  const bool bin = what == "bin";
  std::optional<Detection> best;
  double best_score = 1e18;
  for (const auto& t : (*json)["tracks"].as_array()) {
    if (t["category"].as_string() != what) continue;
    const auto& b = t["base"].as_array();
    if (b.size() != 3 || t["hits"].as_int(0) < 2) continue;  // 한 번 스친 것은 믿지 않는다
    Detection d;
    d.category = what;
    d.label = t["label"].as_string();
    d.track = static_cast<int>(t["id"].as_int());
    d.base = Vector3{b[0].as_double(), b[1].as_double(), b[2].as_double()};
    const auto& size = t["size"].as_array();
    if (size.size() == 2) d.size = {size[0].as_double(), size[1].as_double()};
    const auto odom = to_odom(*d.base);
    if (!odom) continue;
    if (bin ? near_known(wrong_bins_, *odom, kBinRadius) : (near_known(skipped_, *odom, kSkipRadius) || near_known(bins_, *odom, kBinRadius))) continue;
    // 회수통은 바라는 종류 표지가 붙은 것을 먼저 (거리에 1 m 를 얹어 뒤로)
    const double score = std::hypot(d.base->x, d.base->y) + (bin && d.label != category_ ? 1.0 : 0.0);
    if (score < best_score) {
      best_score = score;
      best = d;
    }
  }
  return best;
}

// 기억한 물체를 화면 안으로: 몸을 그쪽으로 돌리고, 멀면 (kFarRange) 앞 kNearStandoff 까지 Nav2. 그 뒤 지금 보이는 검출로.
std::optional<Detection> Recycler::bring_into_view(const Detection& target, const std::string& what, Look& view, std::string& error) {
  const auto goal = to_odom(*target.base);
  if (!goal) return std::nullopt;
  const double distance = std::hypot(target.base->x, target.base->y);
  if (distance > kFarRange) {
    set_phase(what == "bin" ? "bin_approach" : "approach", "멀다 → 앞 " + fixed(kNearStandoff) + " m 까지 Nav2");
    if (!navigate_near(*target.base, kNearStandoff, error)) {
      if (stopping()) return std::nullopt;
      error.clear();  // 못 가도 여기서 보이면 된다
    }
  }
  const auto here = to_base(*goal);
  if (!here) return std::nullopt;
  std::string ignore;
  (void)move_base(0.0, std::atan2(here->y, here->x + kArmYawX) / kDeg, false, ignore);
  if (!move_joints(kSearchPose, what == "bin" ? -1.0 : kGripOpen, error, 1.5)) return std::nullopt;
  for (int tilt = 0; tilt < 3; ++tilt) {  // 가까우면 고개를 숙여 본다
    auto seen = look(error);
    if (!seen) return std::nullopt;
    view = std::move(*seen);
    const auto again = to_base(*goal);
    std::optional<Detection> found;
    for (const auto& d : view.seen.objects) {  // 같은 추적 번호, 아니면 기억한 자리에서 25 cm 안 그 종류
      if (d.category != what || !d.base || !again) continue;
      const double dist = std::hypot(d.base->x - again->x, d.base->y - again->y);
      if (d.track == target.track || dist < 0.25) {
        if (!found || dist < std::hypot(found->base->x - again->x, found->base->y - again->y)) found = d;
      }
    }
    if (found) return found;
    Joints pose = joints();
    pose[3] = std::min(kTiltMax, pose[3] + 0.45);
    if (!move_joints(pose, -1.0, error, 1.5)) return std::nullopt;
  }
  return std::nullopt;
}

// 한 바퀴 둘러보기: 팔을 들고 제자리에서 천천히 돈다 (120° 씩 세 번). 그동안 추적기가 본 것을 기억한다.
bool Recycler::look_around(std::string& error) {
  if (!move_joints(kSearchPose, kGripOpen, error, 1.5)) return false;
  for (int k = 0; k < 3; ++k) {
    std::string ignore;
    if (!move_base(0.0, 120.0, false, ignore, kLookAroundSpeed)) {
      if (stopping()) return false;
      (void)move_base(-0.15, 0.0, true, ignore);  // 벽 옆이라 못 돈다: 조금 물러나 다시
      (void)move_base(0.0, 120.0, false, ignore, kLookAroundSpeed);
    }
    if (!wait(0.3)) return false;
  }
  return true;
}

// 둘러볼 자리: 지도 빈 곳을 kSpotSpacing 간격 격자로 (벽에서 kSpotClearance 떨어진 곳). 아직 안 간 곳 중 가장 가까운 곳
std::optional<srf::msgs::Point> Recycler::next_spot() {
  srf::msgs::OccupancyGrid map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!map_seen_) return std::nullopt;
    map = map_;
  }
  srf::msgs::Transform map_from_base;
  try {
    map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  const double res = map.info.resolution;
  const int w = static_cast<int>(map.info.width), h = static_cast<int>(map.info.height);
  const int reach = static_cast<int>(std::ceil(kSpotClearance / res));
  const auto free_around = [&](int cx, int cy) {
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const int x = cx + dx, y = cy + dy;
        if (x < 0 || y < 0 || x >= w || y >= h) return false;
        const int v = map.data[static_cast<std::size_t>(y * w + x)];
        if (v < 0 || v > 50) return false;
      }
    }
    return true;
  };
  std::optional<srf::msgs::Point> best;
  double best_distance = 1e18;
  const double ox = map.info.origin.position.x, oy = map.info.origin.position.y;
  for (double y = oy + kSpotSpacing / 2; y < oy + h * res; y += kSpotSpacing) {
    for (double x = ox + kSpotSpacing / 2; x < ox + w * res; x += kSpotSpacing) {
      if (!free_around(static_cast<int>((x - ox) / res), static_cast<int>((y - oy) / res))) continue;
      bool visited = false;
      for (const auto& v : visited_spots_) visited = visited || std::hypot(v.x - x, v.y - y) < kSpotSpacing * 0.6;
      if (visited) continue;
      const double distance = std::hypot(x - map_from_base.translation.x, y - map_from_base.translation.y);
      if (distance < best_distance) {
        best_distance = distance;
        best = srf::msgs::Point{x, y, 0.0};
      }
    }
  }
  if (best) visited_spots_.push_back(*best);
  return best;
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
    if (!next) {
      if (++lost >= 3) {
        error = "lock on: " + what + " 을(를) 놓쳤다";
        return false;
      }
      continue;
    }
    lost = 0;
    target = *next;
    locked_track_ = target.track;
  }
  return recycler::centered(target, 0.2) || (error = "lock on: 화면 중앙에 맞추지 못했다", false);
}

// 접근: lock on 한 물체를 카메라로 보면서 팔이 닿는 거리까지 천천히 다가간다 (연속 추종, Nav2 는 쓰지 않는다).
//   곧게 가는 길이 막혔으면 (박스·벽 — 닿으면 감점) 이 물체는 건너뛴다.
bool Recycler::approach_item(Detection& target, Look& view, Vector3& where, std::string& error) {
  set_phase("approach", "접근");
  if (!target.base) {
    error = "접근: 물체 위치를 모른다";
    return false;
  }
  where = *target.base;
  int pushes = 0;
  for (int detour = 0;; ++detour) {
    if (servo_approach(target, view, where, error)) return true;
    if (!blocked_ || stopping()) return false;
    // 막은 것이 박스면 그리퍼로 옆으로 밀어 길을 낸다 (최대 kMaxPushes 번). 박스가 아니거나 안 비켜지면 옆으로 비켜 간다
    std::optional<Detection> box;
    for (const auto& d : view.seen.objects) {
      if (d.category == "obstacle" && d.base && d.base->x < 0.55 && std::abs(d.base->y) < 0.25 && (!box || d.base->x < box->base->x)) box = d;
    }
    if (box && pushes < kMaxPushes) {
      ++pushes;
      --detour;  // 미는 것은 비켜 가기 횟수에 세지 않는다
      const double side = std::abs(box->base->y) > 0.03 ? (box->base->y > 0.0 ? 1.0 : -1.0)
                                                         : (side_clearance(true) >= side_clearance(false) ? 1.0 : -1.0);
      if (!push_box(*box, side, error)) return false;
      const auto goal = to_odom(where);
      if (!move_joints(kSearchPose, kGripOpen, error, 1.5)) return false;
      auto seen = look(error);
      if (!seen) return false;
      view = std::move(*seen);
      const auto again = goal ? to_base(*goal) : std::nullopt;
      std::optional<Detection> found;
      for (const auto& d : view.seen.objects) {
        if (d.category != category_ || !d.base || !again) continue;
        const double distance = std::hypot(d.base->x - again->x, d.base->y - again->y);
        if (distance < 0.25 && (!found || distance < std::hypot(found->base->x - again->x, found->base->y - again->y))) found = d;
      }
      if (!found) {
        error = "박스를 민 뒤 그 물체를 다시 못 찾았다";
        return false;
      }
      target = *found;
      where = *target.base;
      continue;
    }
    if (detour >= kMaxDetours) return false;
    // 곧게 가는 길이 막혔다 (박스 등, 닿으면 감점): 라이다로 넓은 쪽을 골라 옆으로 비켜 간 뒤, 그 물체 쪽을 다시 보고 lock on
    const auto goal = to_odom(where);
    if (!goal) return false;
    const double left = side_clearance(true), right = side_clearance(false);
    const double side = left >= right ? 1.0 : -1.0;
    set_phase("approach", std::string("앞이 막혔다 → ") + (side > 0 ? "왼쪽" : "오른쪽") + "으로 비켜 간다 (" + std::to_string(detour + 1) + "번째)");
    std::string ignore;
    if (!move_base(0.0, 70.0 * side, false, error)) return false;
    (void)move_base(kDetourStep, 0.0, false, ignore);  // 충돌 감시를 받는다 (막히면 간 만큼만)
    const auto here = to_base(*goal);
    if (!here) return false;
    if (!move_base(0.0, std::atan2(here->y, here->x + kArmYawX) / kDeg, false, error)) return false;
    if (!move_joints(kSearchPose, kGripOpen, error, 1.5)) return false;
    auto seen = look(error);
    if (!seen) return false;
    view = std::move(*seen);
    const auto again = to_base(*goal);
    std::optional<Detection> found;
    for (const auto& d : view.seen.objects) {  // 같은 물체 = 기억한 자리에서 가장 가까운 그 종류 (25 cm 안)
      if (d.category != category_ || !d.base || !again) continue;
      const double distance = std::hypot(d.base->x - again->x, d.base->y - again->y);
      if (distance < 0.25 && (!found || distance < std::hypot(found->base->x - again->x, found->base->y - again->y))) found = d;
    }
    if (!found) {
      error = "비켜 간 뒤 그 물체를 다시 못 찾았다";
      return false;
    }
    target = *found;
    where = *target.base;
  }
}

// 물체(base_link) 앞 standoff 만큼 떨어진 자리로 Nav2, 물체 쪽을 보고 선다 (벽을 돌아간다)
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
  const double heading = std::atan2(p.y - t.translation.y, p.x - t.translation.x);
  return navigate_to(p.x - standoff * std::cos(heading), p.y - standoff * std::sin(heading), heading, error);
}

// 지도 좌표 (x, y) 로 Nav2. yaw 가 없으면 가는 방향으로 선다
bool Recycler::navigate_to(double x, double y, std::optional<double> yaw, std::string& error) {
  double heading = 0.0;
  if (yaw) {
    heading = *yaw;
  } else {
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
      heading = std::atan2(y - t.translation.y, x - t.translation.x);
    } catch (const std::exception& e) {
      error = std::string("Nav2: map TF 없음: ") + e.what();
      return false;
    }
  }
  srf::msgs::nav2::NavigateToPoseGoal goal;
  goal.pose.header.frame_id = "map";
  goal.pose.header.stamp = now();
  goal.pose.pose.position = srf::msgs::Point{x, y, 0.0};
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
    if (stopping() || now() - started > 60.0) {
      try {
        (void)handle->cancel();
      } catch (const std::exception&) {
      }
      if (!stopping()) error = "Nav2: 60 s 안에 못 갔다";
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

// 박스(분리수거 대상 아닌 골판지 상자)를 그리퍼로 옆으로 쓸어 민다: 그리퍼를 닫고 박스 옆으로 내려가 박스 높이 중간에서
//   반대쪽(side: +1 왼쪽 · -1 오른쪽)으로 쓸고 다시 든다. box.base 는 박스 앞면 (추적기).
bool Recycler::push_box(const Detection& box, double side, std::string& error) {
  const double x = box.base->x + 0.04;                     // 앞면에서 4 cm 안쪽 (박스를 걸고 민다)
  const double from = box.base->y - side * 0.17, to = box.base->y + side * 0.20;
  // 박스(20.5 cm)는 팔이 넘어갈 수 없을 만큼 높다 → 위로 넘지 않고 박스 옆 낮은 곳으로 바로 내려가 옆으로 쓴다
  const double low = kBoxHeight * 0.4;
  const std::vector<double> pitches{20.0, 10.0, 0.0, 30.0, 40.0, 50.0};
  set_phase("push_box", std::string("박스가 길을 막았다 → 그리퍼로 ") + (side > 0 ? "왼쪽" : "오른쪽") + "으로 민다");
  if (!grip(kGripClosed, error)) return false;
  if (!move_pose({x - 0.06, from, low}, pitches, -1.0, error)) return false;  // 박스 옆, 앞면보다 조금 앞
  if (!move_pose({x, from, low}, pitches, -1.0, error)) return false;
  if (!move_pose({x, to, low}, pitches, -1.0, error, 0.5)) return false;
  return move_pose({x - 0.06, to, low}, pitches, -1.0, error);
}

// 옆(왼쪽 +60~120° · 오른쪽 -60~-120°) 라이다 최소 거리 — 비켜 갈 쪽을 고른다
double Recycler::side_clearance(bool left) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_seen_ || scan_.angle_increment == 0.0) return 0.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
    double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
    angle = std::atan2(std::sin(angle), std::cos(angle)) * (left ? 1.0 : -1.0);
    const double r = scan_.ranges[i];
    if (angle >= 60.0 * kDeg && angle <= 120.0 * kDeg && std::isfinite(r) && r > scan_.range_min) best = std::min(best, static_cast<double>(r));
  }
  return best;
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
    locked_track_ = target.track;
    if (target.base) {
      where = *target.base;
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
      if (twist.linear.x > 0.0 && front_clearance() < kFrontStop) {  // 박스 등 (닿으면 감점)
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
    const double length = std::clamp(target.size[0], 0.06, 0.20);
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
  (void)view;
  const double length = std::clamp(target.size[1], 0.0, 0.20);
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
      // 같은 물체 = 처음 잰 자리에서 가장 가까운 그 종류 (6 cm 안), 이 영상에서 실제로 검출된 것만
      std::optional<Detection> near;
      for (const auto& d : seen->seen.objects) {
        if (d.category != category_ || !d.detected || !d.base) continue;
        if (!near || std::hypot(d.base->x - where.x, d.base->y - where.y) < std::hypot(near->base->x - where.x, near->base->y - where.y)) near = d;
      }
      if (near) {
        if (const auto& at = near->base; at && std::hypot(at->x - where.x, at->y - where.y) < 0.06) {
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
  for (const auto& d : seen->seen.objects) {
    if (d.category != category_ || !d.detected) continue;
    const auto& at = d.base;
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
      const auto at = bin->base;  // 앞면 (추적기: 가까운 쪽 20 백분위)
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
    const double rim = bin->size[1] > 0.0 ? front.z + bin->size[1] / 2 : front.z + 0.08;  // 보이는 앞면 가운데 + 반 높이 = 테두리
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

// 추적기(object_tracker)가 지금 이후에 찍힌 영상을 처리한 결과를 기다린다 (움직이는 도중·이전 영상으로 판단하지 않게).
//   물체마다 지금 base_link 위치 · 크기 · 지금 카메라 자세로 예측한 화면 상자를 받는다.
std::optional<Recycler::Look> Recycler::look(std::string& error) {
  const double after = now();
  const double give_up = after + 2.0;
  std::string text;
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (tracked_frame_stamp_ >= after) {
        text = tracked_;
        break;
      }
    }
    if (now() > give_up) {
      error = "추적기: 2 s 동안 새 영상 결과가 없다 (검출기 서버·카메라 확인)";
      return std::nullopt;
    }
    if (!wait(0.005)) {
      error = "중지";
      return std::nullopt;
    }
  }
  const auto json = srf::Json::parse(text);
  if (!json) {
    error = "추적기 결과가 JSON 이 아니다";
    return std::nullopt;
  }
  const srf::Json& j = *json;
  Look out;
  for (const auto& t : j["tracks"].as_array()) {
    const auto& box = t["bbox"].as_array();
    if (box.size() != 4) continue;  // 카메라 뒤
    const double cx = (box[0].as_double() + box[2].as_double()) / 2, cy = (box[1].as_double() + box[3].as_double()) / 2;
    if (cx < 0.0 || cx > 1000.0 || cy < 0.0 || cy > 1000.0) continue;  // 지금 화면 밖
    const bool detected = t["detected"].as_bool(false);
    if (!detected && t["age"].as_double(1e9) > 2.0) continue;  // 오래 못 본 것은 지금 본 것으로 치지 않는다
    Detection d;
    d.category = t["category"].as_string();
    d.label = t["label"].as_string();
    d.bbox = {box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()};
    d.track = static_cast<int>(t["id"].as_int());
    d.detected = detected;
    const auto& b = t["base"].as_array();
    if (b.size() == 3) d.base = Vector3{b[0].as_double(), b[1].as_double(), b[2].as_double()};
    const auto& size = t["size"].as_array();
    if (size.size() == 2) d.size = {size[0].as_double(), size[1].as_double()};
    out.seen.objects.push_back(std::move(d));
  }
  for (const auto& t : j["tags"].as_array()) {
    recycler::Tag tag;
    tag.id = static_cast<int>(t["id"].as_int(-1));
    const auto& box = t["bbox"].as_array();
    if (box.size() == 4) tag.bbox = {box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()};
    const auto& c = t["center"].as_array();
    if (c.size() == 2) tag.center = {c[0].as_double(), c[1].as_double()};
    out.seen.tags.push_back(tag);
  }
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

bool Recycler::move_preset(const std::string& preset, std::string& error) {
  srf::msgs::moveit::MoveGroupGoal request;
  request.preset = preset;
  auto handle = move_->send_goal(request);
  srf::ActionResult result{srf::GoalStatus::Accepted, {}};
  while ((result = handle->result(0.05)).status == srf::GoalStatus::Accepted) {
    if (stopping()) {
      (void)handle->cancel();
      error = "중지";
      return false;
    }
  }
  const auto* r = std::any_cast<srf::msgs::moveit::MoveGroupResult>(&result.result);
  if (result.status != srf::GoalStatus::Succeeded || r == nullptr || r->error_code != srf::msgs::moveit::MoveGroupResult::NONE) {
    error = "팔 " + preset + ": " + (r != nullptr ? r->error_msg : std::string("MoveIt 실패"));
    return false;
  }
  return true;
}

bool Recycler::grip(double width, std::string& error) { return move_joints(joints(), width, error, 1.5); }

// 직진(meters, - = 뒤로) 또는 제자리 회전(degrees, + = 왼쪽). odom 으로 잰다.
//   close_range: 물체·회수통 바로 앞 → cmd_vel_recycle (충돌 감시가 닿으려는 대상을 막지 않게) + 아주 느리게, 라이다 앞 10 cm 면 멈춘다
//   아니면 cmd_vel_nav (충돌 감시를 받는다)
bool Recycler::move_base(double meters, double degrees, bool close_range, std::string& error, double turn_speed) {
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
  const double max_angular = turn_speed > 0.0 ? turn_speed : close_range ? 0.3 : 0.6;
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
  out["locked_track"] = static_cast<std::int64_t>(locked_track_.load());  // 지금 lock on 한 추적 번호 (0 = 없음) — viz 가 강조한다
  out["placed"] = static_cast<std::int64_t>(placed_);
  out["time"] = now();
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}


}  // namespace srf_recycling_ws
