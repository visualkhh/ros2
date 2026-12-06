#include "recycler.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <thread>
#include <utility>

#include "recycle_codec.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/http.hpp"

namespace srf_recycling_ws {

using recycler::Detection;
using srf::msgs::Vector3;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;

// ---- 팔 (OpenMANIPULATOR-X, rad) ----
// 찾기·운반 자세: 팔을 높이 들고 손목 카메라로 앞 바닥을 본다. joint1 = 좌우 (+왼쪽), joint4 = 숙임 (+아래)
constexpr std::array<double, 4> kSearchPose{0.0, -1.0, 0.3, 0.7};
constexpr double kNearTilt = 0.5;      // 발밑을 볼 때 고개를 더 숙이는 만큼 (rad)
constexpr double kViewOverlap = 10.0;  // 찾을 때 이웃 화면끼리 겹치는 각도 (deg)
constexpr double kPanLimit = 1.4;
constexpr double kTiltMin = -1.0, kTiltMax = 2.0;  // joint4 (공식 범위 -1.79~2.04 안쪽)
constexpr double kGripOpen = 0.019;   // 그리퍼 최대 열림 (m)
constexpr double kGripClosed = -0.010;  // 닫기 = URDF 하한 끝까지 (물체가 있으면 그 폭에서 멈춘다 — 0 은 약 5.5 cm 라 캔에도 안 닿는다)
constexpr const char* kDepthFrame = "camera_depth_optical_frame";  // D435 depth = 왼쪽 IR 센서 (RGB 에서 15 mm 옆)
constexpr double kPiRangeGain = 0.85;    // Pi 바닥 투영 거리 보정 (시뮬레이터 실측): r' = (r + 오프셋) / 이득
constexpr double kPiRangeOffset = 0.02;
constexpr double kCarrySpeed = 0.4;   // 물체를 쥔 동안 팔 속도 비율 — 최대 속도(4.8 rad/s)로 휘두르면 손가락 사이에서 빠져 날아간다 (물리 시험)
constexpr double kGripHoldCurrent = 0.075;  // 그리퍼 전류 (A) 이보다 낮으면 누르는 것이 없다 (시뮬레이터: 빈손 0.05 · 쥠 ~0.11). 실기는 쥘 때·빈손을 재서 맞춘다
constexpr double kEmptyGrip = -0.008;  // 닫은 뒤 그리퍼 관절이 이보다 작으면 끝까지 닫혔다 = 쥔 것이 없다 (m)
constexpr double kArmYawX = 0.08;     // joint1 축이 base_link 뒤 0.08 m (도구 방향 yaw = atan2(y, x + 0.08))

// ---- 거리 (base_link, m) ----
constexpr double kPickX = 0.20;       // 물체 중심이 이 거리면 팔이 바닥까지 닿는다 (0.25 m 바닥은 joint3 한계 밖)
constexpr double kGraspMaxX = 0.23;   // 바닥 물체를 잡을 수 있는 가장 먼 손끝 거리
constexpr double kPickMinX = 0.12;    // 너무 가까우면 팔이 몸에 걸린다 → 물러난다
constexpr double kPickMaxY = 0.10;    // 옆으로 이보다 벗어나면 몸을 돌려 맞춘다
constexpr double kBinStop = 0.17;       // 회수통 앞면이 이 거리면 멈춰 넣는다
constexpr double kStageDistance = 0.45;  // 회수통 앞면에서 대기 자리까지 (Nav2 로 간다)
constexpr double kStageClearance = 0.18; // 대기 자리 둘레가 지도에서 비어 있어야 하는 반경 (몸 반폭 0.14 + 여유)
constexpr double kItemRadius = 0.033; // 물품: 깊이 보이는 면 → 중심
constexpr double kAngleConfidence = 0.5;  // 검출기 긴 축 각도를 믿는 확신 (cos 2θ·sin 2θ 크기)
constexpr double kLyingAxisZ = 0.025;     // 누운 물품 긴 축 높이 (반지름쯤, m)
constexpr double kFuseTolerance = 0.05; // 깊이 위치가 바운딩 박스 바닥 위치와 이보다 어긋나면 상자를 믿는다 (m)
constexpr double kSkipRadius = 0.20;  // 넘긴 물체와 같은 자리로 보는 거리
constexpr int kMaxSkips = 2;           // 한 물체를 이만큼 넘기면 이 미션에서는 그만
constexpr double kRetryMove = 0.30;    // 넘긴 자리에서 이만큼 떠나면 (다른 방향에서) 다시 해 본다
constexpr double kBinRadius = 0.30;
constexpr double kWrongBinRadius = 0.18;  // 틀린 통과 같은 통으로 보는 거리 — 회수통은 50 cm 사이로 붙어 있어 0.30 이면 바로 옆 맞는 통까지 틀린 통으로 뺐다   // 같은 회수통으로 보는 거리
constexpr double kBinMemoryRadius = 0.18;  // 기억한 회수통 자리 (오차 ~15 cm) 에서 이 안의 물체는 통 안 (통 반대각 16 cm + 약간) — 넣어 둔 것을 다시 집지 않게
constexpr double kBinInside = 0.13;     // 회수통 안쪽 가운데에서 이 안이면 회수통 안 물체 (24.5×16 cm — 바로 옆에 선 물체는 대상)
constexpr double kMemoryGate = 0.15;    // 기억: 같은 물체로 보는 바닥 거리 (odom)
constexpr double kItemClearRadius = 0.10; // Nav2 스캔에서 기억한 물품 둘레를 지우는 반경
constexpr double kBoxClearRadius = 0.25;  // 기억한 박스 가운데 둘레를 지우는 반경 (박스 20×30 cm — 모서리까지 0.18 m + 여유)
constexpr double kBoxGate = 0.25;       // 박스 기억: 같은 박스로 보는 거리 · 막은 라이다 점 (박스 겉면) 이 그 박스인가 (가운데에서 모서리까지 0.18 m)
constexpr double kBinDepth = 0.08;      // 앞면 → 안쪽 가운데 (깊이 16 cm 의 반)
constexpr double kBinOuterDepth = 0.195; // 회수통 바깥 깊이 (앞 턱 ~ 뒷벽)
constexpr double kFrontStop = 0.24;   // 바로 앞 접근: 로봇이 지나갈 폭 안 라이다 점이 이보다 가까우면 전진하지 않는다 (몸 앞 끝 ~0.14 + 10 cm)
constexpr double kCorridor = 0.16;    // 로봇이 지나갈 폭의 절반 (몸 반폭 0.14 + 2 cm)
constexpr double kHeldMargin = 0.12;  // 쥔 물체 (그리퍼 끝 둘레) 를 라이다 판단에서 빼는 반경 (물품 길이의 반쯤 + 흔들림)
constexpr double kArmMargin = 0.06;   // 라이다 점이 팔 링크 선분에서 이 안이면 자기 팔이다
constexpr double kItemMaxSize = 0.25;   // 물품 실제 크기 위 끝 (m) — 넘으면 박스를 잘못 본 것
constexpr double kBodyFront = 0.069;    // 몸 앞 끝 (base_link x)
constexpr double kDeckTop = 0.094;      // 로봇 상판 윗면 높이 (몸 상자 0.094)
constexpr double kDeckMinZ = 0.08;      // 이보다 높으면 로봇 상판 위 (몸 상자 윗면 0.094)
constexpr double kBodyHalfWidth = 0.133;
constexpr double kBodyRear = -0.197;    // 몸 뒤 끝 (base_link x) — 바퀴 축 뒤로 길다
constexpr double kRearStop = 0.05;      // 뒤로 갈 때 몸 뒤 끝과 뒤 라이다 점 사이가 이보다 좁으면 멈춘다
constexpr double kTargetMargin = 0.09; // 라이다 점이 대상 물체 중심에서 이 안이면 그 물체다 (반지름 + 여유)
constexpr double kTurnClear = 0.24;   // 제자리에서 돌려면 사방 라이다가 이보다 멀어야 한다 (몸 대각 반경 ~0.2 + 여유)

// ---- 추종 접근 ----
constexpr double kServoGain = 0.5;     // 한 영상에 화면 중앙까지의 몇 할을 맞추나
constexpr double kTurnGain = 1.2;      // 고개 각(rad) → 몸 회전 속도(rad/s)
constexpr int kServoMaxSteps = 150;   // 접근 걸음 상한 — 시간이 아니라 걸음으로 센다 (검출기 응답은 벽시계라 배속을 올리면 시뮬레이터 시간이 더 흐른다)
constexpr double kServoStep = 0.4;     // 추종 한 걸음 (s, 로봇 시간) — 움직이고 멈춘 뒤 다시 본다
constexpr int kMaxFailures = 6;        // 연달아 이만큼 못 집으면 미션을 멈춘다
constexpr int kServoLost = 3;          // 이만큼 연달아 못 보면 놓쳤다 (서서 다시 찍으면 같은 영상이다 — 더 기다려도 소용없다)
constexpr double kServoGateMeters = 0.12;  // 같은 물체로 보는 바닥 거리 (m)
constexpr double kBinGateMeters = 0.30;    // 회수통은 크고 앞면 자리가 흔들린다
constexpr int kBinBlindSteps = 40;         // 회수통이 안 보여도 기억한 자리로 가는 걸음 (연달아)
constexpr double kPiMountX = 0.073;        // Pi 카메라가 base_link 에서 앞으로 (URDF pi_mount_xyz)
constexpr double kBinHeight = 0.195;       // 회수통 높이 (실측 19.5 cm)
constexpr double kBinMargin = 0.25;        // 회수통에 다가갈 때 라이다에서 빼는 앞면 둘레 (m)
constexpr double kNearGripper = 0.15;      // 그리퍼 끝에서 이 안의 검출은 무시한다 (쥔 물체·손목에 비친 그리퍼 — 바닥 대상이 아니다)
constexpr std::size_t kObservedMax = 8;
constexpr double kSweepSpeed = 0.5;     // 연속 훑기 팔 속도 비율 (손목 영상 ~8 장/s 가 화각을 겹쳐 덮게)
constexpr int kMaxRecalls = 6;          // 찾기 한 번에 기억한 곳으로 가는 횟수 (헛것을 계속 기억하면 돌고 돈다)  // 관측 큐 (미션 스레드가 비우기 전까지)
constexpr int kMissesToForget = 3;      // 보일 자리인데 연달아 이만큼 안 보이면 지운다 (관측이 잦아져 2 → 3)
constexpr double kStaleMove = 0.50;       // 찍은 때 → 결과 받은 때 몸이 이만큼 (m) 넘게 움직였으면 버린다 — 찍은 때 자세를 돌려받아 보정하므로 넉넉히 (비동기 관측: 움직이며 본다)
constexpr double kStaleYaw = 30.0 * kDeg;    // 같은 뜻, 회전 (rad). 그 이상은 TF 시각 어긋남이 커질 수 있어 버린다
constexpr double kImageGate = 120.0;   // 같은 물체로 보는 화면 거리 (기억한 자리를 비춘 점에서, 0~1000)
constexpr double kServoGate = 250.0;   // 같은 물체로 보는 화면 거리 (0~1000)

// ---- 막혔을 때 · 다시 ----
constexpr double kPushSpot = 0.15;       // 같은 자리 밀기로 보는 거리 (m, 지도)
constexpr int kMaxSameSpotPushes = 2;   // 같은 자리를 이만큼 밀었는데 또 막히면 박스가 아니다
constexpr int kBoxConfirmSeen = 2;      // 이만큼 본 박스 기억만 "막은 점 = 박스" 판단에 쓴다
constexpr int kMaxPushes = 2;          // 길을 막은 박스를 그리퍼로 밀어 보는 횟수
constexpr int kMaxDetours = 2;         // 옆으로 비켜 가 보는 횟수
constexpr double kDetourStep = 0.30;   // 비켜 갈 때 가는 거리 (m)
constexpr double kBoxHeight = 0.205;   // 박스 높이 (m, 실측 20.5 cm)
constexpr double kAlignSpotTolerance = 0.03;  // 정렬 자리: Nav2 도착 뒤 이보다 멀면 직접 맞춘다 (m)
constexpr int kMaxRepositions = 2;      // 정렬: 물체 축 위로 돌아가 서 보는 횟수
constexpr int kMaxNudges = 2;           // 정렬: 팔로 끝을 밀어 돌려 보는 횟수 (그 뒤 돌아가 선다)
constexpr double kAxisStandoff = 0.40;  // 축 위로 돌아가 설 때 물체 가운데에서 (m) — 몸이 돌아도 물체에 닿지 않게
constexpr double kElongated = 1.6;     // 발자국 긴 축/짧은 축 이 이상이면 누운 것 (방향이 맞아야 집힌다)
constexpr double kJawOpening = 0.065;  // 그리퍼 손가락이 벌어지는 폭 (최대 70 mm, 여유를 뺐다)
constexpr int kMaxAttempts = 5;         // 한 물체를 다시 집어 보는 횟수 (벽에 붙은 것은 몇 번 접근해야 닿는다 — 4 → 5)
constexpr double kStandingTop = 0.08;     // 윗면이 이보다 높으면 서 있는 물체 (누운 것은 지름·두께 ~5 cm)
constexpr double kGraspBelowTop = 0.04; // 서 있는 물체는 윗면에서 이만큼 아래를 쥔다
constexpr double kVlaAgree = 0.03;      // VLA 제안 손끝이 계산한 집기 자리와 이 안이면 쓴다
constexpr double kVlaTimeout = 5.0;     // VLA 서버 답 기다림 (s) — VLM 특징을 뽑느라 느리다
constexpr double kStandingGraspMax = 0.12;  // 서 있는 것을 쥐는 높이 위 끝

// ---- 둘러볼 자리 ----
constexpr double kSpotSpacing = 0.6;   // 지도 격자 (m)
constexpr double kSpotClearance = 0.25;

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
  nav_ = std::make_unique<NavClient>(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION);
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  pi_subscription_ = subscribe<srf::msgs::Image>(options_.pi_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    pi_ = m;
    pi_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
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
        if (i < m.effort.size()) gripper_current_ = m.effort[i];  // 그리퍼 모터 전류 (A) — 물체를 누르고 있으면 높다
      }
    }
  });
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
    scan_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
    map_seen_ = true;
  }, srf::QOS_LATCHED);
  server_ = std::make_unique<Server>(
      context, "recycle", [this](srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) { return run(handle); },
      [this](const srf::msgs::String& goal) {
        // 한 번에 하나. 단 "처음위치로" 는 하던 미션을 멈추게 하고 받는다 (멈춘 뒤 출발 자리로 간다)
        if (recycler::is_home_command(goal.data)) {
          if (running_.load()) emergency_stop();
          return true;
        }
        return !running_.load();
      });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("recycle/stop", [this](const srf::msgs::TriggerRequest&) {
    if (!running_.load()) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    emergency_stop();
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  publish_status("idle");
  {
    // 두 카메라의 방향·화각 (viz 가 TF·URDF 로 구한 카메라 자리에서 지도엔 부채꼴, 3D 엔 사각뿔로 그린다). 세로 화각 = 영상 비율 (RealSense 16:9, Pi 4:3)
    const auto vfov = [](double hfov_deg, double aspect) { return 2.0 * std::atan(std::tan(hfov_deg * kDeg / 2.0) * aspect) / kDeg; };
    srf::Json cameras = srf::Json::array();
    const auto add = [&](const char* name, const std::string& frame, double hfov_deg, double aspect, double range_m) {
      srf::Json c = srf::Json::object();
      c["name"] = name;
      c["frame"] = frame;
      c["hfov_deg"] = hfov_deg;
      c["vfov_deg"] = vfov(hfov_deg, aspect);
      c["range_m"] = range_m;
      cameras.push(c);
    };
    add("RealSense", options_.camera_frame, options_.camera.color_hfov_deg, 9.0 / 16.0, 1.6);
    add("Pi", options_.pi_frame, options_.pi_hfov_deg, 3.0 / 4.0, 1.6);
    srf::Json out = srf::Json::object();
    out["cameras"] = cameras;
    publish<srf::msgs::String>("camera/fov", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
  }
  logger().info("Recycler: ready (action=recycle, service=recycle/stop, topic=recycle/status|seen, detect=%s)",
                options_.detect_url.c_str());
}

Recycler::~Recycler() {
  emergency_stop();
  stop_observer();
  server_.reset();
  shutdown();
}

// ---------------------------------------------------------------------------
// 미션
// ---------------------------------------------------------------------------

// 출발 자리로 돌아가 팔을 접는다. 못 가면 (구석·박스) 틈을 내고 다시 — 3번까지 (navigate_to 가 박스는 밀고, 구석이면 앞뒤 넓은 쪽으로 나간다)
bool Recycler::return_home(std::string& error) {
  (void)move_joints(kSearchPose, -1.0, error);
  bool home = false;
  if (!start_) {
    error = "출발 자리를 모른다 (미션을 한 번도 시작하지 않았다)";
  } else {
    set_focus("home", "출발 자리 (지도 " + fixed((*start_)[0]) + "," + fixed((*start_)[1]) + ")", std::nullopt);
    set_phase("return", "출발 자리로 돌아간다");
    for (int k = 0; k < 5 && !home && !stopping(); ++k) {
      home = navigate_to((*start_)[0], (*start_)[1], (*start_)[2], error);
      if (!home) {
        logger().info("Recycler: [return] %d번째 실패: %s", k + 1, error.c_str());
        // 회수통·벽 옆에서 Nav2 가 "제자리 회전에 몸이 벽에 닿는다" 로 못 도는 자리: 몸으로 트인 쪽으로 조금 빠져나와 (뒤 → 안 되면 앞) 다시 계획한다
        std::string ignore;
        if (!move_base(-jitter(0.15, 0.30), 0.0, true, ignore)) (void)move_base(jitter(0.15, 0.30), 0.0, true, ignore);
      }
    }
    if (!home && !stopping()) logger().warn("Recycler: 복귀 실패: %s", error.c_str());
  }
  std::string ignore;
  (void)move_preset("stow", ignore);
  return home;
}

// "처음위치로": 하던 미션을 멈추고 (접수할 때 멈췄다) 그것이 끝나기를 기다린 뒤 출발 자리로 간다
srf::msgs::String Recycler::go_home(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) {
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(20);
  while (running_.load() && std::chrono::steady_clock::now() < give_up) std::this_thread::sleep_for(std::chrono::milliseconds(20));
  if (running_.load()) return result_json(false, "home", 0, "하던 미션이 멈추지 않는다");
  running_.store(true);
  stop_.store(false);
  handle_ = &handle;
  goal_id_ = handle.goal_id();
  category_ = "home";
  kind_.clear();
  publish_status("running");
  logger().info("Recycler: 처음 위치로 (%s)", goal_id_.c_str());
  std::string error;
  const bool ok = return_home(error);
  const bool stopped = stopping();
  stop_base();
  handle_ = nullptr;
  running_.store(false);
  publish_status(stopped ? "stopped" : ok ? "done" : "failed");
  return result_json(ok, "home", 0, ok ? std::string{} : stopped ? std::string("중지") : error);
}

srf::msgs::String Recycler::run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) {
  if (recycler::is_home_command(handle.goal().data)) return go_home(handle);
  const auto category = recycler::category_of_command(handle.goal().data);
  if (!category) {
    return result_json(false, "", 0, "할 수 있는 명령은 캔·종이·페트 분리수거뿐이다: \"" + handle.goal().data + "\"");
  }
  running_.store(true);
  stop_.store(false);
  handle_ = &handle;
  start_observer();
  category_ = *category;  // 명령: can · pet · paper · all (세 종류 모두)
  kind_ = category_ == "all" ? std::string{} : category_;  // 지금 다루는 물체의 종류 (all 이면 집을 물체를 고를 때 정해진다)
  goal_id_ = handle.goal_id();
  placed_ = 0;
  skipped_.clear();
  memory_.clear();
  known_bins_.clear();
  bins_by_wrist_.clear();
  bin_yaw_.clear();
  confirmed_bins_.clear();
  boxes_.clear();
  pushed_at_.clear();
  wrong_bins_.clear();
  visited_spots_.clear();
  start_.reset();
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    holding_.clear();
    focus_kind_.clear();
    focus_label_.clear();
    focus_at_.reset();
  }
  try {  // 출발 자리 (지도) — 다 끝나면 돌아온다
    const auto t = tf_buffer_.lookup_transform("map", "base_link").transform;
    start_ = std::array<double, 3>{t.translation.x, t.translation.y, srf::tfmath::yaw_of(t.rotation)};
    visited_spots_.push_back(srf::msgs::Point{t.translation.x, t.translation.y, 0.0});
  } catch (const std::exception&) {
  }
  const unsigned seed = std::random_device{}();
  rng_.seed(seed);
  publish_status("running");
  logger().info("Recycler: 시작 %s (%s) 무작위 씨앗 %u", category_.c_str(), goal_id_.c_str(), seed);

  std::string error;
  bool ok = true;
  int failures = 0;
  bool revisited = false;
  while (!stopping()) {
    Look view;
    set_phase("search", (category_ == "all" ? std::string("캔·페트·종이") : category_) + " 찾기");
    auto target = find(category_, view, error);
    if (target) kind_ = target->category;  // 이 물체를 넣을 회수통 종류
    if (!target) {
      if (!stopping() && !error.empty()) ok = false;
      // 넘긴 물체가 남았으면 한 번 더: 지금 자리(다른 방향)에서 다시 해 본다
      if (ok && !stopping() && !skipped_.empty() && !revisited) {
        revisited = true;
        set_phase("retry", "넘긴 물체 " + std::to_string(skipped_.size()) + "개를 다른 방향에서 다시");
        skipped_.clear();
        failures = 0;
        continue;
      }
      break;  // 더 찾을 것이 없다 (또는 실패)
    }
    Vector3 where = *target->base;
    bool picked = false;
    for (int attempt = 1; attempt <= kMaxAttempts && !picked && !stopping(); ++attempt) {
      error.clear();
      attempt_ = attempt;
      if (attempt > 1) {  // 다시: 그 자리를 다시 본다 — 가까이 있으니 찾기 자세에서 고개를 그쪽으로 숙인다
        Joints pose = kSearchPose;
        if (const auto here = to_base(*to_map(where))) {
          pose[0] = std::atan2(here->y, here->x + kArmYawX);
          if (here->x < 0.4) pose[3] = std::min(kTiltMax, kSearchPose[3] + 0.5);
        }
        if (!move_joints(pose, kGripOpen, error, 1.5)) continue;
        auto seen = look(error);
        if (!seen) continue;
        view = std::move(*seen);
        std::optional<Detection> again;
        const auto here = to_base(*to_map(where));
        for (const auto& d : view.seen.objects) {
          if (d.category != kind_ || !d.base || !here) continue;
          if (!again || std::hypot(d.base->x - here->x, d.base->y - here->y) < std::hypot(again->base->x - here->x, again->base->y - here->y)) again = d;
        }
        if (!again) {
          error = "다시 볼 때 물체가 안 보인다";
          break;
        }
        target = again;
      }
      if (on_body(where)) {  // 로봇 상판에 떨어진 것: 다가갈 수 없다 → 그 자리에서 팔로 집는다
        if (!pick_from_deck(*target, where, error)) {
          logger().info("Recycler: %d번째 시도 실패 (상판): %s", attempt, error.c_str());
          set_phase("retry", error);
          continue;
        }
        picked = still_holding(error);
        dropped_ = false;
        if (picked) {
          std::lock_guard<std::mutex> lock(status_mutex_);
          holding_ = target->category + "/" + target->label;
        }
        continue;
      }
      if (!approach_item(*target, view, where, error) || !align_item(*target, view, where, error) ||
          !pick_item(*target, view, where, error)) {
        logger().info("Recycler: %d번째 시도 실패: %s", attempt, error.c_str());
        set_phase("retry", error);
        if (blocked_ || in_bin_) break;  // 길이 막혀 못 갔다 · 회수통에 든 것이었다: 이 물체는 넘긴다
        continue;
      }
      picked = verify_pick(where, error);
      if (picked) {
        if (const auto odom = to_map(where)) forget(*odom);
      }
      if (!picked) set_phase("retry", error);
    }
    if (stopping()) break;
    if (!picked) {
      // 넘긴다: 이 자리에서는 다시 고르지 않는다 (다른 자리로 옮겨 다른 방향에서 보면 다시)
      if (const auto odom = to_map(where); const auto robot = to_map({0.0, 0.0, 0.0})) {
        if (odom) {
          auto same = std::find_if(skipped_.begin(), skipped_.end(),
                                   [&](const Skipped& s) { return std::hypot(s.at.x - odom->x, s.at.y - odom->y) < kSkipRadius; });
          if (same == skipped_.end()) same = skipped_.insert(skipped_.end(), Skipped{*odom, *robot, 0});
          same->at = *odom;
          same->from = *robot;
          ++same->times;
        }
      }
      // 못 집은 것은 넘긴 물체로 기억해 다시 고르지 않는다 → 찾기를 이어 간다 (회수통 안 물체를 잘못 쫓다 미션을 끝내지 않게).
      //   연달아 kMaxFailures 번이면 (계속 헛돌면) 멈춘다
      if (++failures >= kMaxFailures) {
        ok = false;
        error = "연달아 " + std::to_string(kMaxFailures) + "개를 집지 못했다: " + error;
        break;
      }
      continue;
    }
    failures = 0;
    if (!deliver(error)) {
      if (dropped_ && !stopping()) {  // 가다가 떨어뜨렸다: 미션을 끝내지 않고 다시 찾는다 (떨어진 물체도 다시 보인다)
        logger().info("Recycler: [drop] %s → 다시 찾는다", error.c_str());
        set_phase("dropped", error + " → 다시 찾는다");
        {
          std::lock_guard<std::mutex> lock(status_mutex_);
          holding_.clear();
        }
        (void)move_joints(kSearchPose, kGripOpen, error, 1.5);
        error.clear();
        continue;
      }
      ok = false;
      break;
    }
    ++placed_;
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      holding_.clear();
    }
    set_phase("placed", std::to_string(placed_) + "개 넣음");
  }
  stop_base();
  const bool stopped = stopping();
  if (!stopped) {  // 복귀: 출발 자리로, 팔을 접는다
    std::string tail_error;
    (void)return_home(tail_error);
  }
  stop_observer();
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

// 찾기 (폐루프): 화각만큼 돌고 → 멈춘 뒤 찍힌 영상을 검출기에 보내 → 답을 받고 → 다음 화각으로.
//   고개(joint1)로 가운데·왼쪽·오른쪽 한 화각씩 (≈ 반 바퀴) → 몸을 반 바퀴 돌려 나머지 반. 물체는 방향마다 발밑과 먼 곳 둘 다.
//   움직이는 동안에는 판단하지 않으므로 검출기 응답이 늦어도 (배속을 올려도) 결과가 같다. 다 봐도 없으면 안 둘러본 자리로 (Nav2).
std::optional<Detection> Recycler::find(const std::string& what, Look& view, std::string& error) {
  error.clear();
  const bool bin = what == "bin";
  const double step = (options_.camera.color_hfov_deg - kViewOverlap) * kDeg;  // 한 번에 돌 각도 (화각 - 겹침)
  const std::array<double, 3> pans{0.0, std::min(step, kPanLimit), -std::min(step, kPanLimit)};
  int pi_recalls = 0;
  while (!stopping()) {
    // 기억한 곳부터: 가 보고 있으면 바로 lock on, 없으면 지우고 다음 기억 (다 지우면 둘러보기)
    while (!bin && !stopping()) {
      const auto m = recall(what);
      if (!m) break;
      if (auto found = visit(*m, what, view, error)) return found;
      if (stopping()) return std::nullopt;
      forget(m->at);  // 가 봤는데 못 골랐다 (없다·못 갔다) — 같은 기억으로 헛돌지 않게
      error.clear();
    }
    if (!bin) {
      // 연속 훑기 (비동기 관측): 멈춰 서서 한 장씩 답을 기다리지 않는다. 고개를 발밑 → 왼쪽 끝 → 오른쪽 끝 → 가운데로 멈추지 않고 돌리고,
      //   몸도 반 바퀴 그대로 돈다. 그동안 관측 스레드가 손목·Pi 영상을 계속 보내고 (찍은 때 자세를 돌려받아) 지도 마커가 찬다.
      //   기억에 대상이 생기면 바로 그 자리로 (visit — 가서 lock on). 헛것이 계속 기억되면 같은 곳을 돌므로 찾기 한 번에 kMaxRecalls 번까지
      bool recalled_now = false;
      for (int half = 0; half < 2 && !recalled_now && !stopping(); ++half) {
        const std::array<std::pair<double, double>, 4> sweep{{{0.0, std::min(kTiltMax, kSearchPose[3] + kNearTilt)},
                                                              {kPanLimit, kSearchPose[3]},
                                                              {-kPanLimit, kSearchPose[3]},
                                                              {0.0, kSearchPose[3]}}};
        set_phase("search", half == 0 ? "고개로 훑는다 (멈추지 않고)" : "돌아서 나머지 반을 훑는다");
        for (const auto& [pan, tilt] : sweep) {
          Joints pose = kSearchPose;
          pose[0] = pan;
          pose[3] = tilt;
          if (!move_joints(pose, kGripOpen, error, kSweepSpeed)) return std::nullopt;
          absorb_observations();
          if (recall(what)) {
            recalled_now = true;
            break;
          }
        }
        if (recalled_now || half == 1) break;
        if (!turn_safely(180.0, error)) {
          if (stopping()) return std::nullopt;
          error.clear();
          break;  // 여기서는 돌 수 없다 → 다른 자리로
        }
        absorb_observations();
        recalled_now = static_cast<bool>(recall(what));
      }
      if (recalled_now && ++pi_recalls <= kMaxRecalls) continue;  // 기억한 곳으로 (맨 위 visit)
      const auto spot = next_spot();
      if (!spot) return std::nullopt;
      set_focus("spot", "안 둘러본 자리 (지도 " + fixed(spot->x) + "," + fixed(spot->y) + ")", std::nullopt);
      set_phase("search", "안 둘러본 자리로 " + fixed(spot->x) + "," + fixed(spot->y));
      std::string ignore;
      if (!navigate_to(spot->x, spot->y, std::nullopt, ignore) && stopping()) return std::nullopt;
      continue;  // 가는 동안 본 것도 기억에 들어갔다 → 맨 위 (기억한 곳부터)
    }
    bool recalled = false;  // 둘러보다 Pi 로 새 물체를 기억했다 → 기억한 곳부터 다시
    for (int half = 0; half < 2 && !recalled; ++half) {
      // 먼저 Pi 카메라 한 장 (팔을 안 움직인다): 몸 앞 발밑부터 멀리까지 낮게 정면을 본다 → 본 물체는 기억으로, 있으면 바로 그리 간다
      if (!bin) {
        std::string pi_error;
        if (const auto pi = look_pi(pi_error)) {
          publish_seen(*pi, std::nullopt);
          if (pi_recalls < 3 && recall(what)) {  // Pi 가 본 것을 손목으로 못 보는 헛것이면 같은 곳을 돌고 돈다 → 찾기 한 번에 3번까지
            ++pi_recalls;
            recalled = true;
            break;
          }
        }
      }
      // 손목 카메라: 방향마다 멀리 한 장. 발밑 (크게 숙임) 은 새 자리에서 정면 한 번만 — 발밑 영상은 70 % 가 빈 화면이었다 (Pi 가 정면 발밑을 본다)
      std::vector<std::pair<double, double>> views;
      if (!bin && half == 0) views.emplace_back(pans[0], std::min(kTiltMax, kSearchPose[3] + kNearTilt));
      for (const double pan : pans) views.emplace_back(pan, kSearchPose[3]);
      for (const auto& [pan, tilt] : views) {
        Joints pose = kSearchPose;
        pose[0] = pan;
        pose[3] = tilt;
        if (!move_joints(pose, bin ? -1.0 : kGripOpen, error, 1.5)) return std::nullopt;
        auto seen = look(error);  // 멈춘 뒤 찍힌 영상 → 검출기 답이 올 때까지 기다린다
        if (!seen) return std::nullopt;
        view = std::move(*seen);
        auto found = choose(what, view);
        {  // 진단: 이 화면에서 본 것 전부와 고른 것 (검출됐는데 왜 지나가는지 본다)
          std::string list;
          for (const auto& d : view.seen.objects) {
            list += " " + d.category + "/" + d.label + (d.base ? xyz(*d.base) : std::string("(3D 없음)"));
          }
          logger().info("Recycler: [look] %s 고개 %.2f,%.2f 검출%s → %s", what.c_str(), pose[0], pose[3], list.empty() ? " 없음" : list.c_str(),
                        found ? (found->label + xyz(*found->base)).c_str() : "고른 것 없음");
        }
        if (found) {
          publish_seen(view, found);
          set_focus(bin ? "bin" : "item", found->category + "/" + found->label, found->base);
          set_phase(bin ? "bin_found" : "found", found->category + "/" + found->label + " " + xyz(*found->base) + " " + map_text(*found->base));
          return found;
        }
        publish_seen(view, std::nullopt);
      }
      if (half == 1) break;
      if (!move_joints(kSearchPose, bin ? -1.0 : kGripOpen, error, 1.5)) return std::nullopt;
      if (!turn_safely(pans.size() * step / kDeg, error)) {  // 나머지 반 바퀴
        if (stopping()) return std::nullopt;
        error.clear();
        break;  // 여기서는 돌 수 없다 → 다른 자리로
      }
    }
    if (recalled) continue;
    const auto spot = next_spot();
    if (!spot) {
      if (bin) error = "트랙을 다 둘러봤는데 맞는 회수통이 없다";
      return std::nullopt;
    }
    set_focus("spot", "안 둘러본 자리 (지도 " + fixed(spot->x) + "," + fixed(spot->y) + ")", std::nullopt);
    set_phase(bin ? "bin_search" : "search", "안 둘러본 자리로 " + fixed(spot->x) + "," + fixed(spot->y));
    std::string ignore;
    if (!navigate_to(spot->x, spot->y, std::nullopt, ignore) && stopping()) return std::nullopt;
  }
  return std::nullopt;
}

// ---------------------------------------------------------------------------
// 물체 기억 (tracker)
// ---------------------------------------------------------------------------

// 물품치고 너무 크다: 캔·페트·종이팩은 길어야 20 cm — 깊이로 잰 실제 크기가 25 cm 를 넘으면 가까이서 본 박스 면을 물품으로 잘못 본 것
bool Recycler::too_big(const Detection& d) const {
  return (d.category == "can" || d.category == "pet" || d.category == "paper") && std::max(d.size[0], d.size[1]) > kItemMaxSize;
}

// 로봇 몸 위 (base_link: 몸 네모 -0.197~0.069 · ±0.133 + 여유) — 상판에 떨어진 물체·자기 몸은 대상도 기억도 아니다
bool Recycler::on_body(const Vector3& p) const { return p.x > kBodyRear - 0.02 && p.x < 0.09 && std::abs(p.y) < 0.16; }

// 이 검출이 아는 (태그로 확인한) 지금 종류 회수통 자리 둘레인가
bool Recycler::near_known_bin(const Detection& bin) const {
  const auto known = known_bins_.find(kind_);
  // 기억한 자리 (앞에서 확인했든 멀리서 태그로 배웠든) 둘레의 통은 맞는 통으로 바로 간다 — 넣기 전 앞에서 태그·이름표 다수·속 빈 통인지로
  //   다시 확인하니 기억이 틀려도 거기서 걸러진다 (매번 통을 하나씩 다시 찾아 확인하지 않게)
  if (known == known_bins_.end() || !bin.base) return false;
  const auto odom = to_map({bin.base->x + kBinDepth, bin.base->y, 0.0});  // 기억은 통 안쪽 가운데 — 앞면 + 깊이 반으로 맞춰 견준다
  const bool near = odom && std::hypot(odom->x - known->second.x, odom->y - known->second.y) < 0.35;
  if (near) const_cast<Recycler*>(this)->logger().info("Recycler: [bin] 기억한 %s 회수통 자리의 통 → 바로 그리로", kind_.c_str());
  return near;
}

// 회수통 상자 안 태그 번호: AprilTag 해독 (가까우면 된다) 먼저, 없으면 검출기가 본 태그 상자 (tag/30 등 — 멀리서도 보인다)
std::optional<int> Recycler::tag_of(const Look& view, const std::array<double, 4>& bbox) const {
  if (const auto tag = recycler::tag_in(view.seen.tags, bbox)) return tag;
  const double pad_x = (bbox[2] - bbox[0]) * 0.15, pad_y = (bbox[3] - bbox[1]) * 0.15;
  for (const auto& d : view.seen.objects) {
    if (d.category != "tag") continue;
    if (d.cx() < bbox[0] - pad_x || d.cx() > bbox[2] + pad_x || d.cy() < bbox[1] - pad_y || d.cy() > bbox[3] + pad_y) continue;
    try {
      return std::stoi(d.label);
    } catch (const std::exception&) {
    }
  }
  return std::nullopt;
}

void Recycler::remember(const Look& view) {
  // 회수통 종류: 회수통 상자 안에 태그가 보이면 (멀리서도 — 찾기 중 손목·Pi 카메라 어느 쪽이든) 종류 → 자리를 기억한다.
  //   그러면 넣을 때 회수통을 하나씩 들러 태그를 볼 필요 없이 맞는 통으로 바로 간다
  for (const auto& b : view.seen.objects) {
    if (b.category != "bin" || !b.base) continue;
    const auto tag = tag_of(view, b.bbox);
    if (!tag) continue;
    const std::string kind = recycler::category_of_tag(*tag);
    if (kind.empty()) continue;
    const double range = std::max(1e-6, std::hypot(b.base->x, b.base->y));
    const auto center = to_map({b.base->x + kBinDepth * b.base->x / range, b.base->y + kBinDepth * b.base->y / range, 0.0});
    if (!center) continue;
    const bool fresh = !known_bins_.count(kind);
    if (!view.pi) bins_by_wrist_.insert(kind);
    // Pi 는 깊이가 없어 바닥 투영이 거리에 비례해 틀린다 (−9 cm → 1.2 m 에서 −28 cm): 손목 깊이로 본 회수통은 덮지 않는다
    if (!confirmed_bins_.count(kind) && (fresh || range < 1.0) && !(view.pi && bins_by_wrist_.count(kind))) {
      // 진단: 갱신마다 지도 좌표·거리 (진실값 [truth] 의 bin 자리와 견준다 — 멀수록 얼마나 틀어지나)
      logger().info("Recycler: [memory] 회수통 %s 갱신 %s · 카메라에서 %.2f m · %s", kind.c_str(), map_text(to_base(*center).value_or(*b.base)).c_str(), range,
                    view.pi ? "Pi" : "손목");
      known_bins_[kind] = *center;
      bin_yaw_[kind] = yaw_in_map(std::atan2(b.base->y, b.base->x));
    }  // 가까이서 본 것이 더 정확하다 (확인한 자리는 덮지 않는다)
    if (fresh) logger().info("Recycler: [memory] 회수통 %s (태그 %d) odom %s — %s 카메라에서 %.2f m", kind.c_str(), *tag, xyz(*center).c_str(), view.pi ? "Pi" : "손목", range);
  }
  // 박스 기억: 박스 가운데 (odom). 검출의 3D 자리는 상자 가운데 화소를 역투영한 앞면 점 → 카메라 시선 방향으로 반 깊이 (보이는 폭의 반,
  //   박스 20×30 cm 라 0.10~0.15 m) 더 들어간 곳이 가운데. 지금 화면에 없어도 막은 라이다 점이 기억한 박스면 박스다
  const auto camera = view.frame.base_from_camera.translation;
  std::vector<bool> box_hit(boxes_.size(), false);
  for (const auto& b : view.seen.objects) {
    if ((b.category != "obstacle" && !too_big(b)) || !b.base || b.label == "gripper") continue;
    const double range = std::max(1e-6, std::hypot(b.base->x - camera.x, b.base->y - camera.y));
    const double half = b.size[0] > 0.0 ? std::clamp(b.size[0] * 0.5, 0.10, 0.15) : 0.10;  // Pi 는 깊이가 없어 크기 0 → 짧은 변의 반
    const auto odom = to_map({b.base->x + half * (b.base->x - camera.x) / range, b.base->y + half * (b.base->y - camera.y) / range, b.base->z});
    if (!odom) continue;
    auto same = std::find_if(boxes_.begin(), boxes_.end(), [&](const Box& k) { return std::hypot(k.at.x - odom->x, k.at.y - odom->y) < kBoxGate; });
    Box seen_box{*odom, 1, 0};
    seen_box.yaw = yaw_in_map(std::atan2(b.base->y - camera.y, b.base->x - camera.x));
    if (b.size[0] > 0.0) {  // 손목 깊이로 잰 보이는 폭·높이. 가운데 높이 = 높이의 반
      seen_box.scale = {2.0 * half, std::clamp(b.size[0], 0.10, 0.40), std::clamp(b.size[1], 0.05, 0.50)};
    }
    seen_box.at.z = seen_box.scale.z / 2.0;
    if (same == boxes_.end()) {
      seen_box.id = next_id_++;
      boxes_.push_back(seen_box);
      box_hit.push_back(true);
      logger().info("Recycler: [memory] 박스 가운데 odom %s %s (기억 %zu)", xyz(*odom).c_str(), map_text(to_base(*odom).value_or(*b.base)).c_str(), boxes_.size());
    } else {
      same->at = seen_box.at;
      if (b.size[0] > 0.0) same->scale = seen_box.scale;  // Pi (크기 없음) 로 본 것은 크기를 덮지 않는다
      same->at.z = same->scale.z / 2.0;
      ++same->seen;
      same->misses = 0;
      box_hit[static_cast<std::size_t>(same - boxes_.begin())] = true;
    }
  }
  // 보일 자리 (화면 안, 카메라에서 0.3~2.0 m — 박스는 커서 멀리서도 보인다) 인데 안 보였다 → 놓친 횟수. 연달아 2번이면 지운다 (밀려 갔다)
  for (std::size_t k = 0; k < boxes_.size(); ++k) {
    if (box_hit[k]) continue;
    const auto here = to_base(boxes_[k].at);
    if (!here) continue;
    const double distance = std::hypot(here->x - camera.x, here->y - camera.y);
    const auto at = recycler::project(view.frame, *here);
    if (!at || (*at)[0] < 60.0 || (*at)[0] > 940.0 || (*at)[1] < 60.0 || (*at)[1] > 940.0 || distance < 0.3 || distance > 2.0) continue;
    ++boxes_[k].misses;
  }
  for (std::size_t k = boxes_.size(); k-- > 0;) {
    if (boxes_[k].misses < kMissesToForget) continue;
    logger().info("Recycler: [memory] - 박스 odom %s (보일 자리인데 없다)", xyz(boxes_[k].at).c_str());
    boxes_.erase(boxes_.begin() + static_cast<std::ptrdiff_t>(k));
  }
  std::vector<bool> hit(memory_.size(), false);
  for (const auto& d : view.seen.objects) {
    if ((d.category != "can" && d.category != "pet" && d.category != "paper") || !d.base) continue;
    if (in_bin(d, view) || on_body(*d.base) || too_big(d)) continue;
    const auto odom = to_map(*d.base);
    if (!odom || in_known_bin(*odom)) continue;
    std::size_t best = memory_.size();
    double best_gap = kMemoryGate;
    for (std::size_t k = 0; k < memory_.size(); ++k) {
      const double gap = std::hypot(memory_[k].at.x - odom->x, memory_[k].at.y - odom->y);
      if (memory_[k].category == d.category && gap < best_gap) {
        best_gap = gap;
        best = k;
      }
    }
    // 크기: 보이는 폭·높이 (손목 깊이). 누웠으면 (길쭉함 1.5 넘게) 짧은 축 = 폭 / 길쭉함. 방향 = 바닥 위 긴 축
    const auto measure = [&](Memory& m) {
      if (d.size[0] <= 0.0) return;
      const double w = std::clamp(d.size[0], 0.03, kItemMaxSize), h = std::clamp(d.size[1], 0.03, kItemMaxSize);
      m.scale = {w, d.elongation > 1.5 ? std::max(0.03, w / d.elongation) : w, h};
      m.yaw = yaw_in_map(d.axis_yaw);
    };
    if (best < memory_.size()) {
      auto& m = memory_[best];
      m.at.x = 0.5 * (m.at.x + odom->x);
      m.at.y = 0.5 * (m.at.y + odom->y);
      m.at.z = odom->z;
      m.label = d.label;
      ++m.seen;
      m.misses = 0;
      measure(m);
      hit[best] = true;
    } else {
      memory_.push_back(Memory{d.category, d.label, *odom, 1, 0});
      memory_.back().id = next_id_++;
      measure(memory_.back());
      hit.push_back(true);
      logger().info("Recycler: [memory] + %s/%s odom %s %s (기억 %zu)", d.category.c_str(), d.label.c_str(), xyz(*odom).c_str(), map_text(*d.base).c_str(),
                    memory_.size());
    }
  }
  // 보일 자리 (화면 안, 카메라에서 0.3~1.2 m) 인데 안 보였다 → 놓친 횟수. 연달아 2번이면 지운다
  for (std::size_t k = 0; k < memory_.size(); ++k) {
    if (hit[k]) continue;
    const auto here = to_base(memory_[k].at);
    if (!here) continue;
    const double distance = std::hypot(here->x - camera.x, here->y - camera.y, here->z - camera.z);
    const auto at = recycler::project(view.frame, *here);
    if (!at || (*at)[0] < 60.0 || (*at)[0] > 940.0 || (*at)[1] < 60.0 || (*at)[1] > 940.0 || distance < 0.3 || distance > 1.2) continue;
    ++memory_[k].misses;
  }
  publish_memory();
  for (std::size_t k = memory_.size(); k-- > 0;) {
    if (memory_[k].misses < kMissesToForget) continue;
    logger().info("Recycler: [memory] - %s/%s odom %s (보일 자리인데 없다)", memory_[k].category.c_str(), memory_[k].label.c_str(), xyz(memory_[k].at).c_str());
    memory_.erase(memory_.begin() + static_cast<std::ptrdiff_t>(k));
  }
}

// 기억을 지도 마커 (srf map_marker 의 휘발성 마커: persistent=false — 지도 파일에 저장되지 않는다 · owner=recycler · kind=dynamic) 로 둔다.
//   map_marker 가 map_markers 토픽으로 내면 scan_object_filter 가 이 둘레 라이다 점을 Nav2 에서 지우고, viz 지도에도 보인다
void Recycler::publish_memory() {
  if (!tf_buffer_.can_transform("map", "base_link")) return;  // 지도 TF 가 없다 (SLAM 시작 직후): 기억도 아직 없다
  srf::msgs::MapMarkers out;
  out.header.frame_id = "map";
  out.header.stamp = now();
  // 이름만 봐도 무엇인지 안다 (item_can_coca_cola_250ml · bin_can · box_0), 속성에 아는 것을 모두 담는다 (다른 노드·viz 가 그대로 쓴다)
  // 3D 공간 마커: 자리 = 물체 가운데 (z 포함), 방향 = 긴 축 (box 는 시선 방향), scale = 부피 (x·y·z m) — viz 가 상자로 그린다
  const auto add = [&](const std::string& name, const Vector3& odom, double yaw, const Vector3& scale, double radius,
                       std::vector<srf::msgs::KeyValue> properties) {
    srf::msgs::MapMarker m;
    m.name = name;
    m.kind = "dynamic";
    m.owner = "recycler";
    m.pose.position = srf::msgs::Point{odom.x, odom.y, odom.z};  // 이미 지도 좌표
    m.pose.orientation = srf::tfmath::from_yaw(yaw);
    m.scale = scale;
    m.properties = std::move(properties);
    m.properties.push_back({"radius", fixed(radius, 3)});  // scan_object_filter 가 이 반경의 라이다 점을 지운다 (bin 은 빼고)
    m.persistent = false;
    out.markers.push_back(std::move(m));
  };
  // 이름 = 뜻 + 고유 번호 (처음 기억할 때 붙어 자리가 갱신돼도 그대로 — 같은 물체는 같은 마커)
  for (const auto& m : memory_) {
    add("item_" + m.category + "_" + m.label + "_" + std::to_string(m.id), m.at, m.yaw, m.scale, kItemClearRadius,
        {{"id", std::to_string(m.id)}, {"category", m.category}, {"label", m.label}, {"seen", std::to_string(m.seen)},
         {"misses", std::to_string(m.misses)}});
  }
  for (const auto& b : boxes_) {
    add("box_" + std::to_string(b.id), b.at, b.yaw, b.scale, kBoxClearRadius,
        {{"id", std::to_string(b.id)}, {"category", "obstacle"}, {"label", "box"}, {"seen", std::to_string(b.seen)},
         {"misses", std::to_string(b.misses)}});
  }
  // 회수통: 종류 → 안쪽 가운데. 진짜 장애물이라 scan_object_filter 는 category=bin 을 지우지 않는다.
  //   confirmed = 앞에 서서 태그를 읽었다 (자리를 믿는다) · 아니면 멀리서 본 대략의 자리
  for (const auto& [kind, at] : known_bins_) {
    const auto yaw = bin_yaw_.find(kind);
    add("bin_" + kind, Vector3{at.x, at.y, kBinHeight / 2.0}, yaw == bin_yaw_.end() ? 0.0 : yaw->second,
        Vector3{2.0 * kBinDepth, 0.245, kBinHeight}, kBinInside,
        {{"category", "bin"}, {"kind", kind}, {"tag", std::to_string(recycler::tag_of_category(kind))},
         {"confirmed", confirmed_bins_.count(kind) ? "true" : "false"}});
  }
  std::set<std::string> now;
  for (const auto& m : out.markers) now.insert(m.name);
  try {
    if (!out.markers.empty()) {
      (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", out);
    }
    for (const auto& name : memory_markers_) {  // 지금 기억에 없는 것은 지운다
      if (!now.count(name)) (void)context().services().call<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name});
    }
  } catch (const std::exception& e) {
    logger().warn("Recycler: [memory] map_marker 에 못 넣었다: %s", e.what());
    return;
  }
  memory_markers_ = std::move(now);
}

std::optional<Recycler::Memory> Recycler::recall(const std::string& what) {
  std::optional<Memory> best;
  double best_distance = 1e18;
  for (const auto& m : memory_) {
    if (what != "all" && m.category != what) continue;
    if (skipped_here(m.at) || in_known_bin(m.at)) continue;
    const auto here = to_base(m.at);
    if (!here) continue;
    const double distance = std::hypot(here->x, here->y);
    if (distance < best_distance) {
      best_distance = distance;
      best = m;
    }
  }
  return best;
}

void Recycler::forget(const Vector3& odom) {
  memory_.erase(std::remove_if(memory_.begin(), memory_.end(),
                               [&](const Memory& m) { return std::hypot(m.at.x - odom.x, m.at.y - odom.y) < kMemoryGate; }),
                memory_.end());
}

// 기억한 곳에 가 본다: 멀면 Nav2 로 0.5 m 앞까지 (물체를 보고), 팔 고개를 그쪽으로 (가까우면 숙여) 찍는다 → 고를 것이 있으면 그것.
//   없으면 그 기억을 지운다
std::optional<Detection> Recycler::visit(const Memory& m, const std::string& what, Look& view, std::string& error) {
  auto here = to_base(m.at);
  if (!here) {
    forget(m.at);
    return std::nullopt;
  }
  set_focus("memory", "기억한 " + m.category + "/" + m.label, here);
  set_phase("search", "기억한 " + m.category + "/" + m.label + " 자리로 " + xyz(*here));
  logger().info("Recycler: [memory] 가 본다 %s/%s %s (본 횟수 %d)", m.category.c_str(), m.label.c_str(), xyz(*here).c_str(), m.seen);
  const double distance = std::hypot(here->x, here->y);
  if (distance > 0.9) {
    try {
      const auto map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
      const double k = (distance - 0.5) / distance;
      const auto goal = srf::tfmath::apply(map_from_base, Vector3{here->x * k, here->y * k, 0.0});
      const auto item = srf::tfmath::apply(map_from_base, *here);
      std::string nav_error;
      if (!navigate_to(goal.x, goal.y, std::atan2(item.y - goal.y, item.x - goal.x), nav_error)) {
        logger().info("Recycler: [memory] Nav2 실패: %s", nav_error.c_str());
      }
    } catch (const std::exception&) {
    }
    if (stopping()) return std::nullopt;
    here = to_base(m.at);
    if (!here) return std::nullopt;
  }
  if (std::abs(std::atan2(here->y, here->x + kArmYawX)) > kPanLimit * 0.8) {  // 고개로 못 보는 쪽이면 몸을 그쪽으로
    std::string ignore;
    (void)turn_safely(std::atan2(here->y, here->x) / kDeg, ignore);
    here = to_base(m.at);
    if (!here) return std::nullopt;
  }
  Joints pose = kSearchPose;
  pose[0] = std::clamp(std::atan2(here->y, here->x + kArmYawX), -kPanLimit, kPanLimit);
  if (std::hypot(here->x, here->y) < 0.6) pose[3] = std::min(kTiltMax, kSearchPose[3] + kNearTilt);
  if (!move_joints(pose, kGripOpen, error, 1.5)) return std::nullopt;
  auto seen = look(error);
  if (!seen) return std::nullopt;
  view = std::move(*seen);
  auto found = choose(what, view);
  publish_seen(view, found);
  if (found) {
    set_focus("item", found->category + "/" + found->label, found->base);
    set_phase("found", found->category + "/" + found->label + " " + xyz(*found->base) + " " + map_text(*found->base) + " (기억한 곳)");
    return found;
  }
  logger().info("Recycler: [memory] 없다 → 지운다 %s/%s", m.category.c_str(), m.label.c_str());
  forget(m.at);
  return std::nullopt;
}

// 넘긴 물체인데 아직 다시 하지 않을 때: 넘긴 자리에서 아직 떠나지 않았거나, 이미 kMaxSkips 번 넘겼다
bool Recycler::skipped_here(const Vector3& odom) const {
  const auto robot = to_map({0.0, 0.0, 0.0});
  return std::any_of(skipped_.begin(), skipped_.end(), [&](const Skipped& s) {
    if (std::hypot(s.at.x - odom.x, s.at.y - odom.y) >= kSkipRadius) return false;
    return s.times >= kMaxSkips || !robot || std::hypot(robot->x - s.from.x, robot->y - s.from.y) < kRetryMove;
  });
}

// 회수통 안 물체 (화면): 상자 가운데가 같은 영상의 회수통 상자 안이고, 아래 끝이 회수통 아래 끝보다 위 (앞 벽에 가렸다).
//   회수통 앞에 선 물체는 카메라에 더 가까워 아래 끝이 회수통보다 확실히 아래다. 3D 자리는 통 안에서 높이가 어긋나 못 믿는다
bool Recycler::in_bin(const Detection& item, const Look& view) const {
  return std::any_of(view.seen.objects.begin(), view.seen.objects.end(), [&](const Detection& b) {
    // 회수통 앞은 낮은 턱이라 안에 든 물체 아래 끝이 회수통 아래 끝과 거의 같다 → 확실히 더 아래 (앞에 선 것) 가 아니면 안이다
    if (!(b.category == "bin" && item.cx() > b.bbox[0] && item.cx() < b.bbox[2] && item.cy() > b.bbox[1] && item.bbox[3] < b.bbox[3] + 15.0)) return false;
    // 3D 로 회수통 앞면보다 확실히 (3 cm) 가까우면 통 앞에 떨어진 것이다 (넣다 놓친 페트를 통 안으로 보고 다시 안 집었다)
    if (item.base && b.base && std::hypot(item.base->x, item.base->y) < std::hypot(b.base->x, b.base->y)) return false;  // 앞면보다 조금이라도 가까우면 통 밖
    return true;
  });
}

// 지금 본 것 중 고르기: 그 종류에서 가장 가까운 것. 넘긴 것·회수통 안의 것·틀린 회수통은 뺀다. 회수통은 바라는 표지 먼저
std::optional<Detection> Recycler::choose(const std::string& what, const Look& view) {
  const bool bin = what == "bin";
  rejected_.clear();
  std::optional<Detection> best;
  double best_score = 1e18;
  for (const auto& d : view.seen.objects) {
    if (d.category != what && !(what == "all" && (d.category == "can" || d.category == "pet" || d.category == "paper"))) continue;
    // 대상 종류인데 고르지 않으면 왜인지 남긴다 (화면에는 상자가 그려지는데 lock on 이 안 되는 까닭)
    const auto reject = [&](const char* why) {
      rejected_.emplace_back(d.bbox, why);
      logger().info("Recycler: [choose] %s/%s 안 고름 — %s%s", d.category.c_str(), d.label.c_str(), why, d.base ? (" " + xyz(*d.base)).c_str() : "");
    };
    if (!d.base) {
      reject("3D 자리 없음 (깊이·바닥 투영 실패)");
      continue;
    }
    if (too_big(d)) {
      reject("물품치고 너무 크다 (박스를 잘못 본 것)");
      continue;
    }
    // 몸 네모 안 (몸 앞 끝 0.069 보다 뒤) 의 재활용품은 바닥에 있을 수 없다 → 상판 위. 깊이로 잰 높이가 낮게 나와도 (상판 종이팩을 6 cm 로 쟀다)
    //   "로봇 몸" 으로 빼지 않는다 (검출기에는 로봇 몸 종류가 없다 — 그리퍼만 따로 뺀다). 몸 앞 띠 (0.069~0.09) 의 낮은 것만 바닥 물체
    if (on_body(*d.base) && d.base->x >= kBodyFront && d.base->z < kDeckMinZ) {
      reject("몸 바로 앞 바닥 (팔이 닿게 물러나야 한다)");
      continue;
    }
    if (on_body(*d.base) && !arm_reaches_any(*d.base)) {  // 몸 뒤 바닥 물체를 깊이가 섞여 상판 높이로 잘못 보기도 했다 — 팔이 안 닿으면 상판 물체로 집지 않는다
      reject("상판 뒤쪽 (팔이 안 닿는다)");
      continue;
    }
    const auto odom = to_map(*d.base);
    if (!odom) {
      reject("odom TF 없음");
      continue;
    }
    if (bin) {
      if (near_known(wrong_bins_, *odom, kWrongBinRadius)) continue;
    } else if (skipped_here(*odom)) {
      reject("넘긴 물체 (아직 다른 자리로 안 옮겼다)");
      continue;
    } else if (in_known_bin(*odom)) {
      reject("회수통 안 (기억한 회수통 자리)");
      continue;
    } else if (in_bin(d, view)) {
      reject("회수통 안 (화면에서 회수통 상자 안)");
      continue;
    }
    const double score = std::hypot(d.base->x, d.base->y) + (bin && d.label != kind_ ? 1.0 : 0.0);
    if (score < best_score) {
      best_score = score;
      best = d;
    }
  }
  return best;
}

// 추종 접근: 새 영상마다 그 물체를 다시 찾아 (직전 자리에서 가장 가까운 같은 종류) 고개로 붙들고 (lock on),
//   고개가 돌아간 만큼 몸을 돌리며 깊이 거리만큼 천천히 다가가 stop_x 에서 선다.
//   좌우(joint1)는 그리퍼가 내려갈 선(팔 방향)이 물체 방위를 지나게, 위아래(joint4)는 화면에 계속 보이게.
bool Recycler::approach(const std::string& what, Detection& target, Look& view, double stop_x, double max_y, Vector3& where,
                        std::string& error) {
  blocked_ = false;
  in_bin_ = false;
  if (!manual_arm(true)) {
    error = "팔: arm_command_controller 로 바꾸지 못했다";
    return false;
  }
  Joints q = joints();
  double blocked_since = -1.0, hit_since = -1.0;
  int lost = 0;
  int blind = 0;  // 회수통을 못 보고 기억한 자리로 간 걸음 수
  double last_x = 1e9;
  int stalled = 0;  // 더 다가가지지 않은 걸음 수
  // 그 물체의 바닥 자리 (odom). 다가가면 그리퍼가 화면 아래를 가려 색 검출이 놓친다 → 이 자리를 지금 화면에 비춰 깊이로 붙든다
  std::optional<Vector3> remembered = target.base ? to_map(*target.base) : std::nullopt;
  const auto finish = [&](bool ok) {
    stop_base();
    return ok;
  };
  for (int step = 0; step < kServoMaxSteps; ++step) {
    if (stopping()) return finish(false);
    auto seen = look(error);  // 새로 찍힌 영상마다 (15 Hz)
    if (!seen) return finish(false);
    view = std::move(*seen);
    // 같은 물체: 기억한 바닥 자리(odom) 에서 가장 가까운 그 종류 (고개·몸이 돌면 화면 좌표는 크게 바뀌지만 자리는 그대로다).
    //   3D 가 없으면 화면 좌표로
    const auto expected = remembered ? to_base(*remembered) : std::nullopt;
    // 같은 물체인가: 바닥 거리 (기억한 자리와) 또는 화면 거리 (기억한 자리를 이 영상에 비춘 점과) 중 가까운 쪽.
    //   뒤에 회수통·벽이 있으면 깊이가 섞여 3D 자리가 25 cm 씩 튄다 — 화면에서는 같은 자리에 있다
    const auto at = expected ? recycler::project(view.frame, *expected) : std::nullopt;
    const auto gap = [&](const Detection& d) {
      double g = expected && d.base ? std::hypot(d.base->x - expected->x, d.base->y - expected->y) / (what == "bin" ? kBinGateMeters : kServoGateMeters) * kServoGate
                                    : std::hypot(d.cx() - target.cx(), d.cy() - target.cy());
      if (at) g = std::min(g, std::hypot(d.cx() - (*at)[0], d.cy() - (*at)[1]) / kImageGate * kServoGate);
      return g;
    };
    std::optional<Detection> next;
    for (const auto& d : view.seen.objects) {
      // 검출기가 누운 작은 물품 (종이팩) 을 박스(obstacle) 로 잘못 보기도 한다: 실제 크기가 물품만 하면 (깊이로 잰 14 cm 이하) 물품으로 본다
      const bool small_box = what != "bin" && d.category == "obstacle" && d.size[0] > 0.0 && std::max(d.size[0], d.size[1]) <= 0.14;
      if (d.category != what && !small_box) continue;
      if (!next || gap(d) < gap(*next)) next = d;
    }
    if (!next || gap(*next) > kServoGate) {
      next.reset();
      if (const auto here = remembered && what != "bin" ? to_base(*remembered) : std::nullopt) {
        if (const auto at = recycler::project(view.frame, *here)) {
          const double half_w = std::max(60.0, target.width() / 2), half_h = std::max(60.0, target.height() / 2);
          const std::array<double, 4> around{(*at)[0] - half_w, (*at)[1] - half_h, (*at)[0] + half_w, (*at)[1] + half_h};
          if (const auto shape = recycler::locate_shape(view.frame, around, kItemRadius);
              shape && shape->pixels > 0 && std::hypot(shape->center.x - here->x, shape->center.y - here->y) < 0.06) {  // 짐작 (pixels 0) 은 빈 바닥에도 나온다
            next = target;
            next->bbox = around;
            next->base = shape->center;
            next->axis_yaw = shape->axis_yaw;
            next->elongation = shape->elongation;
            next->detected = false;  // 깊이로만 붙듦 (viz: 회색)
          }
        }
      }
      // 회수통은 움직이지 않는다: 안 보여도 (쥔 물체가 화면을 가리기도 한다) 기억한 바닥 자리(odom)로 계속 다가간다.
      //   다시 보이면 그 검출로 고친다 (오도메트리 = 추적)
      if (!next && what == "bin" && remembered && ++blind <= kBinBlindSteps) {
        if (const auto here = to_base(*remembered)) {
          next = target;
          next->base = *here;
          next->detected = false;
        }
      }
    } else {
      blind = 0;
    }
    if (!next) {
      publish_seen(view, std::nullopt);
      stop_base();
      {  // 진단: 놓친 걸음 — 기억한 자리와 이번 영상 검출들의 거리
        std::string list;
        for (const auto& d : view.seen.objects) {
          list += " " + d.category + "/" + d.label + (d.base ? xyz(*d.base) : std::string("(3D 없음)"));
          if (d.category == what) list += " 차이 " + fixed(gap(d), 0);
        }
        logger().info("Recycler: [lost] %d/%d 기억한 자리 %s 문턱 %.0f 검출%s", lost + 1, kServoLost, expected ? xyz(*expected).c_str() : "(없음)", kServoGate,
                      list.empty() ? " 없음" : list.c_str());
      }
      // 기억한 자리가 이 영상의 회수통 상자 안이면 회수통에 든 물체다 (가까이 오면 앞 벽에 가려 안 보인다 — 4번 다시 쫓았다): 바로 넘긴다
      if (what != "bin" && at && std::any_of(view.seen.objects.begin(), view.seen.objects.end(), [&](const Detection& b) {
            return b.category == "bin" && (*at)[0] > b.bbox[0] && (*at)[0] < b.bbox[2] && (*at)[1] > b.bbox[1] && (*at)[1] < b.bbox[3];
          })) {
        in_bin_ = true;
        error = "lock on: 기억한 자리가 회수통 상자 안 — 회수통에 든 " + what;
        return finish(false);
      }
      if (++lost >= kServoLost) {
        error = "lock on: " + what + " 을(를) 놓쳤다";
        return finish(false);
      }
      continue;
    }
    lost = 0;
    target = *next;
    if (what != "bin" && target.category == "obstacle") {  // 작은 박스로 본 물품 — 대상 종류로
      logger().info("Recycler: [lock] 박스로 본 작은 물체 (%.0f cm) 를 %s 로 본다", 100.0 * std::max(target.size[0], target.size[1]), what.c_str());
      target.category = what;
    }
    publish_seen(view, target);
    if (target.base) {
      where = *target.base;
      if (const auto odom = to_map(where)) remembered = odom;
    }
    const auto aim = recycler::aim_correction(target, options_.camera.color_hfov_deg, options_.camera.color_hfov_deg * 0.5625, kServoGain);
    const double pan = target.base ? kServoGain * (std::atan2(where.y, where.x + kArmYawX) - q[0]) : aim.pan;
    q[0] = std::clamp(q[0] + pan, -kPanLimit, kPanLimit);
    q[3] = std::clamp(q[3] + aim.tilt, kTiltMin, kTiltMax);
    command_arm(q, what == "bin" ? -1.0 : kGripOpen);
    if (!target.base) {
      if (!wait(kServoStep)) return finish(false);
      continue;
    }
    srf::msgs::Twist twist;
    twist.angular.z = std::clamp(kTurnGain * q[0], -0.4, 0.4);
    const double ahead = where.x - stop_x;
    // 멀면 빠르게 (회수통 1~1.5 m 를 시간 안에), 가까우면 천천히 — 걸음마다 멈춰 다시 보니 빨라도 지나치지 않는다
    if (std::abs(q[0]) < 0.25 && ahead > 0.0) twist.linear.x = std::clamp(0.5 * ahead, 0.015, ahead > 0.3 ? 0.15 : 0.06);
    if (where.x < kPickMinX) twist.linear.x = rear_clearance() > kRearStop ? -0.03 : 0.0;
    // 다가가는 대상 자신은 라이다 판단에서 뺀다 — 회수통은 앞면 둘레 넓게 (24.5 cm 폭 상자를 장애물로 보면 앞에 서지 못한다)
    const double own = what == "bin" ? kBinMargin : kTargetMargin;
    if (twist.linear.x > 0.0 && front_clearance(where, own) < kFrontStop) {  // 박스·벽 (닿으면 감점)
      twist.linear.x = 0.0;
      // 벽에 붙은 물체: 더 못 다가가도 팔이 (어떤 pitch 로든 앞으로 뻗어) 닿으면 여기가 도착이다 — 박스면 아래에서 민다
      if (what != "bin" && std::abs(where.y) < max_y && std::abs(q[0]) < 0.15 && !box_blocking(&view) &&
          arm_reaches_any({where.x, where.y, std::max(0.03, where.z)})) {
        logger().info("Recycler: [approach] 앞이 막혔지만 (벽) 팔이 %s 에 닿는다 → 여기서 집는다", xyz(where).c_str());
        return finish(true);
      }
      if (blocked_since < 0.0) blocked_since = now();
      if (box_blocking(&view) || now() - blocked_since > 3.0) {  // 박스면 망설이지 않고 바로 (부른 쪽이 민다), 아니면 3 s 보고
        error = "앞이 막혔다 (라이다 " + fixed(front_clearance(where, own)) + " m)";
        blocked_ = true;
        return finish(false);
      }
    } else {
      blocked_since = -1.0;
    }
    // 몸이 닿을 걸음은 하지 않는다 → 3 s 넘게 못 움직이면 막힘 (부른 쪽이 박스면 민다·아니면 비켜 간다)
    if (safe_twist(twist, where, own)) {
      if (hit_since < 0.0) hit_since = now();
    } else {
      hit_since = -1.0;
    }
    if (hit_since >= 0.0 && (box_blocking(&view) || now() - hit_since > 3.0)) {
      error = "몸이 닿아 더 못 간다 (라이다)";
      blocked_ = true;
      return finish(false);
    }
    set_phase("approach", "추종 " + xyz(where) + " 고개 " + fixed(q[0]) + "," + fixed(q[3]));
    stalled = std::abs(where.x - last_x) < 0.005 ? stalled + 1 : 0;
    last_x = where.x;
    const bool lined_up = where.x >= kPickMinX && std::abs(where.y) < max_y && std::abs(q[0]) < 0.15;
    // 도착: 바란 거리에 왔거나, 팔이 닿는 거리 (kGraspMaxX) 안에서 더 다가가지지 않는다
    if (lined_up && (where.x <= stop_x + 0.03 || (what != "bin" && where.x <= kGraspMaxX && stalled >= 4))) return finish(true);
    // 폐루프: 한 걸음 (시뮬레이터·로봇 시간 kServoStep) 만 움직이고 멈춘다 → 다음 판단은 멈춘 뒤 찍힌 영상으로.
    //   검출기 응답이 늦어도 (배속을 올려도) 그동안 로봇은 서서 기다린다
    publish<srf::msgs::Twist>("cmd_vel_recycle", twist);
    if (!wait(kServoStep)) return finish(false);
    stop_base();
  }
  error = "추종 접근: 시간 안에 닿는 거리에 오지 못했다";
  return finish(false);
}

// 막은 라이다 점이 박스인가 — 두 카메라 다 쓴다: ① 지금 가진 영상 (손목 또는 Pi) 에 겹쳐 보기 ② 박스 기억 ③ Pi 새 한 장에 겹쳐 보기.
//   물체를 쥐고 있으면 손목 카메라는 쥔 물체에 가려 거의 못 본다 → Pi 를 먼저 본다
std::optional<Detection> Recycler::box_blocking(const Look* view) {
  bool holding = false;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    holding = !holding_.empty();
  }
  const auto from_pi = [&]() -> std::optional<Detection> {
    std::string error;
    auto pi = look_pi(error);
    if (!pi) return std::nullopt;
    auto box = blocking_box(*pi);
    publish_seen(*pi, box);
    return box;
  };
  const bool wrist = view != nullptr && !view->pi;
  if (holding && wrist) {
    if (auto box = from_pi()) return box;
  }
  if (auto box = blocking_box(view != nullptr ? *view : Look{})) return box;  // 겹쳐 보기 + 기억
  if (view == nullptr || (wrist && !holding)) return from_pi();
  return std::nullopt;
}

// 앞을 막은 라이다 점이 카메라가 박스로 본 것이면 그 박스 (박스 앞면 가운데에서 박스 반 폭 + 여유 안). 벽·회수통이면 없음 → 밀지 않고 비켜 간다
std::optional<Detection> Recycler::blocking_box(const Look& view) const {
  if (!block_point_) return std::nullopt;
  // 겹쳐 보기: 막은 라이다 점 (라이다 높이) 을 카메라 영상에 비춰 박스 상자 안에 들어가면 그 박스다 (Pi 카메라·손목 카메라 둘 다)
  Vector3 hit = *block_point_;
  try {
    hit.z = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation.z;
  } catch (const std::exception&) {
  }
  const auto at = recycler::project(view.frame, hit);
  std::optional<Detection> box;
  double best = 0.18;
  for (const auto& d : view.seen.objects) {
    if (d.category != "obstacle") continue;
    const bool overlay = at && (*at)[0] >= d.bbox[0] - 20.0 && (*at)[0] <= d.bbox[2] + 20.0 && (*at)[1] >= d.bbox[1] - 20.0 && (*at)[1] <= d.bbox[3] + 20.0;
    const double gap = d.base ? std::hypot(d.base->x - block_point_->x, d.base->y - block_point_->y) : 1e9;
    if (overlay || gap < best) {
      best = overlay ? 0.0 : gap;
      box = d;
      if (!box->base) box->base = *block_point_;  // 바닥점이 없으면 라이다 점을 박스 앞면으로
      if (overlay) break;
    }
  }
  if (box) {
    const_cast<Recycler*>(this)->logger().info("Recycler: [block] 막은 라이다 점 %s = 박스 %s (화면 겹침 %s)", xyz(*block_point_).c_str(),
                                                xyz(*box->base).c_str(), best == 0.0 ? "예" : "아니오, 거리");
    return box;
  }
  // 화면에 없으면 (손목 카메라가 물체를 보느라 아래를 본다) 기억한 박스: 막은 점이 그 둘레면 그 박스
  for (const auto& k : boxes_) {
    if (k.seen < kBoxConfirmSeen) continue;  // 한 번 (헛것일 수 있다) 본 박스로는 막았다고 보지 않는다
    const auto here = to_base(k.at);
    if (!here || std::hypot(here->x - block_point_->x, here->y - block_point_->y) > kBoxGate) continue;
    Detection remembered;
    remembered.category = "obstacle";
    remembered.label = "cardboard_box";
    remembered.base = *block_point_;  // 미는 자리는 막은 점 (지금 앞면)
    const_cast<Recycler*>(this)->logger().info("Recycler: [block] 막은 라이다 점 %s = 기억한 박스 %s", xyz(*block_point_).c_str(), xyz(*here).c_str());
    return remembered;
  }
  // 라이다 점과 안 겹쳐도: 화면이 박스(obstacle)로 본 것이 가는 길 (앞 0.7 m · 옆 ±0.25 m) 에 있으면 그 박스다 — 넘어져 라이다 높이 밖이거나 낮게 누운 박스도
  //   (객체 인식이 박스라고 하면 밀 수 있는 장애물이다. 라이다 겹침은 확인일 뿐 조건이 아니다)
  std::optional<Detection> ahead;
  for (const auto& d : view.seen.objects) {
    if (d.category != "obstacle" || !d.base || d.label == "gripper") continue;
    if (d.base->x < 0.05 || d.base->x > 0.7 || std::abs(d.base->y) > 0.25) continue;
    if (d.size[0] < 0.15) continue;  // 크기를 못 쟀거나 (Pi) 작으면 박스라 믿지 않는다 — 누운 물품을 박스로 잘못 보는 일이 있어 대상을 밀어 버렸다
    if (!ahead || d.base->x < ahead->base->x) ahead = d;
  }
  if (ahead) {
    const_cast<Recycler*>(this)->logger().info("Recycler: [block] 길 위에 검출이 본 박스 %s (라이다 점과 안 겹침)", xyz(*ahead->base).c_str());
    return ahead;
  }
  return std::nullopt;
}

// 앞이 막혔다 (라이다): 넓은 쪽으로 (둘이 비슷하면 아무 쪽) 돌아 한 걸음 비켜 간 뒤 goal(odom) 을 다시 본다 (aim_x: 그 점을 볼 축의 x 자리).
//   각도·거리는 조금씩 다르게 (같은 막힘을 되풀이하지 않게). 그쪽으로 못 돌면 반대쪽
bool Recycler::detour(const Vector3& goal, double aim_x, const std::string& phase, std::string& error) {
  const double left = side_clearance(true), right = side_clearance(false);
  double side = std::abs(left - right) < 0.1 ? (jitter(0.0, 1.0) < 0.5 ? 1.0 : -1.0) : (left > right ? 1.0 : -1.0);
  const double angle = jitter(50.0, 80.0), step = jitter(0.8, 1.3) * kDetourStep;
  set_phase(phase, std::string("앞이 막혔다 (라이다) → ") + (side > 0 ? "왼쪽" : "오른쪽") + "으로 " + fixed(angle, 0) + "° · " + fixed(step) +
                       " m 비켜 간다");
  std::string ignore;
  (void)move_base(-0.20, 0.0, true, ignore);  // 막은 것에서 물러나야 제자리에서 돌 틈이 난다 (10 cm 로는 자주 못 돌았다)
  if (!move_base(0.0, angle * side, false, ignore)) {
    side = -side;
    if (!move_base(0.0, 2.0 * angle * side, false, error)) return false;
  }
  (void)move_base(step, 0.0, false, ignore);  // 충돌 감시를 받는다
  const auto here = to_base(goal);
  return here && move_base(0.0, std::atan2(here->y, here->x + aim_x) / kDeg, false, error);
}

// 물체 접근: 길이 막히면 막은 것이 박스면 그리퍼로 밀어 길을 내고 (최대 kMaxPushes), 아니면 넓은 쪽으로 비켜 간 뒤 다시 (최대 kMaxDetours).
bool Recycler::approach_item(Detection& target, Look& view, Vector3& where, std::string& error) {
  set_phase("approach", "lock on 접근");
  int pushes = 0, detours = 0;
  while (true) {
    // 다시 할 때는 서는 거리를 조금 바꾼다 (같은 자리에서 같은 자세가 안 닿는 일을 되풀이하지 않게)
    const double stop_x = attempt_ > 1 ? kPickX + jitter(-0.03, 0.01) : kPickX;
    if (approach(kind_, target, view, stop_x, kPickMaxY, where, error)) return true;
    if (!blocked_ || stopping()) return false;
    const auto goal = to_map(where);
    if (!goal) return false;
    const auto box = box_blocking(&view);
    if (box && pushes < kMaxPushes) {
      ++pushes;
      const double side = std::abs(box->base->y) > 0.03 ? (box->base->y > 0.0 ? 1.0 : -1.0)
                                                         : (side_clearance(true) >= side_clearance(false) ? 1.0 : -1.0);
      if (!push_box(*box, side, false, error)) return false;
    } else if (detours < kMaxDetours) {
      ++detours;
      if (!detour(*goal, kArmYawX, "approach", error)) return false;
    } else {
      return false;
    }
    // 그 물체를 다시 본다 (기억한 자리에서 25 cm 안 그 종류)
    if (!move_joints(kSearchPose, kGripOpen, error, 1.5)) return false;
    auto seen = look(error);
    if (!seen) return false;
    view = std::move(*seen);
    const auto again = to_base(*goal);
    const auto at = again ? recycler::project(view.frame, *again) : std::nullopt;
    std::optional<Detection> found;
    double found_gap = 1e18;
    for (const auto& d : view.seen.objects) {
      if (d.category != kind_ || !again) continue;
      // 같은 물체: 바닥 25 cm 안 또는 화면에서 기억한 자리를 비춘 점 가까이 (깊이가 섞이면 3D 가 튄다)
      double gap = d.base ? std::hypot(d.base->x - again->x, d.base->y - again->y) / 0.25 : 1e9;
      if (at) gap = std::min(gap, std::hypot(d.cx() - (*at)[0], d.cy() - (*at)[1]) / kImageGate);
      if (gap < 1.0 && gap < found_gap) {
        found_gap = gap;
        found = d;
      }
    }
    if (found && !found->base) found->base = *again;
    if (!found) {
      error = "길을 낸 뒤 그 물체를 다시 못 찾았다";
      return false;
    }
    target = *found;
  }
}

// 회수통 (Pi 카메라): 찾기 → 다가가기 (앞면 kBinStop, 가는 동안 태그) → 종류가 다르면 그 통을 기억하고 다른 통 → 넣기.
//   손목 카메라는 쓰지 않는다 — 쥔 물체에 가리고 아래를 본다. Pi 카메라는 몸 앞에서 정면을 낮게 봐서 회수통·태그가 잘 보인다
// 쥔 물체를 아직 들고 있나: 그리퍼가 끝까지 닫혔으면 (kEmptyGrip 보다 작으면) 빠졌다. 회수통 찾기·다가가기 걸음마다 본다
// 쥔 물체를 아직 들고 있나: (1) 그리퍼가 끝까지 닫혔으면 (kEmptyGrip 보다 작으면) 빠졌다, (2) 그리퍼 모터 전류가 낮으면 누르는 것이 없다
//   (힘 한도까지 누르면 전류가 오른다 — 실기 Dynamixel Present Current 도 같다). 회수통 찾기·다가가기 걸음마다·넣기 전·집기 확인에서 본다
bool Recycler::still_holding(std::string& error) {
  double gripper, current;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gripper = gripper_;
    current = gripper_current_;
  }
  const bool closed = !std::isnan(gripper) && gripper < kEmptyGrip;
  const bool idle = !std::isnan(current) && current < kGripHoldCurrent;
  if (!closed && !idle) return true;
  dropped_ = true;
  error = std::string("쥔 물체가 없다 (") + (closed ? "그리퍼가 끝까지 닫혔다 " : "") + "그리퍼 " + fixed(gripper * 1000, 1) + " mm · 전류 " +
          (std::isnan(current) ? std::string("?") : fixed(current, 3)) + " A)";
  return false;
}

// 회수통 앞 대기 자리 (지도): 앞면 점에서 kStageDistance 떨어진, 둘레가 비어 있는 곳. 방향은 빈 곳이 멀리 이어지는 쪽 (벽 반대 = 입구 쪽),
//   비슷하면 로봇이 오는 쪽. Nav2 가 지도 벽·라이다 박스를 피해 그곳까지 가고, 거기서 회수통을 보고 선다 (x, y, yaw)
std::optional<std::array<double, 3>> Recycler::staging_pose(const Vector3& front_base) {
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
  const auto p = srf::tfmath::apply(map_from_base, front_base);
  const double res = map.info.resolution, ox = map.info.origin.position.x, oy = map.info.origin.position.y;
  const int w = static_cast<int>(map.info.width), h = static_cast<int>(map.info.height);
  const auto free_at = [&](double x, double y, double radius) {
    const int cx = static_cast<int>((x - ox) / res), cy = static_cast<int>((y - oy) / res), reach = static_cast<int>(std::ceil(radius / res));
    for (int dy = -reach; dy <= reach; ++dy) {
      for (int dx = -reach; dx <= reach; ++dx) {
        const int gx = cx + dx, gy = cy + dy;
        if (gx < 0 || gy < 0 || gx >= w || gy >= h) return false;
        const int v = map.data[static_cast<std::size_t>(gy * w + gx)];
        if (v < 0 || v > 50) return false;
      }
    }
    return true;
  };
  const double robot_dir = std::atan2(map_from_base.translation.y - p.y, map_from_base.translation.x - p.x);
  std::optional<std::array<double, 3>> best;
  double best_score = -1e18;
  for (int k = 0; k < 24; ++k) {
    const double a = k * 2.0 * kPi / 24.0, c = std::cos(a), sn = std::sin(a);
    const double x = p.x + c * kStageDistance, y = p.y + sn * kStageDistance;
    if (!free_at(x, y, kStageClearance)) continue;
    double open = 0.0;  // 앞면에서 그 방향으로 빈 곳이 이어지는 길이 (회수통 몸 15 cm 는 건너뛴다)
    for (double d = 0.15; d <= 1.2; d += res) {
      if (!free_at(p.x + c * d, p.y + sn * d, 0.0)) break;
      open = d;
    }
    const double turn = std::abs(std::atan2(std::sin(a - robot_dir), std::cos(a - robot_dir)));
    const double score = open - 0.3 * turn;
    if (score > best_score) {
      best_score = score;
      best = std::array<double, 3>{x, y, a + kPi};  // 회수통을 본다
    }
  }
  return best;
}

bool Recycler::deliver(std::string& error) {
  wrong_bins_.clear();  // 틀린 통은 쥔 물체의 종류에 따라 다르다 (all 미션: 캔 통은 페트엔 틀리고 캔엔 맞다)
  dropped_ = false;
  // 회수통 찾기는 물체 찾기와 둘러본 자리를 따로 쓴다 (물체 찾느라 다 둘러봤다고 회수통을 못 찾고 끝났다)
  struct Spots {
    std::vector<srf::msgs::Point>& now;
    std::vector<srf::msgs::Point> saved;
    ~Spots() { now = saved; }
  } spots{visited_spots_, visited_spots_};
  visited_spots_.clear();
  // 이 종류 회수통 자리를 알면 (태그로 확인했던 통) 바로 그 앞으로 (Nav2)
  if (const auto known = known_bins_.find(kind_); known != known_bins_.end()) {
    if (const auto center = to_base(known->second)) {
      const double range = std::max(1e-6, std::hypot(center->x, center->y));
      const Vector3 front_base{center->x - kBinDepth * center->x / range, center->y - kBinDepth * center->y / range, 0.0};
      if (range > kStageDistance + 0.2) {
        if (const auto pose = staging_pose(front_base)) {
          set_phase("bin_stage", "아는 " + kind_ + " 회수통 앞으로 (Nav2) 지도 " + fixed((*pose)[0]) + "," + fixed((*pose)[1]));
          logger().info("Recycler: [bin] 아는 %s 회수통 odom %s → 대기 자리 (%.2f,%.2f)", kind_.c_str(), xyz(known->second).c_str(), (*pose)[0], (*pose)[1]);
          std::string nav_error;
          if (!navigate_to((*pose)[0], (*pose)[1], (*pose)[2], nav_error)) logger().info("Recycler: [bin] Nav2 실패: %s", nav_error.c_str());
          if (stopping() || !still_holding(error)) return false;
        }
      }
    }
  }
  int staged = 0;
  bool force_stage = false;  // 바로 다가가다 막혔다 → 다음엔 가까워도 Nav2 로 앞 대기 자리부터 (몸 모양으로 피하고 박스는 민다)
  for (int tries = 0; tries < 4; ++tries) {
    Look view;
    set_phase("bin_search", "회수통 찾기 (Pi 카메라)");
    auto bin = find_bin(view, error);
    if (!bin) return false;
    // 멀면 Nav2 로 회수통 앞 대기 자리까지 (지도 벽·라이다 박스를 피한다) → 거기서 다시 보고 짧게 다가간다.
    //   회수통 옆 벽은 회수통 둘레라 바로 앞 접근의 라이다 판단에서 빠져 부딪혔다
    if ((std::hypot(bin->base->x, bin->base->y) > kStageDistance + 0.05 || (force_stage && std::hypot(bin->base->x, bin->base->y) > 0.3)) && staged < 2) {
      force_stage = false;
      if (const auto pose = staging_pose(*bin->base)) {
        ++staged;
        set_phase("bin_stage", "회수통 앞 대기 자리로 (Nav2) 지도 " + fixed((*pose)[0]) + "," + fixed((*pose)[1]));
        logger().info("Recycler: [stage] 회수통 %s 앞면 %s → 대기 자리 지도 (%.2f,%.2f) %.0f°", bin->label.c_str(), xyz(*bin->base).c_str(), (*pose)[0], (*pose)[1],
                      (*pose)[2] / kDeg);
        std::string nav_error;
        if (!navigate_to((*pose)[0], (*pose)[1], (*pose)[2], nav_error)) logger().info("Recycler: [stage] Nav2 실패: %s", nav_error.c_str());
        if (stopping() || !still_holding(error)) return false;
        --tries;
        continue;
      }
      logger().info("Recycler: [stage] 대기 자리 없음 (지도) — 바로 다가간다");
    }
    Vector3 front;
    std::optional<int> tag;
    set_phase("bin_approach", "회수통으로 (Pi 카메라)");
    if (!approach_bin(*bin, view, front, tag, error)) {
      // 길이 막혔거나 놓쳤다: 물러나 다시 찾는다 (다른 자리에서 보면 다른 길이 난다)
      if (stopping() || dropped_) return false;
      logger().info("Recycler: 회수통 접근 실패 (%d/4): %s", tries + 1, error.c_str());
      set_phase("bin_retry", error + " → 물러나 다시 찾는다");
      std::string ignore;
      (void)move_base(-0.2, 0.0, true, ignore);
      force_stage = true;
      error = "회수통에 다가가지 못했다: " + error;
      continue;
    }
    // 종류: 태그가 먼저. 바짝 붙으면 태그가 Pi 화면 끝에 잘려 못 읽는다 → 그때는 검출기 이름표(bin/can·pet·paper)를 믿는다
    const std::string kind = tag ? recycler::category_of_tag(*tag) : bin->label;
    if (!tag) {
      logger().info("Recycler: [bin] 태그를 못 읽었다 → 이름표 %s 로 본다", bin->label.c_str());
      // 이름표만 믿기 전에 라이다로 속이 빈 통인지 본다: 회수통 앞은 낮은 턱이라 라이다가 19.5 cm 뒤 뒷벽까지 본다. 박스는 앞면에서 막힌다
      //   (이름표만 보고 회수통이 아닌 곳 앞에서 캔을 놓았다)
      const auto wall = front_wall();
      if (!wall || *wall < front.x + 0.10) {
        logger().info("Recycler: [bin] 정면 라이다 %s — 속이 막혔다 (회수통이 아니다) → 다른 회수통", wall ? fixed(*wall, 3).c_str() : "없음");
        if (const auto odom = to_map({front.x + kBinDepth, front.y, 0.0})) {
          wrong_bins_.push_back(*odom);
          // 마커 (멀리서 배운 자리) 가 이 막힌 곳이었다 → 잊는다 (확인한 통은 지우지 않는다)
          if (const auto known = known_bins_.find(kind_); known != known_bins_.end() && !confirmed_bins_.count(kind_) &&
                                                          std::hypot(known->second.x - odom->x, known->second.y - odom->y) < kBinRadius) {
            logger().info("Recycler: [bin] 마커 %s 회수통 자리가 속 막힌 곳이었다 → 잊는다", kind_.c_str());
            known_bins_.erase(known);
          }
        }
        std::string ignore;
        (void)move_base(-0.3, 0.0, true, ignore);
        continue;
      }
    }
    if (const auto center = to_map({front.x + kBinDepth, front.y, 0.0}); center && !kind.empty()) {
      if (tag || !known_bins_.count(kind)) {  // 회수통은 움직이지 않는다: 종류 → 자리 (다음엔 바로 간다)
        known_bins_[kind] = *center;
        bin_yaw_[kind] = yaw_in_map(std::atan2(front.y, front.x));
      }
      if (tag) confirmed_bins_.insert(kind);  // 앞에 서서 태그를 읽었다 — 이 자리는 믿는다
    }
    if (kind != kind_) {
      set_phase("wrong_bin", tag ? "태그 " + std::to_string(*tag) + " = " + (kind.empty() ? "모름" : kind) + " → 다른 회수통"
                                 : "이름표 " + kind + " → 다른 회수통");
      if (const auto odom = to_map({front.x + kBinDepth, front.y, 0.0})) {
        wrong_bins_.push_back(*odom);
        // 멀리서 잘못 배운 "이 종류 회수통" 자리가 이 틀린 통이면 잊는다 (그 자리로 3번 되돌아갔다)
        if (const auto known = known_bins_.find(kind_); known != known_bins_.end() && !confirmed_bins_.count(kind_) &&
            std::hypot(known->second.x - odom->x, known->second.y - odom->y) < kBinRadius) {
          logger().info("Recycler: [bin] 배운 %s 회수통 자리가 틀린 통이었다 → 잊는다", kind_.c_str());
          known_bins_.erase(known);
        }
      }
      std::string ignore;
      (void)move_base(-0.3, 0.0, true, ignore);
      continue;
    }
    // 넣기: 먼저 몸 가까이에서 높이 들고 (쥔 물체가 앞 테두리에 걸리지 않게), 회수통 안 앞면에서 7 cm 위로 내민다.
    //   팔이 닿는 끝: 높이 28 cm 면 x 0.26 까지 (손목 거의 수평) — 그래서 앞면에 가까이(kBinStop) 선다
    // 앞면 거리는 라이다로 잰다 (회수통 벽 19.5 cm > 라이다 12 cm): 카메라·오도메트리 추정이 몇 cm 어긋나면 깊이 16 cm 통을 벗어나 떨어뜨렸다
    if (const auto wall = front_wall(); wall && std::abs(*wall - front.x) < 0.12) {
      logger().info("Recycler: [place] 앞면 추정 %s → 라이다 정면 %.3f", xyz(front).c_str(), *wall);
      front.x = *wall;
      if (front.x > kBinStop + 0.02) {  // 팔이 통 안쪽까지 닿게 붙는다
        if (!creep_to(kBinStop, front.x)) return false;
        if (const auto again = front_wall()) front.x = *again;
      }
    } else if (wall && *wall > front.x + 0.12 && *wall < front.x + 0.35) {
      // 입구가 낮은 턱이라 정면 라이다는 뒷벽을 본다 → 앞면 = 뒷벽 − 바깥 깊이 (긴 페트를 앞쪽에 놓으면 턱 밖으로 넘어갔다)
      logger().info("Recycler: [place] 앞면 추정 %s · 라이다 정면 %.3f = 뒷벽 → 앞면 %.3f", xyz(front).c_str(), *wall, *wall - kBinOuterDepth);
      front.x = *wall - kBinOuterDepth;
      if (front.x > kBinStop + 0.02) {  // 앞면이 멀면 팔 끝 (0.25 m) 이 턱 바로 안이라 놓은 것이 밖으로 넘어갔다 → 붙는다
        const auto back = Vector3{*wall, front.y, 0.0};
        const double before = front.x;
        if (shift_for_grasp(front.x - kBinStop, back)) {
          if (const auto again = front_wall(); again && *again > kBinOuterDepth) front.x = *again - kBinOuterDepth;
        }
        logger().info("Recycler: [place] 앞면 %.3f → %.3f 까지 붙었다", before, front.x);
      }
    } else {
      logger().info("Recycler: [place] 앞면 추정 %s (라이다 정면 %s)", xyz(front).c_str(), wall ? fixed(*wall, 3).c_str() : "없음");
    }
    if (!still_holding(error)) return false;
    set_phase("place", (tag ? "태그 " + std::to_string(*tag) : "이름표 " + kind) + " 확인 → 넣기 (앞면 " + fixed(front.x) + " m)");
    if (!move_pose({0.12, front.y, kBinHeight + 0.12}, {20.0, 30.0, 10.0, 40.0, 0.0}, -1.0, error, kCarrySpeed)) return false;
    const Vector3 over{std::min(front.x + kBinOuterDepth / 2.0, 0.25), front.y, kBinHeight + 0.085};  // 통 가운데 (팔이 닿는 데까지)
    if (!move_pose(over, {15.0, 10.0, 5.0, 0.0, -10.0}, -1.0, error, kCarrySpeed)) return false;
    // 통 안으로 4 cm 더 내려 놓는다 (턱 위 높이에서 놓으면 긴 종이팩이 턱 밖으로 넘어갔다). 안 닿으면 그 높이 그대로
    {
      std::string ignore;
      (void)move_pose({over.x, over.y, kBinHeight + 0.045}, {15.0, 10.0, 5.0, 0.0, -10.0, 20.0, 30.0}, -1.0, ignore, kCarrySpeed);
    }
    if (!grip(kGripOpen, error) || !wait(0.5)) return false;
    if (!move_joints(kSearchPose, kGripOpen, error)) return false;
    // 넣은 뒤 Pi 로 본다: 같은 종류가 통 앞면보다 가까운 바닥에 있으면 통 밖으로 떨어진 것 — 넣은 것으로 세지 않고 다시 집으러 간다
    {
      std::string ignore;
      if (const auto pi = look_pi(ignore)) {
        for (const auto& d : pi->seen.objects) {
          if (d.category != kind_ || !d.base || d.base->x >= front.x || std::abs(d.base->y - front.y) > 0.20) continue;
          logger().info("Recycler: [place] 넣었는데 통 앞 바닥에 %s %s → 다시 집는다", d.label.c_str(), xyz(*d.base).c_str());
          publish_seen(*pi, d);
          dropped_ = true;
          error = "넣다 통 앞에 떨어졌다";
          return false;
        }
      }
    }
    if (const auto odom = to_map({front.x + kBinDepth, front.y, 0.0}); odom && !near_known(bins_, *odom, kBinRadius)) bins_.push_back(*odom);
    std::string ignore;
    (void)move_base(-0.3, 0.0, true, ignore);
    return true;
  }
  if (error.empty()) error = "맞는 회수통을 찾지 못했다";
  return false;
}

// Pi 카메라로 회수통 찾기: 제자리에서 화각 (62° - 겹침) 씩 몸을 돌리며 멈춘 뒤 찍은 영상마다. 바라는 종류 (이름표·태그) 를 먼저,
//   틀렸던 통은 뺀다. 한 바퀴에 없으면 안 둘러본 자리로
std::optional<Detection> Recycler::find_bin(Look& view, std::string& error) {
  error.clear();
  const double step = options_.pi_hfov_deg - kViewOverlap;
  std::optional<Vector3> fallback;  // 이름표가 다른 통 (odom 자리)
  while (!stopping()) {
    // 틀린 통으로 판명된 자리 (속이 막혔다·다른 종류) 는 다시 가지 않는다 — 안 그러면 같은 마커로 되돌아가 끝없이 돈다
    if (const auto known = known_bins_.find(kind_); known != known_bins_.end() && !near_known(wrong_bins_, known->second, kWrongBinRadius)) {
      // 마커 (기억) 에 이 종류 통 자리가 있다: 가려져 (박스 뒤·화각 밖) 안 보여도 그 자리로 먼저 간다 — 다가가며 Pi 로 보이면 고치고, 틀리면 approach_bin 이 기억을 지운다
      if (const auto center = to_base(known->second)) {
        const double range = std::max(1e-6, std::hypot(center->x, center->y));
        Detection remembered;
        remembered.category = "bin";
        remembered.label = kind_;
        remembered.base = Vector3{center->x - kBinDepth * center->x / range, center->y - kBinDepth * center->y / range, 0.0};
        set_focus("bin", "아는 회수통 " + kind_ + " (기억)", remembered.base);
        set_phase("bin_found", "아는 " + kind_ + " 회수통 자리로 (기억) " + xyz(*remembered.base));
        logger().info("Recycler: [bin] 마커에 아는 %s 회수통 자리 %s 로", kind_.c_str(), xyz(*remembered.base).c_str());
        return remembered;
      }
    }
    const int turns = static_cast<int>(std::ceil(360.0 / step));
    for (int turn = 0; turn < turns; ++turn) {
      if (!still_holding(error)) return std::nullopt;
      auto seen = look_pi(error);
      if (!seen) return std::nullopt;
      view = std::move(*seen);
      std::optional<Detection> best;
      double best_score = 1e18;
      for (const auto& d : view.seen.objects) {
        if (d.category != "bin" || !d.base) continue;
        const auto odom = to_map({d.base->x + kBinDepth, d.base->y, 0.0});
        if (!odom || near_known(wrong_bins_, *odom, kWrongBinRadius)) continue;
        const auto tag = tag_of(view, d.bbox);
        if (tag && recycler::category_of_tag(*tag) != kind_) {  // 멀리서도 태그가 읽히면 바로 거른다
          wrong_bins_.push_back(*odom);
          continue;
        }
        const double score = std::hypot(d.base->x, d.base->y) - (tag ? 2.0 : 0.0) + (d.label == kind_ ? 0.0 : 1.0);
        if (score < best_score) {
          best_score = score;
          best = d;
        }
      }
      publish_seen(view, best);
      {  // 진단: Pi 카메라로 본 것
        std::string list;
        for (const auto& d : view.seen.objects) list += " " + d.category + (d.base ? xyz(*d.base) : "(바닥점 없음)");
        const auto& t = view.frame.base_from_camera;
        const auto ahead = srf::tfmath::apply(t, Vector3{0.0, 0.0, 1.0});
        logger().info("Recycler: [bin_look] Pi %ux%u 카메라 (%.3f,%.3f,%.3f) 시선 (%.2f,%.2f,%.2f) 검출%s 태그 %zu", view.frame.color.width,
                      view.frame.color.height, t.translation.x, t.translation.y, t.translation.z, ahead.x - t.translation.x, ahead.y - t.translation.y,
                      ahead.z - t.translation.z, list.empty() ? " 없음" : list.c_str(), view.seen.tags.size());
        for (const auto& d : view.seen.objects) logger().info("Recycler: [bin_look]   %s bbox %.0f %.0f %.0f %.0f", d.category.c_str(), d.bbox[0], d.bbox[1], d.bbox[2], d.bbox[3]);
      }
      // 이름표(검출 종류)가 맞거나 태그가 맞는 통이면 바로. 아니면 한 바퀴 다 돌아 맞는 통을 찾아보고, 끝내 없을 때만 다른 이름표 통으로 (태그로 확인)
      const bool right = best && (best->label == kind_ || tag_of(view, best->bbox) || near_known_bin(*best));
      if (best && !right && !fallback) fallback = to_map(*best->base);
      if (right) {
        set_focus("bin", "회수통 " + best->label, best->base);
        set_phase("bin_found", "bin/" + best->label + " " + xyz(*best->base));
        return best;
      }
      if (!turn_safely(step, error)) {
        if (stopping()) return std::nullopt;
        // 이 자리에서 못 돌면 반대쪽·작게 돌아 본다 (한 장만 보고 다음 자리로 가다 다 둘러봤다고 끝났다)
        logger().info("Recycler: [bin_search] 돌기 실패 (%s) → 반대쪽·작게", error.c_str());
        std::string again;
        if (!turn_safely(-step, again) && !turn_safely(step / 2.0, again) && !turn_safely(-step / 2.0, again)) {
          logger().info("Recycler: [bin_search] 여기서는 돌 수 없다 (%s) → 다른 자리로", again.c_str());
          error.clear();
          break;
        }
        error.clear();
      }
    }
    if (fallback) {  // 한 바퀴에 이름표 맞는 통이 없었다 → 본 다른 통으로 돌아가 (그쪽으로 몸을 돌려) 태그로 확인한다
      std::string ignore;
      if (const auto there = to_base(*fallback)) (void)turn_safely(std::atan2(there->y, there->x - kPiMountX) / kDeg, ignore);
      auto seen = look_pi(error);
      if (!seen) return std::nullopt;
      view = std::move(*seen);
      for (const auto& d : view.seen.objects) {
        const auto odom = d.base ? to_map({d.base->x + kBinDepth, d.base->y, 0.0}) : std::nullopt;
        if (odom && near_known(wrong_bins_, *odom, kWrongBinRadius)) continue;  // 틀린 통은 다시 고르지 않는다
        if (d.category == "bin" && d.base && std::abs(std::atan2(d.base->y, d.base->x)) < 0.6) {
          set_focus("bin", "회수통 " + d.label + " (태그로 확인)", d.base);
          set_phase("bin_found", "이름표 맞는 통이 없다 → bin/" + d.label + " " + xyz(*d.base) + " 를 태그로 확인");
          return d;
        }
      }
      fallback.reset();
    }
    const auto spot = next_spot();
    if (!spot) {
      error = "트랙을 다 둘러봤는데 맞는 회수통이 없다";
      return std::nullopt;
    }
    set_focus("spot", "안 둘러본 자리 (지도 " + fixed(spot->x) + "," + fixed(spot->y) + ")", std::nullopt);
    set_phase("bin_search", "안 둘러본 자리로 " + fixed(spot->x) + "," + fixed(spot->y));
    std::string ignore;
    if (!navigate_to(spot->x, spot->y, std::nullopt, ignore) && stopping()) return std::nullopt;
  }
  return std::nullopt;
}

// Pi 카메라로 회수통에 다가간다 (폐루프: 걸음마다 멈춰 찍고 검출): 앞면 아래 끝 가운데로 몸을 돌리고 다가가 앞면이 kBinStop 이면 선다.
//   안 보이면 기억한 자리(odom)로. 가는 동안 상자 안 태그를 읽는다
bool Recycler::approach_bin(Detection& bin, Look& view, Vector3& front, std::optional<int>& tag, std::string& error) {
  auto remembered = to_map(*bin.base);
  int blind = 0, blocked = 0, detours = 0, pushes = 0;
  std::map<std::string, int> labels;
  if (!bin.label.empty()) ++labels[bin.label];
  // 다가가는 동안 가장 많이 본 이름표로 (마지막 한 장이 아니라)
  const auto majority = [&]() {
    std::string best = bin.label;
    int most = 0;
    for (const auto& [label, count] : labels) {
      if (count > most) {
        most = count;
        best = label;
      }
    }
    return best;
  };
  int stalled = 0;
  double last_front = 1e9;
  for (int step = 0; step < kServoMaxSteps; ++step) {
    if (stopping() || !still_holding(error)) return false;
    auto seen = look_pi(error);
    if (!seen) return false;
    view = std::move(*seen);
    const auto expected = remembered ? to_base(*remembered) : std::nullopt;
    std::optional<Detection> next;
    for (const auto& d : view.seen.objects) {
      if (d.category != "bin" || !d.base || !expected) continue;
      const double gap = std::hypot(d.base->x - expected->x, d.base->y - expected->y);
      if (gap < kBinGateMeters && (!next || gap < std::hypot(next->base->x - expected->x, next->base->y - expected->y))) next = d;
    }
    publish_seen(view, next);
    if (next) {
      blind = 0;
      ++labels[next->label];  // 걸음마다 본 이름표를 센다 — 가까우면 같은 통 이름표가 바뀌기도 한다 (can → paper 로 보고 맞는 통을 버렸다)
      bin = *next;
      front = *bin.base;
      remembered = to_map(front);
      if (const auto t = tag_of(view, bin.bbox)) tag = t;
    } else if (expected && ++blind <= kBinBlindSteps) {
      front = *expected;
    } else {
      error = "회수통을 놓쳤다";
      return false;
    }
    const double bearing = std::atan2(front.y, front.x - kPiMountX);
    set_phase("bin_approach", "회수통 앞면 " + xyz(front) + (tag ? " 태그 " + std::to_string(*tag) : ""));
    // 앞면이 이미 가깝고 (kBinStop + 8 cm 안) 몇 걸음째 더 안 줄면 (라이다 여유·바닥 점 오차로 더 못 간다) 선 것으로 친다 — 넣기 단계가 붙는다
    if (front.x <= kBinStop + 0.08 && std::abs(bearing) < 0.25 && last_front - front.x < 0.004) ++stalled; else stalled = 0;
    last_front = front.x;
    if ((front.x <= kBinStop + 0.03 && std::abs(bearing) < 0.12) || stalled >= 6) {
      stop_base();
      if (!labels.empty() && majority() != bin.label) {
        logger().info("Recycler: [bin] 이름표: 마지막 %s · 다가가며 가장 많이 %s → %s", bin.label.c_str(), majority().c_str(), majority().c_str());
        bin.label = majority();
      }
      return true;
    }
    srf::msgs::Twist twist;
    twist.angular.z = std::clamp(1.5 * bearing, -0.4, 0.4);
    const double ahead = front.x - kBinStop;
    if (std::abs(bearing) < 0.25 && ahead > 0.0) twist.linear.x = std::clamp(0.5 * ahead, 0.015, ahead > 0.3 ? 0.15 : 0.06);
    if (twist.linear.x > 0.0 && front_clearance(front, kBinMargin) < kFrontStop) {  // 박스·벽 → 비켜 간다
      twist.linear.x = 0.0;
      if (++blocked >= 3 || blocking_box(view)) {  // 박스면 바로 민다
        blocked = 0;
        blind = 0;
        // 앞을 막은 박스가 보이면 쥔 채로 그리퍼로 옆으로 밀어 길을 낸다, 아니면 (또는 다 밀어 봤으면) 비켜 간다
        const auto box = blocking_box(view);
        if (box && pushes < kMaxPushes) {
          ++pushes;
          const double side = std::abs(box->base->y) > 0.03 ? (box->base->y > 0.0 ? 1.0 : -1.0)
                                                             : (side_clearance(true) >= side_clearance(false) ? 1.0 : -1.0);
          if (push_box(*box, side, true, error)) {
            if (!move_joints(kSearchPose, -1.0, error, kCarrySpeed)) return false;
            continue;
          }
          if (stopping() || !still_holding(error)) return false;
          // 밀려 나지 않는다 (벽·기둥 — 박스가 아니다): 실패로 끝내지 않고 비켜 간다 (Nav2 가 지도 벽을 피해 간다)
          logger().info("Recycler: [bin_approach] 막은 것을 밀 수 없다 (%s) → 비켜 간다", error.c_str());
          error.clear();
          pushes = kMaxPushes;
        }
        if (detours >= kMaxDetours || !remembered) {
          error = "회수통 가는 길이 막혔다 (라이다)";
          return false;
        }
        ++detours;
        if (!detour(*remembered, -kPiMountX, "bin_approach", error)) return false;
        continue;
      }
    } else {
      blocked = 0;
    }
    if (safe_twist(twist, front, kBinMargin)) {  // 몸이 닿을 걸음은 하지 않는다 (막힘으로 센다 → 박스면 민다·비켜 간다)
      ++blocked;
      if (blocked % 3 == 1) {  // 진단: 앞 0.6 m · 옆 ±0.25 m 안 라이다 점 (몸 기준) — 무엇이 막았나
        std::string pts;
        std::lock_guard<std::mutex> lock(mutex_);
        double lx = -0.024;
        for (std::size_t i = 0; i < scan_.ranges.size() && pts.size() < 200; i += 4) {
          const double a = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment, r = scan_.ranges[i];
          if (!std::isfinite(r) || r <= scan_.range_min || r > 0.8) continue;
          const double x = lx + r * std::cos(a), y = r * std::sin(a);
          if (x > 0.0 && x < 0.6 && std::abs(y) < 0.25) pts += " (" + fixed(x, 2) + "," + fixed(y, 2) + ")";
        }
        logger().info("Recycler: [bin_blocked] 앞면 %s 막힘 %d · 앞 라이다 점%s", xyz(front).c_str(), blocked, pts.c_str());
      }
    }
    publish<srf::msgs::Twist>("cmd_vel_recycle", twist);
    if (!wait(kServoStep)) return false;
    stop_base();
  }
  error = "회수통에 다가가지 못했다";
  return false;
}

// ---------------------------------------------------------------------------
// 감각
// ---------------------------------------------------------------------------

// 지금 이후에 찍힌 color·depth 를 기다렸다가 검출하고, 검출마다 그 영상 시각의 자세로 3D·크기를 구한다.
// 동기 관측 (정밀 구간: 락온·쥐기 — 지금 이후 찍힌 영상의 결과를 기다린다). 관측 스레드가 쌓아 둔 것을 먼저 기억에 넣는다
std::optional<Recycler::Look> Recycler::look(std::string& error) {
  absorb_observations();
  auto out = capture_rs(now(), false, error);
  if (out && !to_now(*out)) remember(*out);
  return out;
}

std::optional<Recycler::Look> Recycler::look_pi(std::string& error) {
  absorb_observations();
  auto out = capture_pi(now(), false, error);
  if (out && !to_now(*out)) remember(*out);
  return out;
}

// 영상 한 장 (after 이후 찍힌 것) → 검출기 (찍은 때 자세를 실어 보내 그대로 돌려받는다) → 3D (그 영상 시각의 몸 기준).
//   자세 보정 (to_now) · 기억 (remember) 은 하지 않는다 — 미션 스레드가 한다 (기억은 미션 스레드만 고친다).
//   observer: 관측 스레드에서 부름 (관측을 끄면 기다리지 않고 나온다)
std::optional<Recycler::Look> Recycler::capture_rs(double after, bool observer, std::string& error) {
  Look out;
  // 포기 시한은 벽시계로: 배속을 올리면 시뮬레이터 시간은 빨리 가도 영상 그리기는 벽시계 속도라 (카메라가 죽었나만 본다)
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (color_seen_ && depth_seen_ && color_.header.stamp >= after && depth_.header.stamp >= after) {
        out.frame.color = color_;
        out.frame.depth = depth_;
        break;
      }
    }
    if (std::chrono::steady_clock::now() > give_up) {
      error = "카메라: 3 s 동안 새 영상이 오지 않았다";
      return std::nullopt;
    }
    if (!pause(0.005, observer)) {
      error = "중지";
      return std::nullopt;
    }
  }
  out.frame.model = options_.camera;
  Vector3 tip{0.0, 0.0, 10.0};  // 그 영상 시각의 그리퍼 끝 (base_link)
  try {
    const double stamp = out.frame.color.header.stamp;
    try {
      out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
      tip = tf_buffer_.lookup_transform("base_link", "end_effector_link", stamp).transform.translation;
      out.frame.gripper_z = tip.z;
      out.frame.base_from_depth = tf_buffer_.lookup_transform("base_link", kDepthFrame, stamp).transform;
    } catch (const std::exception&) {  // 영상이 TF 보다 몇 ms 앞서면 가장 최근 자세
      out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame).transform;
      tip = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
      out.frame.gripper_z = tip.z;
      out.frame.base_from_depth = tf_buffer_.lookup_transform("base_link", kDepthFrame).transform;
    }
  } catch (const std::exception& e) {
    error = std::string("TF base_link<-") + options_.camera_frame + ": " + e.what();
    return std::nullopt;
  }
  const auto request = recycler::detect_request(out.frame.color, odom_from_base_at(out.frame.color.header.stamp));
  const auto response = srf::http::post(options_.detect_url, request.content_type, request.body, options_.detect_timeout);
  if (!response.ok) {
    error = "검출기 서버(" + options_.detect_url + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return std::nullopt;
  }
  auto seen = recycler::parse_detect_reply(response.body, error);
  if (!seen) return std::nullopt;
  out.seen = std::move(*seen);
  const auto camera = out.frame.base_from_camera.translation;
  for (auto& d : out.seen.objects) {
    d.detected = true;
    if (d.category == "bin" || d.category == "obstacle") {
      // 큰 것: 앞면. 상자 안 깊이의 20 백분위는 상자에 섞인 바닥·앞 턱·뒷벽을 같이 세서 멀수록 로봇 쪽으로 당겨졌다 (회수통 -6 cm → 1.5 m 에서 -30 cm).
      //   작은 물품과 같게: 바닥을 빼고 깊이가 이어진 덩어리를 골라 (높이는 종류별 한계) 그 보이는 면의 자리를 쓴다. 덩어리가 없으면 옛 방식
      const double tall = d.category == "bin" ? kBinHeight + 0.10 : 0.45;
      //   작은 물품과 같은 보정: 보이는 면의 가운데 + 반 깊이 (시선이 수평인 만큼만 — 위에서 내려다보면 윗면이 통 전체라 더 밀지 않는다).
      //   아래 remember 는 base 를 "앞면" 으로 보고 반 깊이를 더하므로, 이미 더한 만큼을 빼서 건넨다 (회수통 손목 +15 cm 과대 — 고정 반 깊이가 내려다볼 때도 더해졌다)
      const double half = d.category == "bin" ? kBinDepth : 0.10;
      const auto shape = recycler::locate_shape(out.frame, d.bbox, half, tall);
      if (shape && shape->pixels > 0) {
        const auto cam = out.frame.base_from_camera.translation;
        const double hx = shape->center.x - cam.x, hy = shape->center.y - cam.y, h = std::max(1e-6, std::hypot(hx, hy));
        d.base = Vector3{shape->center.x - half * hx / h, shape->center.y - half * hy / h, shape->center.z};
      } else {
        d.base = recycler::locate_point(out.frame, d.bbox, 0.2);
      }
    } else if (d.category != "tag") {
      if (const auto shape = recycler::locate_shape(out.frame, d.bbox, kItemRadius)) {
        d.base = shape->center;
        d.axis_yaw = shape->axis_yaw;
        d.elongation = shape->elongation;
      }
      // 긴 축 (비전): 검출기가 낸 화면 속 긴 축 방향 — 상자 가운데에서 그 방향 두 화면 점을 물체 축 높이 평면에 투영한다.
      //   깊이 덩어리 주축보다 먼저 쓴다 (깊이는 가까우면·투명하면 비거나 반쪽이다)
      if (d.image_angle_deg && d.image_angle_confidence >= kAngleConfidence) {
        const double a = *d.image_angle_deg * kDeg;
        const double w = out.frame.color.width, h = out.frame.color.height, k = 20.0;  // 화소
        const double du = std::cos(a) * k / w * 1000.0, dv = std::sin(a) * k / h * 1000.0;
        const auto p0 = recycler::floor_point(out.frame, d.cx() - du, d.cy() - dv, kLyingAxisZ);
        const auto p1 = recycler::floor_point(out.frame, d.cx() + du, d.cy() + dv, kLyingAxisZ);
        if (p0 && p1 && std::hypot(p1->x - p0->x, p1->y - p0->y) > 1e-4) {
          d.axis_yaw = std::atan2(p1->y - p0->y, p1->x - p0->x);
          d.elongation = std::max(d.elongation, kElongated + 0.5);  // 누운 것으로 본다 (서 있음은 윗면 높이로 따로 가린다)
        }
      }
      // 바운딩 박스와 합친다: 상자 가운데를 지나는 시선이 물체 중심 높이 평면과 만나는 점 = 물체 가운데 (위에서 보든 비스듬히 보든).
      //   중심 높이는 깊이로 잰 것 (없으면 누운 물품 반지름쯤). 깊이 덩어리 자리와 5 cm 넘게 어긋나면 이 점을 믿는다
      //   (투명 페트는 맑은 앞면을 지나 뒤 라벨을 재고, 가까우면 깊이가 비거나 그리퍼에 가린다).
      //   상자 아래 끝을 바닥 접점으로 보던 것은 비스듬히 볼 때만 맞아, 위에서 보면 누운 캔이 11 cm 넘게 어긋났다
      {
        const double center_z = d.base ? std::clamp(d.base->z, 0.015, 0.10) : kLyingAxisZ;
        if (const auto center = recycler::floor_point(out.frame, d.cx(), d.cy(), center_z)) {
          if (!d.base || std::hypot(d.base->x - center->x, d.base->y - center->y) > kFuseTolerance) d.base = *center;
        }
      }
    }
    // 멀리 (0.8 m 넘게) 있는데 깊이 높이가 위 끝 (≥9 cm) 이면 뒤 벽·회수통 깊이가 섞인 것 — 그 높이로 낸 자리는 1 m 넘게 어긋났다.
    //   바닥 물품이면 상자 아래 끝 = 앞쪽 바닥 닿는 곳 → 바닥에 투영한 자리 (반지름쯤 어긋남) 를 쓴다
    if (d.base && d.category != "bin" && d.category != "obstacle" && d.category != "tag" && d.base->z >= 0.09 &&
        std::hypot(d.base->x - camera.x, d.base->y - camera.y) > 0.8 && d.bbox[3] < 990.0) {
      if (const auto floor = recycler::floor_point(out.frame, d.cx(), d.bbox[3], 0.0)) d.base = Vector3{floor->x, floor->y, kLyingAxisZ};
    }
    if (d.base) {
      const double distance = std::hypot(d.base->x - camera.x, d.base->y - camera.y, d.base->z - camera.z);
      d.size = recycler::metric_size(out.frame, d.bbox, distance);
    }
  }
  // 그리퍼 끝 둘레의 검출은 버린다: 쥔 물체 (회수통으로 잘못 보기도 했다) — 쥐고 있을 때만. 빈손이면 상판에 떨어진 물체가
  //   그리퍼 가까이 있어도 보여야 한다 (손목에 비친 그리퍼 자체는 검출기가 obstacle/gripper 로 따로 낸다)
  bool holding = false;
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    holding = !holding_.empty();
  }
  out.seen.objects.erase(std::remove_if(out.seen.objects.begin(), out.seen.objects.end(),
                                        [&](const Detection& d) {
                                          if (d.label == "gripper") return true;
                                          return holding && d.base && std::hypot(d.base->x - tip.x, d.base->y - tip.y, d.base->z - tip.z) < kNearGripper;
                                        }),
                         out.seen.objects.end());
  return out;
}

std::optional<Recycler::Look> Recycler::capture_pi(double after, bool observer, std::string& error) {
  Look out;
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::seconds(3);  // 벽시계 (배속과 무관)
  while (true) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (pi_seen_ && pi_.header.stamp >= after) {
        out.frame.color = pi_;
        break;
      }
    }
    if (std::chrono::steady_clock::now() > give_up) {
      error = "Pi 카메라: 3 s 동안 새 영상이 오지 않았다";
      return std::nullopt;
    }
    if (!pause(0.005, observer)) {
      error = "중지";
      return std::nullopt;
    }
  }
  out.pi = true;
  out.frame.model.color_hfov_deg = options_.pi_hfov_deg;
  try {
    out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.pi_frame, out.frame.color.header.stamp).transform;
  } catch (const std::exception&) {
    try {
      out.frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.pi_frame).transform;
    } catch (const std::exception& e) {
      error = std::string("TF base_link<-") + options_.pi_frame + ": " + e.what();
      return std::nullopt;
    }
  }
  const auto request = recycler::detect_request(out.frame.color, odom_from_base_at(out.frame.color.header.stamp));
  const auto response = srf::http::post(options_.detect_url, request.content_type, request.body, options_.detect_timeout);
  if (!response.ok) {
    error = "검출기 서버(" + options_.detect_url + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return std::nullopt;
  }
  auto seen = recycler::parse_detect_reply(response.body, error);
  if (!seen) return std::nullopt;
  out.seen = std::move(*seen);
  for (auto& d : out.seen.objects) {
    d.detected = true;
    if (d.category == "tag") continue;
    // 상자 아래 끝 가운데 = 바닥에 닿는 앞쪽 (Pi 카메라는 낮게 정면이라 아래 끝이 바닥 접점이다). 화면 아래로 잘렸으면 못 쓴다
    if (d.bbox[3] < 990.0) {
      d.base = recycler::floor_point(out.frame, d.cx(), d.bbox[3]);
      // 보정: 카메라가 바닥에서 5.6 cm 라 바닥 투영은 거리에 민감하고 (1.7 m 에서 화소 하나가 약 14 cm) 짧게 나온다 (실측 −9 cm @0.3 m · −16 @0.75 · −28 @1.2).
      //   방위는 맞으므로 카메라에서 본 거리만 되돌린다: r' = (r + 0.02) / 0.85. 모든 물체(품목·회수통·박스)에 같게. 실기는 다시 맞춘다 (kPiRange*)
      if (d.base) {
        const auto cam = out.frame.base_from_camera.translation;
        const double dx = d.base->x - cam.x, dy = d.base->y - cam.y, r = std::hypot(dx, dy);
        if (r > 1e-6) {
          const double scale = ((r + kPiRangeOffset) / kPiRangeGain) / r;
          d.base = Vector3{cam.x + dx * scale, cam.y + dy * scale, d.base->z};
        }
      }
    }
  }
  return out;
}

// ---- 비동기 관측: 미션 동안 손목·Pi 영상을 번갈아 검출기에 계속 보낸다 (멈춰 서서 기다리지 않는다).
//   응답에는 찍은 때 자세가 실려 오므로 몸이 그 사이 움직였어도 지도 자리가 맞다 → 큐에 넣고, 미션 스레드가 wait 하는 동안 기억에 넣는다
void Recycler::start_observer() {
  stop_observer();
  {
    std::lock_guard<std::mutex> lock(observed_mutex_);
    observed_.clear();
  }
  mission_thread_ = std::this_thread::get_id();
  observing_.store(true);
  observer_ = std::thread([this] { observe_loop(); });
}

void Recycler::stop_observer() {
  observing_.store(false);
  if (observer_.joinable()) observer_.join();
}

void Recycler::observe_loop() {
  double after_rs = 0.0, after_pi = 0.0;
  bool pi_turn = false;
  while (observing_.load() && !stopping()) {
    std::string error;
    auto view = pi_turn ? capture_pi(after_pi, true, error) : capture_rs(after_rs, true, error);
    pi_turn = !pi_turn;
    if (!view) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }
    (view->pi ? after_pi : after_rs) = view->frame.color.header.stamp + 1e-6;  // 같은 영상을 두 번 보내지 않는다
    std::lock_guard<std::mutex> lock(observed_mutex_);
    observed_.push_back(std::move(*view));
    while (observed_.size() > kObservedMax) observed_.pop_front();  // 미션 스레드가 오래 안 비우면 옛것부터 버린다
  }
}

void Recycler::absorb_observations() {
  if (std::this_thread::get_id() != mission_thread_) return;  // 기억은 미션 스레드만 고친다
  std::deque<Look> taken;
  {
    std::lock_guard<std::mutex> lock(observed_mutex_);
    if (observed_.empty()) return;
    taken.swap(observed_);
  }
  for (auto& view : taken) {
    if (!to_now(view)) remember(view);
    publish_seen(view, std::nullopt);  // viz: 카메라마다 검출 박스·fps
  }
}

bool Recycler::pause(double seconds, bool observer) {
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
  while (std::chrono::steady_clock::now() < until) {
    if (stopping() || (observer && !observing_.load())) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  return !stopping() && !(observer && !observing_.load());
}

void Recycler::publish_seen(const Look& view, const std::optional<Detection>& locked) {
  // lock on 한 대상은 지도 자리로 기억해 둔다 — 비동기 관측이 lock 없이 올리는 영상에서도 같은 자리의 상자에 LOCK 을 이어 그린다 (안 그러면 17 fps 로 덮여 사라진다)
  if (locked && locked->base) {
    if (const auto at = to_map(*locked->base)) lock_shown_ = {*at, std::chrono::steady_clock::now()};
  }
  const bool lock_fresh = !locked && lock_shown_ && std::chrono::steady_clock::now() - lock_shown_->second < std::chrono::milliseconds(1500);
  srf::Json out = srf::Json::object();
  out["camera"] = view.pi ? "pi" : "realsense";  // viz 가 그 카메라 화면에 그린다
  out["objects"] = srf::Json::array();
  for (const auto& d : view.seen.objects) {
    srf::Json o = srf::Json::object();
    o["category"] = d.category;
    o["label"] = d.label;
    o["bbox"] = box_json(d.bbox);
    if (d.image_angle_deg) o["angle"] = *d.image_angle_deg;  // 화면 속 긴 축 (도) — viz 가 선으로 그린다
    if (locked && d.bbox == locked->bbox) o["locked"] = true;
    else if (lock_fresh && d.base && !view.seen.objects.empty()) {
      if (const auto at = to_map(*d.base); at && std::hypot(at->x - lock_shown_->first.x, at->y - lock_shown_->first.y) < 0.10) o["locked"] = true;
    }
    for (const auto& [box, why] : rejected_) {  // 대상 종류인데 고르지 않은 까닭 (viz 가 상자에 적는다)
      if (box == d.bbox) o["rejected"] = why;
    }
    out["objects"].push(std::move(o));
  }
  out["tags"] = srf::Json::array();
  for (const auto& t : view.seen.tags) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["bbox"] = box_json(t.bbox);
    out["tags"].push(std::move(o));
  }
  try {  // 그리퍼 끝이 화면에 비친 자리 (카메라는 그리퍼 옆에 있다)
    const auto tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
    if (const auto at = recycler::project(view.frame, tcp)) {
      out["gripper"] = srf::Json::array();
      out["gripper"].push(static_cast<std::int64_t>(std::lround((*at)[0])));
      out["gripper"].push(static_cast<std::int64_t>(std::lround((*at)[1])));
    }
  } catch (const std::exception&) {
  }
  publish<srf::msgs::String>("recycle/seen", srf::msgs::String{out.dump()});
}

// 사방 라이다 최소 거리 (팔 링크 둘레 점은 뺀다) — 제자리에서 돌아도 되나
// 라이다 점 (base_scan) 이 로봇 몸 네모 안인가 — 상판에 떨어진 물체가 라이다 높이에 걸려 늘 0.22 m 장애물로 보여 어디서도 돌지 못했다.
//   몸 안의 점은 로봇 위에 있는 것이지 로봇이 부딪힐 것이 아니다
bool Recycler::in_own_body(double x, double y) const {
  double lidar_x = -0.024;
  try {
    lidar_x = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation.x;
  } catch (const std::exception&) {
  }
  const double bx = x + lidar_x;  // base_link x
  return bx > kBodyRear - 0.01 && bx < kBodyFront + 0.01 && std::abs(y) < kBodyHalfWidth + 0.01;
}

// 쥔 물체 자리 (그 프레임의 그리퍼 끝) — 쥐고 있을 때만. 쥔 물체는 그리퍼 아래로 늘어져 라이다 높이 (12.2 cm) 에 걸린다:
//   라이다가 그것을 0.21 m 장애물로 봐 어디서도 돌지 못했다 → 라이다 판단에서 이 둘레 kHeldMargin 을 뺀다
std::optional<Vector3> Recycler::held_at(const std::string& frame) const {
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    if (holding_.empty()) return std::nullopt;
  }
  try {
    return tf_buffer_.lookup_transform(frame, "end_effector_link").transform.translation;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

double Recycler::around_clearance() const {
  const auto held = held_at("base_scan");
  std::vector<Vector3> arm;
  for (const char* link : {"link3", "link4", "link5", "end_effector_link"}) {
    try {
      arm.push_back(tf_buffer_.lookup_transform("base_scan", link).transform.translation);
    } catch (const std::exception&) {
    }
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_seen_ || scan_.angle_increment == 0.0) return 10.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
    const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
    const double r = scan_.ranges[i];
    if (!std::isfinite(r) || r <= scan_.range_min) continue;
    const double x = r * std::cos(angle), y = r * std::sin(angle);
    bool on_arm = (held && std::hypot(x - held->x, y - held->y) < kHeldMargin) || in_own_body(x, y);
    for (const auto& a : arm) on_arm = on_arm || std::hypot(x - a.x, y - a.y) < kArmMargin;
    if (!on_arm && r < best) {
      best = r;
      around_point_ = Vector3{x, y, 0.0};
    }
  }
  return best;
}

// 제자리 회전: 몸 둘레에 박스·벽이 가까우면 (돌면 몸 모서리가 닿는다) 먼저 그 반대쪽으로 조금 물러난다. 그래도 가까우면 돌지 않는다
bool Recycler::turn_safely(double degrees, std::string& error) {
  if (around_clearance() < kTurnClear) {
    std::string ignore;
    (void)move_base(-jitter(0.08, 0.18), 0.0, true, ignore);  // 조금 물러난다 (매번 같은 자리에 서지 않게)
    if (around_clearance() < kTurnClear) {  // 뒤가 막혔다: 앞으로 조금 (앞이 트였으면) — 뒤만 물러서다 벽 모서리에서 영영 못 돌았다
      (void)move_base(jitter(0.10, 0.20), 0.0, true, ignore);
    }
    if (around_clearance() < kTurnClear) {
      const double c = around_clearance();
      const auto held = held_at("base_scan");
      error = "몸 둘레가 좁아 돌 수 없다 (라이다 " + fixed(c) + " m · 가장 가까운 점 (라이다) " + xyz(around_point_) +
              (held ? " · 쥔 물체 끝 " + xyz(*held) : std::string()) + ")";
      return false;
    }
  }
  return move_base(0.0, degrees, false, error, 0.5);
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

// 지도 좌표 (x, y) 로 Nav2. yaw 가 없으면 가는 방향으로 선다
// 가고 싶은 곳이 먼저: Nav2 로 간다 → 가다가 앞이 막혀 서 있으면 (라이다) 막은 것이 박스인지 본다 (라이다 점을 Pi 영상 박스 상자에 겹쳐 본다).
//   박스면 팔로 옆으로 밀어 길을 내고 같은 곳으로 다시, 박스가 아니면 (벽·회수통) 실패 — 부른 쪽이 되돌아가거나 다른 길로.
//   (전역 계획은 지도 벽만 보고 박스를 지나는 길을 낸다 → 로컬은 막혀 복구만 되풀이하다 60 s 를 넘겼다)
bool Recycler::navigate_to(double x, double y, std::optional<double> yaw, std::string& error) {
  bool made_room = false;
  for (int pushes = 0;; ++pushes) {
    nav_blocked_ = false;
    if (nav2_goal(x, y, yaw, error)) return true;
    if (stopping()) return false;
    if (!nav_blocked_) {
      // 구석에 끼어 제자리에서 못 돈다 (몸이 벽에 닿는다) → 앞뒤 중 넓은 쪽으로 15 cm 나가 틈을 내고 한 번 더
      if (made_room) return false;
      made_room = true;
      const double front = front_clearance(), rear = rear_clearance();
      logger().info("Recycler: [nav] Nav2 실패 (%s) → 틈을 낸다: 앞 %.2f m · 뒤 %.2f m", error.c_str(), front, rear);
      std::string ignore;
      if (front - kFrontStop > rear) {
        (void)move_base(std::clamp(front - kFrontStop, 0.0, 0.15), 0.0, true, ignore);
      } else {
        (void)move_base(-std::clamp(rear - kRearStop, 0.0, 0.15), 0.0, true, ignore);
      }
      --pushes;
      continue;
    }
    if (pushes >= kMaxPushes) return false;
    (void)front_clearance();  // 막은 점 (block_point_) 을 지금 것으로
    const auto box = box_blocking(nullptr);
    if (!box) {
      logger().info("Recycler: [nav] 앞을 막은 것이 박스가 아니다 (%s) → 되돌아간다", block_point_ ? xyz(*block_point_).c_str() : "점 없음");
      error = "가는 길이 막혔다 (박스가 아니다)";
      return false;
    }
    bool holding = false;
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      holding = !holding_.empty();
    }
    const double side = std::abs(box->base->y) > 0.03 ? (box->base->y > 0.0 ? 1.0 : -1.0)
                                                       : (side_clearance(true) >= side_clearance(false) ? 1.0 : -1.0);
    logger().info("Recycler: [nav] 가는 길을 박스가 막았다 %s → 팔로 %s 으로 밀고 다시 간다", xyz(*box->base).c_str(), side > 0 ? "왼쪽" : "오른쪽");
    if (!push_box(*box, side, holding, error)) return false;
    if (!move_joints(kSearchPose, holding ? -1.0 : kGripOpen, error, kCarrySpeed)) return false;
  }
}

bool Recycler::nav2_goal(double x, double y, std::optional<double> yaw, std::string& error) {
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
  // 거의 다 왔는데 (25 cm 안) 마지막 방향 돌기가 막혀 (몸이 벽·회수통에 닿는다 — 충돌 감시가 세운다) 2 s 서 있으면 도착으로 본다.
  //   방향·남은 거리는 뒤따르는 가까운 접근 (Pi·lock on 폐루프) 이 맞춘다
  std::optional<Vector3> near_at;
  double near_since = 0.0;
  std::optional<Vector3> stuck_at;  // 앞이 막힌 채 서 있기 시작한 자리 (odom)
  double stuck_since = 0.0, stuck_heading = 0.0;
  while (true) {
    result = handle->result(0.05);
    if (result.status != srf::GoalStatus::Accepted) break;
    absorb_observations();  // 움직이는 동안 관측을 지도 마커로
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link").transform.translation;
      const auto spot = to_map({0.0, 0.0, 0.0});
      if (std::hypot(t.x - x, t.y - y) < 0.25 && spot) {
        if (!near_at || std::hypot(spot->x - near_at->x, spot->y - near_at->y) > 0.02) {
          near_at = spot;
          near_since = now();
        } else if (now() - near_since > 2.0) {
          try {
            (void)handle->cancel();
          } catch (const std::exception&) {
          }
          stop_base();
          logger().info("Recycler: [nav] 목표 %.2f m 앞에서 마지막 방향 돌기가 막혔다 → 도착으로 본다", std::hypot(t.x - x, t.y - y));
          return true;
        }
      } else {
        near_at.reset();
      }
    } catch (const std::exception&) {
    }
    // 앞이 막힌 채 (라이다 kFrontStop 안) 2 s 넘게 거의 안 움직였다 → 멈추고 무엇이 막았나 본다
    //   (제자리에서 도는 중은 자리가 같아도 방향이 바뀐다 — 막힌 것이 아니다)
    const auto here = to_map({0.0, 0.0, 0.0});
    const auto ahead = to_map({1.0, 0.0, 0.0});
    const double heading_now = here && ahead ? std::atan2(ahead->y - here->y, ahead->x - here->x) : 0.0;
    // Nav2 는 기억한 물체 둘레를 지운 스캔으로 길을 내 박스를 지나는 길로 온다 → 원본 라이다로 앞이 막혔고 그 점이 기억한 박스면 바로 세우고 민다
    if (front_clearance() < kFrontStop && box_blocking(nullptr)) {
      try {
        (void)handle->cancel();
      } catch (const std::exception&) {
      }
      stop_base();
      nav_blocked_ = true;
      error = "Nav2: 가는 길에 박스";
      return false;
    }
    if (here && front_clearance() < kFrontStop) {
      const bool moved = stuck_at && (std::hypot(here->x - stuck_at->x, here->y - stuck_at->y) > 0.03 ||
                                      std::abs(std::remainder(heading_now - stuck_heading, 2.0 * kPi)) > 0.1);
      if (!stuck_at || moved) {
        stuck_at = here;
        stuck_heading = heading_now;
        stuck_since = now();
      } else if (now() - stuck_since > 2.0) {
        try {
          (void)handle->cancel();
        } catch (const std::exception&) {
        }
        stop_base();
        nav_blocked_ = true;
        error = "Nav2: 앞이 막혀 섰다";
        return false;
      }
    } else {
      stuck_at.reset();
    }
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
// 앞 라이다 점(몸 앞 통로 안 가장 가까운 것)이 stop_x 가 될 때까지 3 cm/s 로 붙는다 (kFrontStop 보다 가까이 — 박스를 밀거나 회수통에 넣을 때).
//   front: 들어올 때 추정, 나갈 때 라이다로 잰 앞면 x (base_link)
// 바로 정면 (|y| < 6 cm) 라이다 점들의 x 가운데값 (base_link) — 회수통 앞 벽까지. 통로 전체 최솟값은 모서리·옆 물체를 집었다
std::optional<double> Recycler::front_wall() const {
  double offset = 0.0;
  try {
    offset = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation.x;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  std::vector<double> xs;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scan_seen_ || scan_.angle_increment == 0.0) return std::nullopt;
    for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
      const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
      const double r = scan_.ranges[i];
      if (!std::isfinite(r) || r <= scan_.range_min) continue;
      const double x = r * std::cos(angle), y = r * std::sin(angle);
      if (x > 0.0 && x < 0.6 && std::abs(y) < 0.06) xs.push_back(x + offset);
    }
  }
  if (xs.empty()) return std::nullopt;
  std::nth_element(xs.begin(), xs.begin() + static_cast<long>(xs.size() / 2), xs.end());
  return xs[xs.size() / 2];
}

// 몸 뒤 끝에서 바로 뒤 (몸 폭 안) 가장 가까운 라이다 점까지 (m). 몸 뒤 끝 = base_link -0.197 (바퀴 축 뒤로 길다)
double Recycler::rear_clearance() const {
  double lidar_x = -0.024;
  try {
    lidar_x = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation.x;
  } catch (const std::exception&) {
  }
  const double rear = kBodyRear - lidar_x;  // 라이다 좌표에서 몸 뒤 끝 (음수)
  std::lock_guard<std::mutex> lock(mutex_);
  if (!scan_seen_ || scan_.angle_increment == 0.0) return 10.0;
  double best = 10.0;
  for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
    const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
    const double r = scan_.ranges[i];
    if (!std::isfinite(r) || r <= scan_.range_min) continue;
    const double x = r * std::cos(angle), y = r * std::sin(angle);
    if (x < rear && std::abs(y) < kCorridor) best = std::min(best, rear - x);
  }
  return best;
}

// 몸 예측 충돌: 이 속도로 dt 동안 움직인 몸 (네모 + 여유) 안에 라이다 점이 들어가나 (팔 둘레·대상 둘레 점은 뺀다).
//   Nav2 footprint 검사와 같은 생각을 가까운 주행 (lock on 접근·회수통 접근) 에 — 옆·모서리로 박스를 긁던 것을 막는다
bool Recycler::would_hit(const srf::msgs::Twist& twist, double dt, const std::optional<Vector3>& target, double margin) const {
  std::vector<Vector3> arm;
  for (const char* link : {"link3", "link4", "link5", "end_effector_link"}) {
    try {
      arm.push_back(tf_buffer_.lookup_transform("base_link", link).transform.translation);
    } catch (const std::exception&) {
    }
  }
  double lx = -0.024, ly = 0.0;
  try {
    const auto t = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation;
    lx = t.x;
    ly = t.y;
  } catch (const std::exception&) {
  }
  std::vector<std::pair<double, double>> points;  // base_link
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scan_seen_ || scan_.angle_increment == 0.0) return false;
    for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
      const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
      const double r = scan_.ranges[i];
      if (!std::isfinite(r) || r <= scan_.range_min || r > 0.8) continue;
      points.emplace_back(lx + r * std::cos(angle), ly + r * std::sin(angle));
    }
  }
  const auto held = held_at("base_link");
  const auto ignored = [&](double x, double y) {
    if (target && std::hypot(x - target->x, y - target->y) < margin) return true;
    if (held && std::hypot(x - held->x, y - held->y) < kHeldMargin) return true;
    if (x > kBodyRear - 0.01 && x < kBodyFront + 0.01 && std::abs(y) < kBodyHalfWidth + 0.01) return true;  // 지금 몸 안 = 상판 위 물체
    for (std::size_t k = 0; k + 1 < arm.size(); ++k) {
      const double ax = arm[k].x, ay = arm[k].y, bx = arm[k + 1].x, by = arm[k + 1].y;
      const double len2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
      const double t = len2 > 1e-9 ? std::clamp(((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / len2, 0.0, 1.0) : 0.0;
      if (std::hypot(x - (ax + t * (bx - ax)), y - (ay + t * (by - ay))) < kArmMargin) return true;
    }
    return false;
  };
  constexpr double kPad = 0.03;
  for (int k = 1; k <= 5; ++k) {
    const double t = dt * k / 5.0, th = twist.angular.z * t;
    const double px = std::abs(twist.angular.z) > 1e-6 ? twist.linear.x / twist.angular.z * std::sin(th) : twist.linear.x * t;
    const double py = std::abs(twist.angular.z) > 1e-6 ? twist.linear.x / twist.angular.z * (1.0 - std::cos(th)) : 0.0;
    const double c = std::cos(th), sn = std::sin(th);
    for (const auto& [x, y] : points) {
      if (ignored(x, y)) continue;
      const double dx = x - px, dy = y - py;  // 움직인 몸 좌표로
      const double bx = c * dx + sn * dy, by = -sn * dx + c * dy;
      if (bx > kBodyRear - kPad && bx < kBodyFront + kPad && std::abs(by) < kBodyHalfWidth + kPad) {
        block_point_ = Vector3{x, y, 0.0};  // 몸이 닿을 점 — 막은 것이 (기억한) 박스인지 이 점으로 본다 (옆·대각선 박스도)
        return true;
      }
    }
  }
  return false;
}

// 다음 한 걸음 속도를 몸 예측으로 거른다: 닿으면 돌기만 → 가기만 → 멈춤. 멈췄으면 true (막혔다)
bool Recycler::safe_twist(srf::msgs::Twist& twist, const std::optional<Vector3>& target, double margin) const {
  if (!would_hit(twist, kServoStep, target, margin)) return false;
  srf::msgs::Twist turn_only = twist, go_only = twist;
  turn_only.linear.x = 0.0;
  go_only.angular.z = 0.0;
  if (twist.angular.z != 0.0 && !would_hit(turn_only, kServoStep, target, margin)) {
    twist = turn_only;
    return false;
  }
  if (twist.linear.x != 0.0 && !would_hit(go_only, kServoStep, target, margin)) {
    twist = go_only;
    return false;
  }
  twist = srf::msgs::Twist{};
  return true;
}

// 집기 자리 맞추기: 몸을 meters 만큼 (앞 + / 뒤 −) 천천히. 앞으로 갈 때는 몸 앞 끝과 앞 라이다 점 (대상 물체 둘레는 뺀다) 이 4 cm 가 될 때까지만
//   — move_base 는 앞 0.24 m 에서 서서 벽에 붙은 물체 쪽으로는 거의 못 갔다
bool Recycler::shift_for_grasp(double meters, const Vector3& target) {
  const auto start = to_map({0.0, 0.0, 0.0});
  if (!start) return false;
  for (int k = 0; k < 200 && !stopping(); ++k) {
    const auto here = to_map({0.0, 0.0, 0.0});
    if (!here) break;
    if (std::hypot(here->x - start->x, here->y - start->y) >= std::abs(meters) - 0.003) break;
    if (meters > 0.0) {
      const double front = front_clearance(target, kTargetMargin);  // 라이다 좌표 x (몸 앞 끝은 kBodyFront - 라이다 x)
      double lidar_x = -0.024;
      try {
        lidar_x = tf_buffer_.lookup_transform("base_link", "base_scan").transform.translation.x;
      } catch (const std::exception&) {
      }
      if (front + lidar_x - kBodyFront < 0.04) break;
    } else if (rear_clearance() < kRearStop) {
      break;
    }
    srf::msgs::Twist step;
    step.linear.x = meters > 0.0 ? 0.03 : -0.03;
    publish<srf::msgs::Twist>("cmd_vel_recycle", step);
    if (!wait(0.05)) break;
  }
  stop_base();
  const auto end = to_map({0.0, 0.0, 0.0});
  return end && std::hypot(end->x - start->x, end->y - start->y) > 0.005;
}

bool Recycler::creep_to(double stop_x, double& front) {
  for (int k = 0; k < 80; ++k) {
    (void)front_clearance();
    if (block_point_) front = block_point_->x;
    if (front <= stop_x) break;
    srf::msgs::Twist creep;
    creep.linear.x = 0.03;
    publish<srf::msgs::Twist>("cmd_vel_recycle", creep);
    if (!wait(0.1)) {
      stop_base();
      return false;
    }
  }
  stop_base();
  return true;
}

bool Recycler::push_box(const Detection& box, double side, bool holding, std::string& error) {
  // 헛밀기 차단: 같은 자리 (kPushSpot 안) 를 이미 kMaxSameSpotPushes 번 밀었는데 또 막혔다 → 밀리지 않는 것 (벽·기둥·헛 박스 기억).
  //   navigate_to 의 횟수 제한은 부를 때마다 처음부터라, 바깥 반복이 다시 부르면 같은 기둥을 끝없이 밀었다 (교착)
  if (const auto spot = to_map(*box.base)) {
    auto known = std::find_if(pushed_at_.begin(), pushed_at_.end(),
                              [&](const std::pair<Vector3, int>& p) { return std::hypot(p.first.x - spot->x, p.first.y - spot->y) < kPushSpot; });
    if (known != pushed_at_.end() && known->second >= kMaxSameSpotPushes) {
      boxes_.erase(std::remove_if(boxes_.begin(), boxes_.end(), [&](const Box& k) { return std::hypot(k.at.x - spot->x, k.at.y - spot->y) < kBoxGate; }),
                   boxes_.end());
      publish_memory();
      logger().info("Recycler: [push_box] 지도 %s 는 이미 %d번 밀었는데 그대로다 → 박스가 아니다 (벽·기둥) — 밀지 않는다", xyz(*spot).c_str(), known->second);
      error = "같은 자리를 밀어도 그대로다 (박스가 아니다)";
      return false;
    }
    if (known == pushed_at_.end()) {
      pushed_at_.emplace_back(*spot, 1);
    } else {
      ++known->second;
    }
  }
  if (const auto odom = to_map(*box.base)) {  // 밀면 자리가 바뀐다 → 옛 자리는 잊고 다음에 보면 다시 배운다
    boxes_.erase(std::remove_if(boxes_.begin(), boxes_.end(), [&](const Box& k) { return std::hypot(k.at.x - odom->x, k.at.y - odom->y) < kBoxGate; }),
                 boxes_.end());
    publish_memory();
  }
  // 팔이 옆으로 ±20 cm 쓸 수 있는 건 앞 0.21 m 까지다 → 먼저 박스 앞면이 0.19 m 가 될 때까지 천천히 붙는다 (라이다로 잰다, 몸 앞 끝 0.14)
  double front = box.base->x;
  if (!creep_to(0.19, front)) return false;
  const double x = std::min(front, box.base->x) + 0.03;  // 앞면에서 3 cm 안쪽 (박스를 걸고 민다)
  // 팔이 닿는 옆 끝은 앞 0.21 m 에서 ±0.2 m → 쓰는 구간을 그 안으로 (박스가 한쪽에 치우쳐 있으면 덜 쓸지만 IK 실패는 없다)
  const double from = std::clamp(box.base->y - side * 0.15, -0.18, 0.18), to = std::clamp(box.base->y + side * 0.15, -0.18, 0.18);
  // 박스(20.5 cm)는 팔이 넘어갈 수 없을 만큼 높다 → 위로 넘지 않고 박스 옆 낮은 곳으로 바로 내려가 옆으로 쓴다.
  //   물체를 쥐고 있으면 그대로 쥔 채 (닫지 않는다) 조금 높게 — 쥔 물체가 바닥에 끌리지 않게 (서 있던 캔은 손 아래로 9 cm)
  const double low = holding ? kBoxHeight * 0.6 : kBoxHeight * 0.4;
  const std::vector<double> pitches{20.0, 10.0, 0.0, 30.0, 40.0, 50.0};
  set_phase("push_box", std::string("박스가 길을 막았다 → 그리퍼로 ") + (side > 0 ? "왼쪽" : "오른쪽") + "으로 민다");
  if (!holding && !grip(kGripClosed, error)) return false;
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
  // grip 이 닫기보다 작으면 (-1) "그대로" → NaN: 컨트롤러가 그 관절은 건드리지 않는다
  command.position = {q[0], q[1], q[2], q[3], grip >= kGripClosed ? grip : std::numeric_limits<double>::quiet_NaN()};
  publish<srf::msgs::JointState>("arm_joint_command", command);
}

// 정렬: 그리퍼는 팔 방향과 직각으로 벌어진다 (최대 7 cm) → 누운 물체는 긴 축이 팔 방향과 허용 각도 안이어야 쥔다.
//   긴 축은 lock on 접근을 마친 영상 (비스듬히 0.2 m) 에서 — 검출기가 낸 화면 속 긴 축을 바닥에 투영한 것 (없으면 깊이 덩어리 주축).
//   어긋났으면 물체를 건드리지 않고 로봇이 물체 긴 축 위로 돌아가 서서 다시 lock on 으로 다가간다 (최대 kMaxRepositions).
//   (위에서 내려다보기·끝을 쳐서 돌리기는 걷어냈다: 가까이 위에서는 검출이 안 되고 깊이는 그리퍼에 가리며, 치면 팔이 몸에 걸리고 물체가 튄다)
bool Recycler::align_item(Detection& target, Look& view, Vector3& where, std::string& error) {
  int nudges = 0;
  for (int move = 0;; ++move) {
    if (stopping()) return false;
    const bool standing = 2.0 * where.z > kStandingTop && !(target.elongation >= kElongated && 2.0 * where.z <= kStandingGraspMax);
    const double arm_yaw = std::atan2(where.y, where.x + kArmYawX);
    double diff = target.axis_yaw - arm_yaw;
    diff = std::atan2(std::sin(2 * diff), std::cos(2 * diff)) / 2;  // 축은 앞뒤가 같다: -90~90°
    // 허용 각도: 손가락 사이를 지나는 선이 누운 원기둥(지름 d)을 가로지르는 길이 d / cos(어긋난 각) 이 그리퍼 폭 안 —
    //   닫히는 손가락이 물체를 돌려 맞추며 쥔다 (물리 시험: 캔·페트 45° 까지). 캔(5.25 cm)이면 약 36°
    const double long_side = std::clamp(std::max(target.size[0], target.size[1]), 0.05, 0.20);
    // 캔·페트는 지름을 안다 (실측 5.25 · 5.28 cm): 깊이로 잰 짧은 변은 투명 페트·가까운 거리에서 흔들려 허용 각이 22° 까지 줄었다 (4번 정렬 실패)
    const bool round = target.category == "can" || target.category == "pet";
    const double short_side = round ? 0.053 : std::clamp(long_side / std::max(1.0, target.elongation), 0.03, 0.06);
    double tolerance = std::acos(std::clamp(short_side / kJawOpening, 0.0, 1.0));
    if (target.category == "paper") {
      // 종이팩은 네모 (≈4.8 × 9.6 cm): θ 돌면 손가락이 가로지를 폭 = 짧은 변·cosθ + 긴 변·sinθ — 11° 쯤에서 벌어짐 (6.5 cm) 을 넘는다.
      //   원기둥처럼 닫히는 손가락이 돌려 맞춰 주지 않는다 (원기둥 공식 42° 로 봐 빈손이 났다)
      const double w = std::clamp(short_side, 0.03, 0.05), l = std::clamp(long_side, 0.08, 0.12);
      tolerance = 0.0;
      for (double a = 0.0; a < 0.6; a += 0.005) {
        if (w * std::cos(a) + l * std::sin(a) > kJawOpening * 0.95) break;
        tolerance = a;
      }
    }
    if (standing || target.elongation < kElongated || std::abs(diff) < tolerance) {
      if (move > 0) set_phase("align", "팔 방향과 나란해졌다 (" + std::to_string(move) + "번 돌아가 섬)");
      return true;
    }
    if (move == kMaxRepositions) {
      error = "정렬: " + std::to_string(kMaxRepositions) + "번 돌아가 서도 긴 축이 팔 방향과 " + fixed(diff / kDeg, 0) + "° 어긋난다";
      return false;
    }
    // 먼저 그 자리에서 팔로 한쪽 끝을 옆으로 툭 쳐 돌린다 (돌아가 서기보다 빠르고, 박스 옆처럼 좁아도 된다). 다시 보고 아직이면 또, 그래도면 돌아가 선다
    if (nudges < kMaxNudges) {
      ++nudges;
      if (!nudge_item(target, view, where, diff, long_side, short_side, error)) {
        if (stopping()) return false;
        logger().info("Recycler: [nudge] 실패: %s → 돌아가 서기로", error.c_str());
        error.clear();
        nudges = kMaxNudges;
        (void)move_joints(kSearchPose, kGripOpen, error, 1.5);
        error.clear();
      } else if (!approach_item(target, view, where, error)) {  // 밀면 물체가 몸 쪽으로 오기도 한다 → 다시 lock on 으로 집는 거리에 선다
        return false;
      }
      --move;  // 돌아가 서기 횟수는 아니다
      continue;
    }
    if (!reposition_along_axis(target, where, diff, error)) return false;
    if (!approach_item(target, view, where, error)) return false;
  }
}

// 로봇 상판에 떨어진 물체 집기: 다가가지 않고 그 자리 (base_link) 위에서 거의 수직으로 내려가 쥐고 든다.
//   높이는 깊이로 잰 가운데 (상판 9~14 cm 위) — 팔 범위 안이면 MoveIt 이 자세를 찾는다
bool Recycler::pick_from_deck(const Detection& target, const Vector3& where, std::string& error) {
  set_phase("pick", "로봇 상판에 떨어진 " + target.label + " → 그 자리에서 집는다 " + xyz(where));
  logger().info("Recycler: [deck] 상판 물체 %s/%s %s", target.category.c_str(), target.label.c_str(), xyz(where).c_str());
  const Vector3 grasp{where.x, where.y, std::max(where.z, kDeckTop + 0.02)};  // 상판 윗면 (0.094) + 2 cm — 깊이 높이가 낮게 나와도 상판을 치지 않게
  const std::vector<double> pitches{88.0, 80.0, 70.0, 60.0, 50.0, 40.0};
  if (!grip(kGripOpen, error)) return false;
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.07}, pitches, kGripOpen, error)) return false;
  if (!move_pose(grasp, pitches, kGripOpen, error, 0.5)) return false;
  if (!grip(kGripClosed, error) || !wait(0.3)) return false;
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.08}, {88.0, 80.0, 70.0, 60.0, 50.0, 40.0, 30.0}, -1.0, error, kCarrySpeed)) return false;
  return move_joints(kSearchPose, -1.0, error, kCarrySpeed);
}

// 누운 물체 돌리기: 팔에 가까운 끝을 그리퍼(닫고 낮게)로 축에 직각으로 밀어 물체를 diff 만큼 반대로 돌린다 → 다시 보고 축을 고친다.
//   미는 거리 ≈ 반 길이 × 돌릴 각 (끝이 그만큼 돌아간다)
bool Recycler::nudge_item(Detection& target, Look& view, Vector3& where, double diff, double length, double width, std::string& error) {
  double ux = std::cos(target.axis_yaw), uy = std::sin(target.axis_yaw);
  if (ux * where.x + uy * where.y > 0.0) {  // u: 가운데 → 로봇(팔) 쪽 끝
    ux = -ux;
    uy = -uy;
  }
  const double turn = -diff;                       // 돌릴 각 (반시계 +)
  const double sign = turn > 0.0 ? 1.0 : -1.0;
  const double nx = -uy * sign, ny = ux * sign;    // 끝을 미는 방향: u 를 돌릴 쪽으로 90°
  const double half = length * 0.5, reach = half * 0.7;
  const double stroke = std::clamp(half * std::abs(turn) * 0.9, 0.03, 0.08);
  // 한쪽 끝을 n 쪽으로 밀든, 반대쪽 끝을 -n 쪽으로 밀든 같은 쪽으로 돈다 → 팔이 닿는 (앞 0.12~0.25 m) 쪽을 고른다
  Vector3 end, from, to;
  double best = 1e18;
  for (const double e : {1.0, -1.0}) {
    const Vector3 c{where.x + e * ux * reach, where.y + e * uy * reach, 0.025};
    const Vector3 f{c.x - e * nx * (width * 0.5 + 0.03), c.y - e * ny * (width * 0.5 + 0.03), c.z};
    const Vector3 t{c.x + e * nx * stroke, c.y + e * ny * stroke, c.z};
    const auto out = [](const Vector3& v) { return std::max(0.0, 0.12 - v.x) + std::max(0.0, v.x - 0.25) + std::max(0.0, std::abs(v.y) - 0.15); };
    const double cost = out(f) + out(t);
    if (cost < best) {
      best = cost;
      end = c;
      from = f;
      to = t;
    }
  }
  set_phase("align", "긴 축이 팔 방향과 " + fixed(diff / kDeg, 0) + "° 어긋남 → 팔로 끝을 " + fixed(stroke * 100, 0) + " cm 밀어 돌린다");
  logger().info("Recycler: [nudge] 물체 %s 축 %.0f° 어긋남 %.0f° → 끝 %s 를 %s 에서 %s 로", xyz(where).c_str(), target.axis_yaw / kDeg, diff / kDeg, xyz(end).c_str(),
                xyz(from).c_str(), xyz(to).c_str());
  const std::vector<double> pitches{80.0, 70.0, 88.0, 60.0, 50.0, 40.0, 30.0, 20.0};
  if (!grip(kGripClosed, error)) return false;
  if (!move_pose({from.x, from.y, from.z + 0.06}, pitches, -1.0, error)) return false;
  if (!move_pose(from, pitches, -1.0, error, 0.5)) return false;
  if (!move_pose(to, pitches, -1.0, error, 0.3)) return false;
  if (!move_pose({to.x, to.y, to.z + 0.08}, pitches, -1.0, error)) return false;
  // 다시 본다: 고개를 물체 쪽으로 숙이고, 기억한 자리 (바닥 또는 화면) 가까운 그 종류
  Joints pose = kSearchPose;
  pose[0] = std::atan2(where.y, where.x + kArmYawX);
  pose[3] = std::min(kTiltMax, kSearchPose[3] + kNearTilt);
  if (!move_joints(pose, kGripOpen, error, 1.5)) return false;
  auto seen = look(error);
  if (!seen) return false;
  view = std::move(*seen);
  const auto at = recycler::project(view.frame, where);
  std::optional<Detection> found;
  double found_gap = 1e18;
  for (const auto& d : view.seen.objects) {
    if (d.category != kind_) continue;
    double gap = d.base ? std::hypot(d.base->x - where.x, d.base->y - where.y) / 0.15 : 1e9;
    if (at) gap = std::min(gap, std::hypot(d.cx() - (*at)[0], d.cy() - (*at)[1]) / kImageGate);
    if (gap < 1.0 && gap < found_gap) {
      found_gap = gap;
      found = d;
    }
  }
  if (!found || !found->base) {
    error = "정렬: 밀어 돌린 뒤 물체가 안 보인다";
    return false;
  }
  target = *found;
  where = *found->base;
  logger().info("Recycler: [nudge] 뒤 물체 %s 축 %.0f°", xyz(where).c_str(), target.axis_yaw / kDeg);
  return true;
}

// 물체 긴 축 위로 돌아가 선다: 로봇 쪽 끝으로 축을 따라 물체 가운데에서 kAxisStandoff — 거기서 물체 쪽으로 돌면 팔 방향이 축과 나란하고,
//   남은 거리는 lock on 접근이 보면서 다가간다. 팔을 접고 → 조금 물러나 → 그 자리로 돌고·가고 → 물체 쪽으로 돌고 고개를 숙인다 (오도메트리로).
//   (가까이 (0.2 m) 서서 돌면 몸 모서리 (도는 반경 ~0.19 m) 가 물체를 쳤다)
// 지도 (map 좌표) 에서 (x, y) 둘레 radius 가 다 비어 있나 (벽·모르는 곳 없음)
bool Recycler::map_free(double x, double y, double radius) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!map_seen_) return true;  // 지도가 없으면 막지 않는다
  const auto& map = map_;
  const double res = map.info.resolution, ox = map.info.origin.position.x, oy = map.info.origin.position.y;
  const int w = static_cast<int>(map.info.width), h = static_cast<int>(map.info.height);
  const int cx = static_cast<int>((x - ox) / res), cy = static_cast<int>((y - oy) / res), reach = static_cast<int>(std::ceil(radius / res));
  for (int dy = -reach; dy <= reach; ++dy) {
    for (int dx = -reach; dx <= reach; ++dx) {
      if (dx * dx + dy * dy > reach * reach) continue;
      const int gx = cx + dx, gy = cy + dy;
      if (gx < 0 || gy < 0 || gx >= w || gy >= h) return false;
      const int v = map.data[static_cast<std::size_t>(gy * w + gx)];
      if (v < 0 || v > 50) return false;
    }
  }
  return true;
}

bool Recycler::reposition_along_axis(Detection& target, Vector3& where, double diff, std::string& error) {
  double ux = std::cos(target.axis_yaw), uy = std::sin(target.axis_yaw);
  if (ux * where.x + uy * where.y > 0.0) {  // u: 물체 가운데 → 로봇 쪽 끝
    ux = -ux;
    uy = -uy;
  }
  const auto item = to_map(where);
  const auto spot = to_map({where.x + ux * kAxisStandoff, where.y + uy * kAxisStandoff, 0.0});
  if (!item || !spot) {
    error = "정렬: TF 없음";
    return false;
  }
  set_phase("align", "긴 축이 팔 방향과 " + fixed(diff / kDeg, 0) + "° 어긋남 → 물체 축 위로 돌아가 선다");
  if (!move_joints(kSearchPose, kGripOpen, error, 1.5)) return false;
  // 돌기 전에 조금 뒤로 뺀다: 대상이 몸 가까이 붙어 있는데 제자리에서 돌면 몸이 그것을 건드려 자리가 틀어진다 (뒤가 막혔으면 그대로)
  {
    std::string back_error;
    (void)move_base(-0.12, 0.0, true, back_error);
    if (stopping()) return false;
  }
  // Nav2 로 축 위 자리에 물체를 보고 선다 (지도 벽·라이다 박스를 피해 돈다 — 제자리 돌기·후진은 박스 옆에서 "몸 둘레가 좁아" 막혔다).
  //   가까운 끝 쪽이 안 되면 먼 끝 쪽. 둘 다 안 되면 예전처럼 제자리에서
  bool placed = false;
  try {
    const auto map_from_base = tf_buffer_.lookup_transform("map", "base_link").transform;
    const auto item_map = srf::tfmath::apply(map_from_base, where);
    // 후보: 축 위 (양 끝) → 축에서 옆으로 17 cm 비킨 비스듬한 자리 (벽을 따라 누운 물체: 축 위에 서면 몸이 벽에 들어간다.
    //   축 0.30 m · 옆 0.17 m 면 팔이 축과 ~29° — 그리퍼가 쥘 수 있는 안). 지도에서 몸 (반경 0.16 m) 이 벽에 안 닿는 첫 자리
    std::vector<std::pair<Vector3, std::string>> spots;
    for (const double side : {0.0, 1.0, -1.0}) {
      for (const double end : {1.0, -1.0}) {
        const double along = side == 0.0 ? kAxisStandoff : 0.30, lateral = side * 0.17;
        spots.emplace_back(Vector3{where.x + end * ux * along - uy * lateral, where.y + end * uy * along + ux * lateral, 0.0},
                           std::string(end > 0 ? "가까운" : "먼") + " 끝" + (side == 0.0 ? "" : side > 0 ? " · 왼쪽으로 비킴" : " · 오른쪽으로 비킴"));
      }
    }
    for (const auto& [spot_base, name] : spots) {
      const auto spot_map = srf::tfmath::apply(map_from_base, spot_base);
      if (!map_free(spot_map.x, spot_map.y, 0.16)) {
        logger().info("Recycler: [align] 자리 %s 지도 (%.2f,%.2f) 는 벽에 닿는다 → 다음", name.c_str(), spot_map.x, spot_map.y);
        continue;
      }
      const double yaw = std::atan2(item_map.y - spot_map.y, item_map.x - spot_map.x);
      logger().info("Recycler: [align] Nav2 축 자리 지도 (%.2f,%.2f) %.0f° (%s)", spot_map.x, spot_map.y, yaw / kDeg, name.c_str());
      std::string nav_error;
      if (navigate_to(spot_map.x, spot_map.y, yaw, nav_error)) {
        placed = true;
        // Nav2 는 20 cm 안이면 도착으로 본다 — 그만큼 어긋나면 팔 방향이 크게 틀어져 종이팩 (허용 ~11°) 은 몇 번을 돌아가 서도 못 맞췄다.
        //   남은 거리를 직접 맞춘다: 자리 쪽으로 돌아 곧게 간다 (가까운 거리 — 천천히, 라이다 앞 10 cm 면 멈춘다)
        if (const auto rest = to_base({spot_map.x, spot_map.y, 0.0}); rest && std::hypot(rest->x, rest->y) > kAlignSpotTolerance) {
          std::string fine_error;
          logger().info("Recycler: [align] Nav2 도착이 자리에서 %.0f cm — 직접 맞춘다", 100.0 * std::hypot(rest->x, rest->y));
          if (turn_safely(std::atan2(rest->y, rest->x) / kDeg, fine_error)) {
            if (const auto again = to_base({spot_map.x, spot_map.y, 0.0})) (void)move_base(std::hypot(again->x, again->y), 0.0, true, fine_error);
          }
          if (stopping()) return false;
        }
        break;
      }
      logger().info("Recycler: [align] Nav2 실패: %s", nav_error.c_str());
      if (stopping()) return false;
    }
  } catch (const std::exception&) {
  }
  if (!placed) {
    if (!move_base(-0.15, 0.0, true, error)) return false;
    const auto to = to_base(*spot);
    if (!to) return false;
    if (!turn_safely(std::atan2(to->y, to->x) / kDeg, error)) return false;
    if (!move_base(std::hypot(to->x, to->y), 0.0, false, error)) return false;  // 충돌 감시를 받는다
  }
  auto look = to_base(*item);
  if (!look || !turn_safely(std::atan2(look->y, look->x) / kDeg, error)) return false;
  look = to_base(*item);  // 물체 자리를 지금 로봇 기준으로 (움직이기 전 좌표는 틀리다)
  if (!look) return false;
  where = Vector3{look->x, look->y, where.z};
  target.base = where;
  Joints pose = kSearchPose;  // 고개를 물체 쪽으로 숙여 화면에 담는다 (다음 lock on 이 이 자리에서 시작한다)
  pose[0] = std::atan2(where.y, where.x + kArmYawX);
  pose[3] = std::min(kTiltMax, kSearchPose[3] + kNearTilt);
  return move_joints(pose, kGripOpen, error, 1.5);
}

// 집기: 위에서 내려가 쥐고 든다 (MoveIt 자세 목표, 팔 위치 정확도 ~1 cm).
//   누운 것: 중심보다 조금 위 (아래를 쥐면 닫히는 손가락이 밀어 올려 놓친다), 팔에서 먼 쪽으로 조금 (들었을 때 손목 카메라를 가리지 않게)
//   서 있는 것: 윗면 4 cm 아래를 거의 수직으로 (옆에서 수평으로 가면 손이 몸 앞 Pi 카메라 브라켓·몸통에 닿고, 비스듬히 가면 윗테에 걸린다)
// Pi 카메라로 바닥 물체 가운데를 다시 잰다: 같은 종류 검출 중 기억한 자리 (where) 12 cm 안 · 화면 아래로 안 잘린 것 →
//   상자 아래 가운데를 바닥에 투영한 점 (앞쪽 닿는 곳) + 보는 방향으로 반지름 (상자 폭 / 2)
std::optional<Recycler::PiSeen> Recycler::refine_with_pi(const Detection& target, const Vector3& where) {
  std::string error;
  auto view = look_pi(error);
  if (!view) return std::nullopt;
  publish_seen(*view, std::nullopt);
  const auto camera = view->frame.base_from_camera.translation;
  std::optional<PiSeen> best;
  double best_gap = 0.12;
  for (const auto& d : view->seen.objects) {
    if (d.category != target.category || !d.base) continue;
    const double range = std::max(1e-6, std::hypot(d.base->x - camera.x, d.base->y - camera.y));
    // [폭, 높이] (m) — 옆에서 본 실제 크기. Pi 는 깊이가 없어 metric_size (깊이 내부값) 가 0 을 냈다 → Pi 화각으로 직접
    const double f = (view->frame.color.width * 0.5) / std::tan(view->frame.model.color_hfov_deg * kDeg / 2.0);
    const std::array<double, 2> size{(d.bbox[2] - d.bbox[0]) / 1000.0 * view->frame.color.width * range / f,
                                     (d.bbox[3] - d.bbox[1]) / 1000.0 * view->frame.color.height * range / f};
    // 가운데 = 앞쪽 닿는 곳 + 종류별 실제 반지름 (상자 폭의 반은 그리퍼·옆 물체가 섞여 2~3 cm 더 밀었다 — 선 페트 빈손 8번)
    const double radius = target.category == "can" ? 0.026 : target.category == "pet" ? 0.027 : 0.022;
    const Vector3 center{d.base->x + radius * (d.base->x - camera.x) / range, d.base->y + radius * (d.base->y - camera.y) / range, where.z};
    const double gap = std::hypot(center.x - where.x, center.y - where.y);
    if (gap < best_gap) {
      best_gap = gap;
      best = PiSeen{center, size[1], d.bbox[1] < 5.0};  // 화면 위 끝에 붙었으면 윗면이 잘렸다 (실제는 더 높다)
    }
  }
  return best;
}

// VLA 한 번: 학습 데이터 (simulator/tools/vla_demos.cpp) 와 같은 입력 — 지시문 · RGB · 깊이 · 상태 29 (odom · 팔 위치·속도·전류 · 손끝 · 앞 거리 · 대상 · 회수통)
std::optional<Vector3> Recycler::vla_suggest(const Detection& target, const Vector3& where) {
  if (options_.vla_url.empty()) return std::nullopt;
  srf::msgs::Image color, depth;
  std::array<double, 4> q{};
  double gripper = 0.0, current = 0.05;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!color_seen_ || !depth_seen_) return std::nullopt;
    color = color_;
    depth = depth_;
    for (std::size_t i = 0; i < 4; ++i) q[i] = joints_[i];
    gripper = std::isnan(gripper_) ? 0.0 : gripper_;
    current = std::isnan(gripper_current_) ? 0.05 : gripper_current_;
  }
  srf::msgs::Transform ee;
  double footprint_z = 0.0;  // base_link 에서 base_footprint 높이 (정기구학은 base_footprint 기준)
  try {
    ee = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform;
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  const std::string word = target.category == "can" ? "can" : target.category == "pet" ? "plastic bottle" : "paper carton";
  srf::Json body = srf::Json::object();
  body["instruction"] = "pick up the " + word;
  srf::Json rgb = srf::Json::object();
  rgb["b64"] = srf::base64::encode(color.data);
  rgb["encoding"] = color.encoding;
  rgb["width"] = static_cast<std::int64_t>(color.width);
  rgb["height"] = static_cast<std::int64_t>(color.height);
  body["rgb"] = std::move(rgb);
  srf::Json dep = srf::Json::object();
  dep["b64"] = srf::base64::encode(depth.data);
  dep["width"] = static_cast<std::int64_t>(depth.width);
  dep["height"] = static_cast<std::int64_t>(depth.height);
  dep["step"] = static_cast<std::int64_t>(depth.step);
  body["depth"] = std::move(dep);
  const auto numbers = [](std::initializer_list<double> values) {
    srf::Json a = srf::Json::array();
    for (const double v : values) a.push(v);
    return a;
  };
  srf::Json state = srf::Json::object();
  srf::Json odom = srf::Json::object();
  odom["v"] = 0.0;  // 집기 직전 로봇은 서 있다
  odom["w"] = 0.0;
  state["odom"] = std::move(odom);
  srf::Json arm = srf::Json::object();
  arm["position"] = numbers({q[0], q[1], q[2], q[3], gripper});
  arm["velocity"] = numbers({0.0, 0.0, 0.0, 0.0, 0.0});
  arm["current"] = numbers({0.05, 0.05, 0.05, 0.05, current});
  state["arm"] = std::move(arm);
  const auto tip = ee.translation;
  const auto forward = srf::tfmath::apply(ee, Vector3{1.0, 0.0, 0.0});  // 손끝 앞 방향 → 아래 각·yaw
  const double fx = forward.x - tip.x, fy = forward.y - tip.y, fz = forward.z - tip.z;
  state["ee"] = numbers({tip.x, tip.y, tip.z, std::atan2(-fz, std::hypot(fx, fy)), std::atan2(fy, fx)});
  state["scan_front_min"] = front_clearance();
  state["target_xyz"] = numbers({where.x, where.y, where.z});
  Vector3 bin{0.0, 0.0, 0.0};
  if (const auto known = known_bins_.find(kind_); known != known_bins_.end()) {
    if (const auto b = to_base(known->second)) bin = *b;
  }
  state["bin_xyz"] = numbers({bin.x, bin.y, bin.z});
  body["state"] = std::move(state);
  const auto response = srf::http::post_json(options_.vla_url, body.dump(), kVlaTimeout);
  if (!response.ok) {
    logger().info("Recycler: [vla] 서버 없음·실패 (%s) — 제안 없이 집는다", response.error.empty() ? std::to_string(response.status).c_str() : response.error.c_str());
    return std::nullopt;
  }
  const auto reply = srf::Json::parse(response.body);
  if (!reply || !(*reply)["ok"].as_bool(false) || (*reply)["actions"].as_array().empty()) return std::nullopt;
  const auto& first = (*reply)["actions"].as_array().front().as_array();  // [v, w, j1..j4, gripper, buzzer, arm_speed]
  if (first.size() < 6) return std::nullopt;
  // 정기구학 (OpenMANIPULATOR-X, simulator/robot/arm_ik.hpp 와 같은 길이): joint1 축은 base_footprint x -0.080, 높이 0.1775
  const double q1 = first[2].as_double(), q2 = first[3].as_double(), q3 = first[4].as_double(), q4 = first[5].as_double();
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  const double alpha = e0 - q2, beta = -(q2 + q3), pitch = q2 + q3 + q4;
  const double reach = a * std::cos(alpha) + b * std::cos(beta) + c * std::cos(pitch);
  const double height = a * std::sin(alpha) + b * std::sin(beta) - c * std::sin(pitch);
  if (!std::isfinite(reach) || !std::isfinite(height)) return std::nullopt;
  return Vector3{reach * std::cos(q1) - 0.080, reach * std::sin(q1), height + 0.1775 + footprint_z};
}

// 그리퍼 끝이 물체 잡을 높이보다 얼마나 위인가 (m, 양수 = 위): Pi 영상에 그리퍼 끝 (end_effector_link, TF) 을 비추고,
//   같은 종류 검출 (집을 자리 둘레) 상자의 목표 줄 (누움: 세로 가운데 · 서 있음: 위에서 30 %) 과의 화면 차이를 거리로 미터로 바꾼다
std::optional<double> Recycler::grasp_height_error(const Detection& target, const Vector3& grasp, bool standing) {
  std::string error;
  auto view = look_pi(error);
  if (!view) return std::nullopt;
  srf::msgs::Vector3 tip;
  try {
    tip = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
  } catch (const std::exception&) {
    return std::nullopt;
  }
  const auto tip_px = recycler::project(view->frame, tip);
  const auto spot_px = recycler::project(view->frame, Vector3{grasp.x, grasp.y, 0.0});
  if (!tip_px || !spot_px) return std::nullopt;
  // 그리퍼 끝이 Pi 화면 밖이면 (서 있는 것을 위에서 쥘 때 끝은 화면 위로 나간다) 판단하지 않는다 — 화면 밖 끝으로 재면 바닥까지 내렸다
  if ((*tip_px)[0] < 0.0 || (*tip_px)[0] > 1000.0 || (*tip_px)[1] < 0.0 || (*tip_px)[1] > 1000.0) return std::nullopt;
  // 같은 물체: Pi 바닥점 (상자 아래 끝) 이 집을 자리 10 cm 안 (화면 가로만 보면 같은 방향 먼 물체를 골라 13 cm 위라고 했다)
  std::optional<Detection> best;
  double best_gap = 0.10;
  for (const auto& d : view->seen.objects) {
    if (d.category != target.category || !d.base) continue;
    const double gap = std::hypot(d.base->x - grasp.x, d.base->y - grasp.y);
    if (gap < best_gap) {
      best_gap = gap;
      best = d;
    }
  }
  if (!best) return std::nullopt;
  (void)spot_px;
  const double want_v = standing ? best->bbox[1] + 0.3 * (best->bbox[3] - best->bbox[1]) : 0.5 * (best->bbox[1] + best->bbox[3]);
  const double dv = want_v - (*tip_px)[1];  // 양수 = 끝이 화면에서 위 (실제로 높다)
  const auto camera = view->frame.base_from_camera.translation;
  const double range = std::hypot(tip.x - camera.x, tip.y - camera.y);
  const double height_px = view->frame.color.height;
  const double f = (view->frame.color.width * 0.5) / std::tan(view->frame.model.color_hfov_deg * kDeg / 2.0);
  const double dz = dv / 1000.0 * height_px / f * range;
  publish_seen(*view, best);
  logger().info("Recycler: [pi] 그리퍼 끝 화면 %.0f · 물체 목표 줄 %.0f (상자 %.0f~%.0f) → 높이 차이 %.1f cm", (*tip_px)[1], want_v, best->bbox[1], best->bbox[3], dz * 100.0);
  return dz;
}

bool Recycler::pick_item(const Detection& target, const Look& view, const Vector3& where, std::string& error) {
  set_phase("pick", "집기 " + xyz(where) + " " + map_text(where));
  (void)view;
  const double length = std::clamp(target.size[1], 0.0, 0.20);
  const double bearing = std::atan2(where.y, where.x + kArmYawX);
  // 서 있나·누웠나: Pi 카메라 (바닥 5.6 cm 에서 옆으로) 가 본 실제 높이로 — 손목 깊이는 뒤에 벽·회수통이 있으면 섞여
  //   누운 종이팩을 "윗면 16 cm 로 서 있다" 로 보고 12 cm 허공을 쥐었다. Pi 가 못 보면 손목 깊이로 잰 윗면 (중심 높이의 두 배)
  const auto pi = refine_with_pi(target, where);
  double top = 2.0 * where.z;
  // Pi 높이는 손목이 "서 있다" 할 때만 고친다 (벽·회수통 앞 깊이 섞임): Pi 가 확실히 낮게 (6 cm 아래, 위 안 잘림) 보면 누운 것.
  //   손목이 "누웠다" 하면 그대로 — 쥘 때 그리퍼가 물체 바로 위라 Pi 상자가 그리퍼까지 담아 누운 페트를 10 cm 로 봤다
  if (pi && top > kStandingTop && !pi->top_cut && pi->height < 0.06) top = pi->height;
  // 위에서 본 발자국이 길쭉하면 (긴 축/짧은 축 ≥ kElongated) 누운 것: 서 있으면 네모스럽고 누우면 길다. 윗면이 서 있는 높이로 나와도
  //   (깊이에 바닥·회수통·그리퍼가 섞였을 때) 12 cm 이하면 길쭉함을 믿는다
  // 반대로: 발자국이 네모스럽고 (길쭉하지 않다) Pi 가 12 cm 이상 (위 잘려도 하한) 으로 보면 서 있다 — 손목 깊이가 윗부분을 놓쳐 10 cm 로 나온 서 있는 페트를
  //   누웠다 보고 옆으로 쥐려다 쓰러뜨렸다 (진실값 [섬], 팔 손목 꺾어 정면으로 쥠)
  if (pi && top <= kStandingTop && target.elongation < kElongated && pi->height >= 0.12) top = std::max(top, pi->height);
  const bool lying_by_shape = target.elongation >= kElongated && top <= kStandingGraspMax;
  const bool standing = top > kStandingTop && !lying_by_shape;
  if (pi) {
    logger().info("Recycler: [pi] %s 높이: 손목 깊이 윗면 %.0f cm · Pi 옆에서 %.0f cm%s · 길쭉함 %.1f → %s", target.category.c_str(), 200.0 * where.z, pi->height * 100.0,
                  pi->top_cut ? " (위 잘림)" : "", target.elongation, standing ? "서 있다" : "누웠다");
  }
  // 누운 것은 팔에서 먼 쪽으로 조금 (들었을 때 손목 카메라를 덜 가리게). 페트는 안 민다: 먼 끝이 좁은 목·뚜껑 쪽이면 손가락이 경사진 어깨에 걸려 미끄러졌다
  //   → 검출 상자 가운데 (몸통 가운데) 를 쥔다
  //   (예전엔 누운 것을 먼 끝 쪽으로 3 cm 밀었다 — 축이 팔과 어긋나 있으면 그만큼 옆으로 벗어나 누운 캔 빈손 때 집기 자리가 4.5 cm 어긋나 있었다) → 가운데
  const double shift = 0.0;
  (void)length;
  // 서 있는 것: 윗면 4 cm 아래, 단 12 cm 위로는 안 간다 (이 물품들은 10~17 cm — 뒤 회수통 깊이가 섞이면 윗면이 21 cm 로 나와 팔이 못 닿았다)
  const double height = standing ? std::min(kStandingGraspMax, std::max(where.z, top - kGraspBelowTop)) : std::max(0.03, std::min(where.z, top / 2.0) + 0.005);
  // 물체 실제 자리를 쥔다 (0.23 m 로 자르면 벽에 붙어 더 못 다가간 물체 앞 빈 곳을 쥐었다) — 팔은 닿는 pitch 를 다 써 앞으로 뻗고, 그래도 안 닿으면 몸을 붙인다
  Vector3 grasp{where.x + shift * std::cos(bearing), where.y + shift * std::sin(bearing), height};
  // 서 있는 것: 손목 카메라는 위에서 보아 가운데가 어긋난다 (진실값으로 선 캔 39 %·선 종이팩 27 % 만 쥐었다) →
  //   바닥 가까이 정면을 보는 Pi 카메라로 다시 잰다: 상자 아래 끝 = 바닥에 닿은 앞쪽, 가운데 = 거기서 보는 방향으로 반지름
  if (standing && pi) {
    logger().info("Recycler: [pi] 서 있는 %s 가운데: 손목 %s %s → Pi %s %s (차이 %.1f cm)", target.category.c_str(), xyz(where).c_str(), map_text(where).c_str(),
                  xyz(pi->center).c_str(), map_text(pi->center).c_str(), 100.0 * std::hypot(pi->center.x - where.x, pi->center.y - where.y));
    grasp.x = pi->center.x;
    grasp.y = pi->center.y;
  }
  // VLA 제안: 노드가 계산한 자리와 3 cm 안이면 VLA 제안을 쓰고, 아니면 버린다 (VLA 는 옛 시뮬레이터로 배워 정밀하지 않다 — 제안값일 뿐)
  if (const auto vla = vla_suggest(target, grasp)) {
    const double gap = std::hypot(vla->x - grasp.x, vla->y - grasp.y);
    const bool adopt = gap < kVlaAgree;
    logger().info("Recycler: [vla] 제안 손끝 %s · 계산 %s · 차이 %.1f cm → %s", xyz(*vla).c_str(), xyz(grasp).c_str(), gap * 100.0, adopt ? "쓴다" : "버린다");
    {
      std::lock_guard<std::mutex> lock(status_mutex_);
      vla_note_ = std::string(adopt ? "씀" : "버림") + " (차이 " + fixed(gap * 100.0, 1) + " cm)";
    }
    if (adopt) {
      grasp.x = vla->x;
      grasp.y = vla->y;
    }
  }
  set_phase("pick", std::string(standing ? "서 있다" : "누웠다") + " (윗면 " + fixed(top * 100, 0) + " cm) → " + fixed(height * 100, 0) +
                        " cm 높이를 쥔다");
  std::vector<double> pitches = standing ? std::vector<double>{88.0, 80.0, 70.0, 65.0, 60.0, 55.0, 50.0, 45.0, 40.0, 30.0, 20.0}
                                         : std::vector<double>{60.0, 70.0, 50.0, 80.0, 40.0, 30.0, 25.0, 20.0};
  if (attempt_ > 1) {  // 다시: 잡는 자리와 먼저 해 볼 팔 각도를 바꾼다 (같은 자세로 같은 실패를 되풀이하지 않게)
    const double along = jitter(-0.015, 0.015), across = jitter(-0.01, 0.01);
    grasp.x = grasp.x + along * std::cos(bearing) - across * std::sin(bearing);
    grasp.y += along * std::sin(bearing) + across * std::cos(bearing);
    std::string how;
    if (attempt_ == 2) {
      // 2번째: 낮은 손목 각도부터 — 관절 2·3 을 앞으로 길게 뻗어 쥔다. 누운 것은 1 cm 낮게
      std::sort(pitches.begin(), pitches.end());
      for (const double low : {30.0, 20.0, 10.0}) {
        if (std::find(pitches.begin(), pitches.end(), low) == pitches.end()) pitches.insert(pitches.begin(), low);
      }
      if (!standing) grasp.z = std::max(0.025, grasp.z - 0.01);
      how = "낮은 손목 각도로 길게 뻗기";
    } else {
      // 3번째부터: 몸을 3 cm 움직여 (멀면 붙고, 가까우면 물러나) 다른 자리·다른 자세에서
      std::rotate(pitches.begin(), pitches.begin() + static_cast<std::ptrdiff_t>(jitter(0.0, 3.0)), pitches.end());
      const double step = grasp.x > 0.17 ? 0.05 : -0.05;
      const auto odom = to_map(grasp);
      if (odom && shift_for_grasp(step, grasp)) {
        if (const auto again = to_base(*odom)) grasp = Vector3{again->x, again->y, grasp.z};
      }
      how = std::string("몸을 ") + (step > 0 ? "앞으로" : "뒤로") + " 5 cm";
    }
    set_phase("pick", "다시 (" + std::to_string(attempt_) + "번째): " + how + " · 잡는 자리 " + fixed(along * 100, 1) + "," + fixed(across * 100, 1) +
                          " cm 옮김 · 팔 " + fixed(pitches.front(), 0) + "° 먼저");
  }
  // 어떤 pitch 로도 팔이 안 닿으면 (관절 3 기계 한계 -54° 가 팔을 다 펴지 못하게 막는다) 몸을 3 cm 씩 붙이거나 물려 닿게 한다 (3번까지)
  {
    double footprint_z = 0.0;
    try {
      footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
    } catch (const std::exception&) {
    }
    (void)footprint_z;
    const auto any_pitch = [&](const Vector3& p) { return arm_reaches_any(p); };
    for (int k = 0; k < 4 && !any_pitch(grasp); ++k) {
      const double step = grasp.x > 0.18 ? 0.05 : -0.05;  // 멀면 다가가고, 너무 가까우면 물러난다 (5 cm 씩 4번까지)
      logger().info("Recycler: [pick] 팔이 %s 에 안 닿는다 → 몸을 %+.0f cm", xyz(grasp).c_str(), step * 100.0);
      const auto odom = to_map(grasp);
      if (!odom || !shift_for_grasp(step, grasp)) break;
      if (const auto again = to_base(*odom)) grasp = Vector3{again->x, again->y, grasp.z};  // 실제로 간 만큼
    }
  }
  if (!grip(kGripOpen, error)) return false;
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.06}, pitches, kGripOpen, error)) return false;
  if (!move_pose(grasp, pitches, kGripOpen, error, 0.5)) return false;
  // 닫기 전 마지막 확인 (Pi 옆모습): 그리퍼 끝 (TF) 을 Pi 영상에 비춰 물체 상자와 높이를 맞춘다 — 끝이 물체보다 위면 그만큼 더 내려간다
  //   (누운 것은 상자 세로 가운데, 서 있는 것은 위에서 30 %). 허공에서 닫던 헛손질을 막는다
  for (int k = 0; k < 2; ++k) {
    const auto dz = grasp_height_error(target, grasp, standing);
    if (!dz || *dz < 0.008) break;
    const double lowered = std::max(standing ? 0.05 : 0.02, grasp.z - std::min(*dz, 0.03));  // 한 번에 3 cm 까지, 서 있는 것은 5 cm 아래로 안 간다
    logger().info("Recycler: [pi] 그리퍼 끝이 물체보다 %.1f cm 위 → %.3f → %.3f m 로 내린다", *dz * 100.0, grasp.z, lowered);
    if (lowered >= grasp.z - 0.002) break;
    grasp.z = lowered;
    if (!move_pose(grasp, pitches, kGripOpen, error, 0.5)) return false;
  }
  if (!grip(kGripClosed, error) || !wait(0.3)) return false;
  // 든다: 곧게 8 cm (손목 각도는 닿는 아무것이나 — 같은 각도로는 높이 못 든다) → 찾기 자세 (천천히)
  std::vector<double> lift = pitches;
  for (const double p : {45.0, 40.0, 30.0, 20.0}) lift.push_back(p);
  if (!move_pose({grasp.x, grasp.y, grasp.z + 0.08}, lift, -1.0, error, 0.5)) return false;
  return move_joints(kSearchPose, -1.0, error, kCarrySpeed);
}

// 확인: 집은 자리를 다시 본다 — 그 종류 물체가 아직 그 자리에 있으면 못 집은 것
bool Recycler::verify_pick(const Vector3& where, std::string& error) {
  set_phase("verify", "집었는지 확인");
  // 1) 그리퍼: 쥔 물체가 있으면 손가락이 그 폭에서 멈춘다. 끝까지 닫혔으면 (관절 ~0) 빈손이다 — 영상보다 확실하다
  double gripper;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    gripper = gripper_;
  }
  if (!std::isnan(gripper) && gripper < kEmptyGrip) {
    error = "확인: 그리퍼가 끝까지 닫혔다 (" + fixed(gripper * 1000, 1) + " mm) — 빈손";
    return false;
  }
  if (!still_holding(error)) {  // 전류: 쥔 물체를 누르고 있지 않다
    dropped_ = false;
    error = "확인: " + error;
    return false;
  }
  // 2) 집은 자리를 다시 본다 (쥐었어도 다른 물체를 쥐었을 수 있다)
  Joints pose = kSearchPose;
  // 집은 자리를 보도록 고개를 숙인다 (손에 든 물체가 화면 위쪽을 조금 가릴 수 있다)
  pose[0] = std::atan2(where.y, where.x + kArmYawX);
  pose[3] = std::min(kTiltMax, kSearchPose[3] + 0.5);
  if (!move_joints(pose, -1.0, error, kCarrySpeed) || !wait(0.3)) return false;
  auto seen = look(error);
  if (!seen) return false;
  for (const auto& d : seen->seen.objects) {
    if (d.category != kind_ || !d.detected) continue;  // all 미션이면 category_ 는 "all" — 집은 물체 종류로 본다
    const auto& at = d.base;
    if (at && std::hypot(at->x - where.x, at->y - where.y) < 0.06) {
      error = "확인: 물체가 아직 바닥에 있다 (못 집었다)";
      return false;
    }
  }
  // 검출기가 못 봐도 (투명 페트·찌그러진 것) 그 자리 바닥 위에 깊이 덩어리가 남아 있으면 못 집은 것
  if (const auto at = recycler::project(seen->frame, where)) {
    const std::array<double, 4> around{(*at)[0] - 80.0, (*at)[1] - 80.0, (*at)[0] + 80.0, (*at)[1] + 80.0};
    if (const auto shape = recycler::locate_shape(seen->frame, around, kItemRadius);
        shape && shape->pixels > 0 && std::hypot(shape->center.x - where.x, shape->center.y - where.y) < 0.06) {
      // pixels 0 = 덩어리를 못 찾아 "상자 안 가장 가까운 면" 으로 짐작한 자리 — 빈 바닥이면 바로 그 자리가 나온다 (쥔 종이팩을 못 집었다고 놓아 상판에 떨궜다)
      error = "확인: 그 자리 바닥에 아직 무언가 있다 (깊이) — 못 집었다";
      return false;
    }
  }
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    holding_ = focus_label_;
  }
  set_phase("picked", "집었다");
  return move_joints(kSearchPose, -1.0, error, kCarrySpeed);
}

// base_link 점 → map (시뮬레이터에서는 월드 좌표 = 진실값 [truth] 과 같은 좌표) 글자. 로그로 실제와 비교한다
std::string Recycler::map_text(const Vector3& p) const {
  try {
    return "지도" + xyz(srf::tfmath::apply(tf_buffer_.lookup_transform("map", "base_link").transform, p));
  } catch (const std::exception&) {
    return "지도(?)";
  }
}

// 기억은 지도(map) 좌표로 둔다: odom 은 바퀴 미끄러짐으로 흘러가고 위치 보정은 map←odom 만 고치므로, odom 에 둔 옛 점은 보정이 반영되지 않아 점점 틀어졌다
std::optional<Vector3> Recycler::to_map(const Vector3& p) const {
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_link");
    return srf::tfmath::apply(t.transform, p);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool Recycler::to_now(Look& view) {
  try {
    // 검출기가 돌려준 (요청에 실어 보낸) 찍은 때의 자세. 없으면 그 시각 TF
    const auto then = view.seen.odom_from_base ? *view.seen.odom_from_base
                                               : tf_buffer_.lookup_transform("odom", "base_link", view.frame.color.header.stamp, 0.05).transform;  // odom ← 그때 몸
    const auto now_from_odom = tf_buffer_.lookup_transform("base_link", "odom").transform;                              // 지금 몸 ← odom
    const auto now_from_then = srf::tfmath::compose(now_from_odom, then);
    const double dyaw = srf::tfmath::yaw_of(now_from_then.rotation);
    const double moved = std::hypot(now_from_then.translation.x, now_from_then.translation.y);
    if (moved < 1e-4 && std::abs(dyaw) < 1e-4) return false;
    view.frame.base_from_camera = srf::tfmath::compose(now_from_then, view.frame.base_from_camera);
    if (view.frame.base_from_depth) view.frame.base_from_depth = srf::tfmath::compose(now_from_then, *view.frame.base_from_depth);
    for (auto& d : view.seen.objects) {
      if (d.base) d.base = srf::tfmath::apply(now_from_then, *d.base);
      d.axis_yaw += dyaw;
    }
    if (moved > 0.02 || std::abs(dyaw) > 2.0 * kDeg) {
      logger().info("Recycler: [look] 검출 동안 몸이 %.2f m · %.0f° 움직였다 → 지금 몸 기준으로 옮긴다", moved, dyaw / kDeg);
    }
    // 폐루프: 찍은 때와 결과 받은 때가 많이 어긋났다 (회전 중) 면 그 검출은 기억하지 않는다 — 옮겨도 시각·자세 오차가 남아 사방에 마커가 찍힌다
    return moved > kStaleMove || std::abs(dyaw) > kStaleYaw;
  } catch (const std::exception&) {  // 그 시각 TF 가 없다 (버퍼 밖): 그대로 (지금 몸 = 그때 몸으로 본다)
    return true;  // 언제 찍힌 건지 모르니 기억하지 않는다
  }
}

std::optional<srf::msgs::Transform> Recycler::odom_from_base_at(double stamp) const {
  try {
    return tf_buffer_.lookup_transform("odom", "base_link", stamp, 0.05).transform;
  } catch (const std::exception&) {
    return std::nullopt;  // 그 시각 TF 가 없다: 실어 보내지 않고, 받은 뒤에도 기억하지 않는다 (to_now)
  }
}

double Recycler::yaw_in_map(double base_yaw) const {
  try {
    return base_yaw + srf::tfmath::yaw_of(tf_buffer_.lookup_transform("map", "base_link").transform.rotation);
  } catch (const std::exception&) {
    return base_yaw;
  }
}

std::optional<Vector3> Recycler::to_base(const Vector3& p) const {
  try {
    const auto t = tf_buffer_.lookup_transform("base_link", "map");
    return srf::tfmath::apply(t.transform, p);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool Recycler::in_known_bin(const Vector3& p) const {
  if (near_known(bins_, p, kBinInside)) return true;  // 실제로 넣은 자리
  for (const auto& [kind, at] : known_bins_) {
    (void)kind;
    if (std::hypot(p.x - at.x, p.y - at.y) <= kBinMemoryRadius) return true;
  }
  return false;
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
double Recycler::front_clearance(const std::optional<Vector3>& target, double margin) const {
  // 팔 링크 위치 (라이다 좌표). 링크 사이 선분 둘레 kArmMargin 안의 점은 팔이다
  std::vector<Vector3> arm;
  for (const char* link : {"link3", "link4", "link5", "end_effector_link"}) {
    try {
      arm.push_back(tf_buffer_.lookup_transform("base_scan", link).transform.translation);
    } catch (const std::exception&) {
    }
  }
  std::optional<Vector3> ignore;  // 대상 물체 (라이다 좌표)
  if (target) {
    try {
      ignore = srf::tfmath::apply(tf_buffer_.lookup_transform("base_scan", "base_link").transform, *target);
    } catch (const std::exception&) {
    }
  }
  const auto held = held_at("base_scan");
  const auto near_arm = [&](double x, double y) {
    if (ignore && std::hypot(x - ignore->x, y - ignore->y) < margin) return true;
    if (held && std::hypot(x - held->x, y - held->y) < kHeldMargin) return true;
    if (in_own_body(x, y)) return true;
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
  double best = 10.0, bx = 0.0, by = 0.0;
  for (std::size_t i = 0; i < scan_.ranges.size(); ++i) {
    const double angle = scan_.angle_min + static_cast<double>(i) * scan_.angle_increment;
    const double r = scan_.ranges[i];
    if (!std::isfinite(r) || r <= scan_.range_min) continue;
    const double x = r * std::cos(angle), y = r * std::sin(angle);
    if (x > 0.0 && std::abs(y) < kCorridor && !near_arm(x, y) && x < best) {
      best = x;
      bx = x; by = y;
    }
  }
  block_point_.reset();
  if (best < 10.0) {  // 앞을 막은 가장 가까운 점 (base_link) — 그것이 박스인지 카메라 검출과 맞춰 본다
    try {
      block_point_ = srf::tfmath::apply(tf_buffer_.lookup_transform("base_link", "base_scan").transform, Vector3{bx, by, 0.0});
    } catch (const std::exception&) {
    }
  }
  if (std::getenv("SIM_DEBUG_GRASP") && best < kFrontStop) {
    std::string arm_text;
    for (const auto& a : arm) arm_text += " " + xyz(a);
    const_cast<Recycler*>(this)->logger().info("Recycler: [clear] 앞 막힘 %.3f 점 (%.3f,%.3f) 팔%s", best, bx, by, arm_text.c_str());
  }
  return best;
}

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
    absorb_observations();  // 움직이는 동안 관측을 지도 마커로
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

// OpenMANIPULATOR-X 기하로 손끝 (base_link) 을 그 pitch (아래로, rad) 로 둘 수 있나 — 링크 길이·기계 관절 범위 (simulator/robot/arm_ik.hpp 와 같다)
// 어떤 pitch (-60~90°) 로든 손끝이 닿나 — 내려가기 전 자리 (6 cm 위) 도 함께
bool Recycler::arm_reaches_any(const Vector3& tcp) const {
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0) {
    if (arm_reaches(tcp, pitch * kDeg, footprint_z) && arm_reaches({tcp.x, tcp.y, tcp.z + 0.06}, pitch * kDeg, footprint_z)) return true;
  }
  return false;
}

bool Recycler::arm_reaches(const Vector3& tcp, double pitch, double footprint_z) const {
  constexpr double kPiValue = 3.14159265358979323846;
  const double X = std::hypot(tcp.y, tcp.x + 0.080), Z = tcp.z - footprint_z - 0.1775;  // joint2 기준 (joint1 축 base_footprint x -0.080)
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  const double wx = X - c * std::cos(pitch), wz = Z + c * std::sin(pitch);
  const double cosine = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b);
  if (std::abs(cosine) > 1.0) return false;
  const double gamma = std::acos(cosine);
  const double alpha = std::atan2(wz, wx) + std::atan2(b * std::sin(gamma), a + b * std::cos(gamma));
  const double q2 = e0 - alpha, q3 = gamma - e0, q4 = pitch - q2 - q3;
  return q2 >= -kPiValue * 0.57 && q2 <= kPiValue * 0.5 && q3 >= -kPiValue * 0.3 && q3 <= kPiValue * 0.44 && q4 >= -kPiValue * 0.57 &&
         q4 <= kPiValue * 0.65;
}

bool Recycler::move_pose(const Vector3& tcp, const std::vector<double>& pitches_deg, double grip, std::string& error, double speed) {
  // 도구 방향(yaw)은 joint1 축에서 목표 쪽. pitch 는 닿는 것을 차례로 해 본다 (IK 가 못 풀면 다음).
  const double yaw = std::atan2(tcp.y, tcp.x + kArmYawX);
  // 팔이 닿는 데까지 다 쓴다: 준 pitch 중 기구학으로 닿는 것 먼저, 그다음 -60~90° 중 닿는 각을 첫 pitch 에 가까운 차례로
  //   (준 몇 각도만 해 보고 "IK 도달 불가" 로 그만뒀다 — IK 는 "Pitch 48° 로 하면 된다" 고 알려 주고 있었다)
  std::vector<double> order;
  double footprint_z = 0.0;
  try {
    footprint_z = tf_buffer_.lookup_transform("base_link", "base_footprint").transform.translation.z;
  } catch (const std::exception&) {
  }
  for (const double pitch : pitches_deg) {
    if (arm_reaches(tcp, pitch * kDeg, footprint_z)) order.push_back(pitch);
  }
  std::vector<double> extra;
  for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0) {
    if (std::find(order.begin(), order.end(), pitch) == order.end() && arm_reaches(tcp, pitch * kDeg, footprint_z)) extra.push_back(pitch);
  }
  const double prefer = pitches_deg.empty() ? 60.0 : pitches_deg.front();
  std::sort(extra.begin(), extra.end(), [&](double a, double b) { return std::abs(a - prefer) < std::abs(b - prefer); });
  for (std::size_t k = 0; k < extra.size() && k < 4; ++k) order.push_back(extra[k]);  // 더 해 볼 것은 4개까지 (MoveIt 계획이 느리다)
  if (order.empty()) order = pitches_deg;  // 기구학으로는 어디도 안 닿는다 — 그래도 MoveIt 에 한 번 (모델 차이)
  std::string last;
  std::vector<double> hinted;  // MoveIt 이 알려 준 손목 각도 (아래에서 채운다)
  for (std::size_t k = 0; k < order.size() + hinted.size(); ++k) {
    const double pitch = k < order.size() ? order[k] : hinted[k - order.size()];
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
      absorb_observations();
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
    // MoveIt IK 가 "Pitch 48° 또는 -50°로 조정하면 가능" 처럼 알려 주면 그 각도들을 다음에 해 본다 (한 번씩)
    if (const auto at = last.find("Pitch "); at != std::string::npos) {
      const char* p = last.c_str() + at + 6;
      while (*p != '\0' && hinted.size() < 2) {
        char* end = nullptr;
        const double hint = std::strtod(p, &end);
        if (end == p) {
          ++p;
          continue;
        }
        p = end;
        if (std::find(order.begin(), order.end(), hint) == order.end() && std::find(hinted.begin(), hinted.end(), hint) == hinted.end()) {
          hinted.push_back(hint);
          logger().info("Recycler: [arm] MoveIt 이 손목 %.0f° 를 알려 줬다 → 해 본다", hint);
        }
      }
    }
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
    absorb_observations();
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
  const double max_linear = close_range ? 0.05 : 0.2;
  const double max_angular = turn_speed > 0.0 ? turn_speed : close_range ? 0.3 : 1.0;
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
    if (!turn && sign < 0.0 && rear_clearance() < kRearStop) {  // 뒤로 갈 때 뒤를 본다 (예전엔 안 봐서 뒤 박스·벽을 박았다)
      stop_base();
      error = "바로 뒤가 막혔다 (라이다 " + fixed(rear_clearance()) + " m)";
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

double Recycler::jitter(double lo, double hi) { return std::uniform_real_distribution<double>(lo, hi)(rng_); }

bool Recycler::wait(double seconds) {
  const double until = now() + seconds;
  while (now() < until) {
    if (stopping()) return false;
    absorb_observations();  // 움직이는 동안에도 관측 스레드의 결과로 지도 마커를 갱신한다
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return !stopping();
}

void Recycler::set_focus(const std::string& kind, const std::string& label, const std::optional<Vector3>& base_point) {
  std::lock_guard<std::mutex> lock(status_mutex_);
  focus_kind_ = kind;
  focus_label_ = label;
  focus_at_ = base_point ? to_map(*base_point) : std::nullopt;
}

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
  out["kind"] = kind_;
  if (!vla_note_.empty()) out["vla"] = vla_note_;  // 마지막 집기의 VLA 제안: 씀·버림 (차이)
  out["memory"] = static_cast<std::int64_t>(memory_.size());  // 기억한 물체 수  // 지금 다루는 물체의 종류 (all 미션에서 바뀐다)
  out["goal_id"] = goal_id_;
  out["placed"] = static_cast<std::int64_t>(placed_);
  out["time"] = now();
  // 자세히 (viz 분리수거 탭): 쥔 것 · 향하는 곳 · 시도 · 넘긴 것 · 틀렸던 회수통 · 그리퍼 폭
  {
    std::lock_guard<std::mutex> lock(status_mutex_);
    out["holding"] = holding_;
    srf::Json focus = srf::Json::object();
    focus["kind"] = focus_kind_;
    focus["label"] = focus_label_;
    if (focus_at_) {
      focus["x"] = focus_at_->x;
      focus["y"] = focus_at_->y;
      if (const auto here = to_base(*focus_at_)) focus["distance"] = std::hypot(here->x, here->y);
    }
    out["focus"] = std::move(focus);
  }
  out["attempt"] = static_cast<std::int64_t>(attempt_);
  out["skipped"] = static_cast<std::int64_t>(skipped_.size());
  out["wrong_bins"] = static_cast<std::int64_t>(wrong_bins_.size());
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!std::isnan(gripper_)) out["gripper_mm"] = gripper_ * 1000.0;
  }
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}


}  // namespace srf_recycling_ws
