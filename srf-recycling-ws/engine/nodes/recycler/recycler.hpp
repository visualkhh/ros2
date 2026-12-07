#pragma once

#include <chrono>
#include <array>
#include <atomic>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "mission.hpp"
#include "perception.hpp"
#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/moveit_msgs.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// 분리수거 미션 노드 (documents/strategy-1v.md). 명령 3개 ("캔/종이/페트 분리수거해") 만 처리한다.
//   찾기 → 추종 접근 (lock on, 보면서 천천히) → 정렬 → 집기 → 확인 → 회수통 찾기 → 추종 접근 → 태그 → 넣기 → 반복 → 복귀
//   인식: 움직인 뒤에 찍힌 새 영상(찍은 시각)마다 검출기 서버(물체·회수통·박스 bbox + AprilTag)에 묻고,
//         그 영상 시각의 팔 자세(TF)와 손목 RealSense 깊이로 3D 를 계산한다.
//   팔: MoveIt(move_action) 자세·관절 목표, 추종 중에는 관절 명령을 바로 (arm_command_controller).
//   바퀴: 찾기·돌기는 cmd_vel_nav (충돌 감시), 바로 앞 접근은 cmd_vel_recycle (라이다로 직접 선다), 먼 이동·복귀는 Nav2.
// action:  recycle         goal String (명령 문장 또는 "can"|"pet"|"paper") → result String JSON {"ok","category","placed","error"?}
// service: recycle/stop    (Trigger) 하던 미션 중지
// topic:   recycle/status  (String JSON, 래치) {"state","phase","category","detail","placed","goal_id"}
//          recycle/seen    (String JSON) 영상마다 {"objects":[{category,label,bbox,locked?}],"tags":[...],"gripper":[u,v]} — viz 카메라
class Recycler final : public srf::Node {
 public:
  struct Options {
    std::string detect_url = "http://127.0.0.1:8768/detect";
    double detect_timeout = 5.0;
    std::string vla_url;  // VLA 서버: 집기 직전 그리퍼 자리 제안 (노드가 검증해 쓰거나 버린다). 비면 끔 (기본)
    std::string color_topic = "camera/color/image_raw";
    std::string depth_topic = "camera/depth/image_rect_raw";
    std::string camera_frame = "camera_color_optical_frame";
    // 차체 앞 Pi 카메라 (정면, 렌즈 높이 ~5.6 cm): 회수통 찾기·다가가기·태그 — 손목 카메라는 쥔 물체에 가리고 아래를 본다
    std::string pi_topic = "pi_camera/image_raw";
    std::string pi_frame = "pi_camera_optical_frame";
    double pi_hfov_deg = 62.2;  // Pi 카메라 V2 (IMX219)
    double tag_size = 0.08;     // 회수통 AprilTag 검은 테두리 한 변 (m) — 검출기가 태그 자세를 푼다
    recycler::CameraModel camera;
  };

  Recycler(srf::Context& context, Options options);
  ~Recycler();

  void emergency_stop();

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
  using NavClient = srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                      srf::msgs::nav2::NavigateToPoseResult>;
  using Joints = std::array<double, 4>;

  // 한 번 본 것: 영상·깊이·자세와 검출 (각 검출에 base_link 3D·크기를 채운다)
  struct Look {
    recycler::Frame frame;
    recycler::Seen seen;
    bool pi = false;  // 차체 Pi 카메라 영상 (아니면 손목 RealSense)
  };

  srf::msgs::String run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle);
  srf::msgs::String go_home(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle);  // "처음위치로"
  bool return_home(std::string& error);  // 출발 자리로 가서 팔을 접는다

  // ---- 미션 단계 (실패하면 error 에 사유) ----
  // 찾기: 고개 좌우 → 몸 60° 씩 한 바퀴 → 안 둘러본 자리로. what = 물체 종류 또는 "bin". 없으면 nullopt (물체: error 비움)
  std::optional<recycler::Detection> find(const std::string& what, Look& view, std::string& error);
  bool skipped_here(const srf::msgs::Vector3& odom) const;
  std::optional<recycler::Detection> choose(const std::string& what, const Look& view);  // 지금 본 것 중 가장 가까운 것
  bool in_bin(const recycler::Detection& item, const Look& view) const;  // 같은 영상에서 회수통 안에 든 물체
  std::optional<recycler::Detection> blocking_box(const Look& view) const;  // 앞을 막은 라이다 점 = 카메라가 본 박스·기억한 박스
  std::optional<recycler::Detection> box_blocking(const Look* view);  // 두 카메라 (가진 영상 · 기억 · Pi 새 한 장, 쥐고 있으면 Pi 먼저)
  // 추종 접근: target 을 영상마다 다시 찾아 고개로 붙들고 (lock on) 천천히 다가가 stop_x 에서 선다. 길이 막히면 blocked_
  bool approach(const std::string& what, recycler::Detection& target, Look& view, double stop_x, double max_y,
                srf::msgs::Vector3& where, std::string& error);
  // 물체 접근: 길이 막히면 박스는 그리퍼로 밀고, 아니면 옆으로 비켜 간 뒤 다시 (최대 몇 번)
  bool detour(const srf::msgs::Vector3& goal, double aim_x, const std::string& phase, std::string& error);
  bool approach_item(recycler::Detection& target, Look& view, srf::msgs::Vector3& where, std::string& error);
  bool align_item(recycler::Detection& target, Look& view, srf::msgs::Vector3& where, std::string& error);
  bool reposition_along_axis(recycler::Detection& target, srf::msgs::Vector3& where, double diff, std::string& error);
  bool pick_item(const recycler::Detection& target, const Look& view, const srf::msgs::Vector3& where, std::string& error);
  bool verify_pick(const srf::msgs::Vector3& where, std::string& error);
  bool deliver(std::string& error);  // 회수통 찾기 → 접근 → 태그 → 넣기
  bool creep_to(double stop_x, double& front);
  bool map_free(double x, double y, double radius) const;  // 지도에서 그 둘레가 비었나
  bool shift_for_grasp(double meters, const srf::msgs::Vector3& target);  // 집기 자리 맞추기: 벽 4 cm 앞까지 붙을 수 있다  // 앞 라이다 점이 stop_x 가 될 때까지 천천히 붙는다
  bool still_holding(std::string& error);        // 쥔 물체가 빠졌으면 false (dropped_)
  bool arm_reaches(const srf::msgs::Vector3& tcp, double pitch, double footprint_z) const;  // 기구학으로 닿나 (기계 관절 범위)
  bool arm_reaches_any(const srf::msgs::Vector3& tcp) const;  // 어떤 pitch 로든 (내려가기 전 자리까지) 닿나
  // VLA (tools/vla_server.py /act): 지금 관측 → 첫 행동의 팔 관절 → 정기구학 손끝 (base_link). 서버가 없거나 답이 이상하면 nullopt
  std::optional<srf::msgs::Vector3> vla_suggest(const recycler::Detection& target, const srf::msgs::Vector3& where);
  struct PiSeen {
    srf::msgs::Vector3 center;  // 바닥 물체 가운데 (base_link)
    double height = 0.0;        // 옆에서 본 실제 높이 (m) — 누움 3~5 cm · 서 있음 10~17 cm
    bool top_cut = false;       // 화면 위로 잘렸다 (실제는 더 높다)
  };
  std::optional<PiSeen> refine_with_pi(const recycler::Detection& target, const srf::msgs::Vector3& where);  // Pi 로 바닥 물체 가운데·높이
  std::optional<double> grasp_height_error(const recycler::Detection& target, const srf::msgs::Vector3& grasp, bool standing);  // Pi: 그리퍼 끝이 물체보다 얼마나 위 (m)
  bool pick_from_deck(const recycler::Detection& target, const srf::msgs::Vector3& where, std::string& error);  // 상판에 떨어진 것
  double rear_clearance() const;
  std::optional<srf::msgs::Vector3> held_at(const std::string& frame) const;
  bool in_own_body(double x, double y) const;  // 라이다 점 (base_scan) 이 로봇 몸 네모 안 (상판 위 물체)
  mutable srf::msgs::Vector3 around_point_;  // around_clearance 가 찾은 가장 가까운 점 (라이다 좌표, 로그용)  // 쥐고 있으면 그리퍼 끝 자리 (라이다 판단에서 뺀다)  // 몸 뒤 끝에서 바로 뒤 라이다 점까지
  bool would_hit(const srf::msgs::Twist& twist, double dt, const std::optional<srf::msgs::Vector3>& target, double margin) const;  // 움직일 몸에 라이다 점이 드나
  bool safe_twist(srf::msgs::Twist& twist, const std::optional<srf::msgs::Vector3>& target, double margin) const;  // 닿으면 돌기만→가기만→멈춤 (멈추면 true)
  bool nudge_item(recycler::Detection& target, Look& view, srf::msgs::Vector3& where, double diff, double length, double width, std::string& error);
  std::optional<std::array<double, 3>> staging_pose(const srf::msgs::Vector3& front_base, std::optional<double> prefer = std::nullopt, bool only_normal = false);  // 회수통 앞 대기 자리 (지도 x, y, yaw)
  bool dropped_ = false;
  std::optional<double> front_wall() const;  // 바로 정면 라이다 가운데값 (회수통 앞 벽·뒷벽)
  bool push_box(const recycler::Detection& box, double side, bool holding, std::string& error);

  // ---- 감각 ----
  std::optional<Look> look(std::string& error);  // 지금 이후에 찍힌 영상으로 검출 + 3D
  // Pi 카메라: 지금 이후에 찍힌 영상으로 검출 + 태그. 3D 는 상자 아래 끝 가운데를 바닥에 투영 (깊이 없음 · 낮게 정면이라 정확하다)
  std::optional<Look> look_pi(std::string& error);
  void publish_seen(const Look& view, const std::optional<recycler::Detection>& locked);
  std::optional<srf::msgs::Vector3> to_map(const srf::msgs::Vector3& base_point) const;
  std::optional<srf::msgs::Vector3> to_base(const srf::msgs::Vector3& odom_point) const;
  bool in_known_bin(const srf::msgs::Vector3& map_point) const;  // 기억한 회수통 (아는 모든 종류) 안인가
  double bin_distance(const srf::msgs::Vector3& map_point) const;  // 가장 가까운 회수통 마커 자리까지 (m) — 통 가까운 물품부터 치운다
  bool near_known(const std::vector<srf::msgs::Vector3>& places, const srf::msgs::Vector3& odom_point, double radius) const;
  Joints joints() const;
  // 로봇이 곧게 지나갈 폭 안 라이다 점까지 앞 거리 (자기 팔은 뺀다). target(base_link) 이 있으면 그 둘레 점도 뺀다
  //   (라이다가 바닥 위 13 cm 라 서 있는 캔·페트는 라이다에 보인다 — 집으러 가는 물체를 장애물로 보지 않게)
  std::vector<std::pair<std::array<double, 4>, std::string>> rejected_;  // 마지막 choose 가 고르지 않은 대상 종류 (bbox, 까닭)
  mutable std::optional<srf::msgs::Vector3> block_point_;  // front_clearance 가 찾은 앞을 막은 점 (base_link)
  double front_clearance(const std::optional<srf::msgs::Vector3>& target = std::nullopt, double margin = 0.09) const;
  double side_clearance(bool left) const;  // 옆 60~120° 라이다 최소 거리
  double around_clearance() const;         // 사방 라이다 최소 거리 (자기 팔은 뺀다) — 제자리에서 돌아도 되나
  std::optional<srf::msgs::Point> next_spot();  // 아직 안 둘러본 지도 자리

  // ---- 움직임 ----
  bool move_joints(const Joints& goal, double grip, std::string& error, double speed = 1.0);
  bool move_pose(const srf::msgs::Vector3& tcp, const std::vector<double>& pitches_deg, double grip, std::string& error,
                 double speed = 1.0);
  bool move_preset(const std::string& preset, std::string& error);
  bool grip(double width, std::string& error);
  bool move_base(double meters, double degrees, bool close_range, std::string& error, double turn_speed = 0.0);
  bool turn_safely(double degrees, std::string& error);  // 몸 둘레가 비었을 때만 (아니면 조금 물러나서) 돈다
  bool navigate_to(double x, double y, std::optional<double> yaw, std::string& error);
  bool navigate_leg(double x, double y, std::optional<double> yaw, std::string& error);  // Nav2 한 번 (박스 막힘 처리 포함)
  bool nav2_goal(double x, double y, std::optional<double> yaw, std::string& error);  // Nav2 한 번 (막혀 서면 nav_blocked_)
  bool nav_blocked_ = false;
  bool manual_arm(bool on);
  void command_arm(const Joints& q, double grip);
  void stop_base();
  bool wait(double seconds);
  double jitter(double lo, double hi);  // 다시 할 때 조건을 바꾸는 무작위 값 (미션마다 씨앗을 로그에 남긴다)
  bool stopping() const;

  void set_phase(const std::string& phase, const std::string& detail = {});
  // 상태 (viz 분리수거 탭): 향하는 곳 — kind: item|bin|spot|home, 자리는 지도(map) 좌표로 남긴다 (base_link 는 움직이면 바뀐다)
  void set_focus(const std::string& kind, const std::string& label, const std::optional<srf::msgs::Vector3>& base_point);
  void publish_status(const std::string& state);

  Options options_;
  std::unique_ptr<Server> server_;
  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<NavClient> nav_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::Image> color_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  srf::Subscription<srf::msgs::Image> pi_subscription_;
  srf::Subscription<srf::msgs::JointState> joint_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
  srf::Subscription<srf::msgs::OccupancyGrid> map_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;  // 지도 파일의 회수통 자리 (kind=station · category=bin)
  struct Station {
    std::string kind;
    srf::msgs::Vector3 at;  // 안쪽 가운데 (지도)
    double yaw = 0;  // 통 안쪽을 보는 방향
  };
  std::vector<srf::msgs::Point> search_spots_;  // 지도 마커 (kind=search) 의 둘러볼 자리 (mutex_ 로 지킨다)
  struct Lane {
    double x0, x1, cx, cy;  // 구역 x 범위와 가운데
    int order;
  };
  std::vector<Lane> lanes_;  // 지도 마커 zones (kind=lane) 세로로 나눈 길 구역 (mutex_ 로 지킨다)
  std::vector<Station> stations_;  // mutex_ 로 지킨다

  mutable std::mutex mutex_;
  srf::msgs::Image color_, depth_, pi_;
  bool pi_seen_ = false;
  bool color_seen_ = false, depth_seen_ = false;
  Joints joints_{};
  bool joints_seen_ = false;
  double gripper_current_ = std::numeric_limits<double>::quiet_NaN();  // gripper_left_joint 전류 (A, joint_states effort)
  double gripper_ = std::numeric_limits<double>::quiet_NaN();  // gripper_left_joint (m, 아직 못 받았으면 NaN) — 쥔 물체가 있으면 그 폭에서 멈춘다, 없으면 끝까지 닫힌다
  srf::msgs::LaserScan scan_;
  bool scan_seen_ = false;
  srf::msgs::OccupancyGrid map_;
  bool map_seen_ = false;

  std::atomic<bool> running_{false};
  // 비동기 관측 (미션 동안): 관측 스레드가 영상을 계속 검출기에 보내 결과를 큐에 쌓고, 미션 스레드가 wait 동안 기억에 넣는다
  std::thread observer_;
  std::atomic<bool> observing_{false};
  std::optional<std::pair<srf::msgs::Vector3, std::chrono::steady_clock::time_point>> lock_shown_;  // viz 에 LOCK 으로 그린 대상 (지도 자리 · 때) — 미션 스레드만
  std::mutex observed_mutex_;
  std::deque<Look> observed_;
  std::thread::id mission_thread_;
  // 검출 보기 (viz 토글 recycle/watch): 미션 없이도 영상을 검출기에 보내 recycle/seen 으로 박스만 보여 준다. 미션 중엔 쉰다 (관측 스레드가 한다)
  std::thread watcher_;
  std::atomic<bool> watching_{false};
  std::atomic<bool> stop_{false};
  srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>* handle_ = nullptr;  // 도는 goal (run 안에서만)
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                        srf::msgs::moveit::MoveGroupResult>> arm_goal_;
  std::mutex arm_mutex_;

  // 미션 상태 (run 스레드만 쓴다; status 는 status_mutex_)
  std::string category_;  // 명령 (can · pet · paper · all)
  std::string kind_;      // 지금 다루는 물체의 종류
  std::string vla_note_;  // 마지막 VLA 제안 결과 (상태·viz)
  std::string goal_id_;
  int placed_ = 0;
  int attempt_ = 1;  // 지금 물체를 몇 번째 해 보나 — 2 부터는 같은 방법을 그대로 되풀이하지 않고 조건을 조금씩 바꾼다
  std::mt19937 rng_;
  bool blocked_ = false;                        // 마지막 추종 접근이 앞이 막혀 멈췄나
  bool in_bin_ = false;                         // 마지막 추종 접근에서 놓친 자리가 회수통 상자 안이었나 (회수통에 든 물체)
  struct Skipped {
    srf::msgs::Vector3 at;    // 넘긴 물체 자리 (map)
    srf::msgs::Vector3 from;  // 그때 로봇 자리 (map) — 여기서 떠나 다른 방향에서 보면 다시 해 본다
    int times = 0;            // 넘긴 횟수 (kMaxSkips 번이면 이 미션에서는 그만)
  };
  std::vector<Skipped> skipped_;
  // 물체 기억 (tracker): 본 캔·페트·종이 자리 (지도 map 좌표 — 지도 위에 체크해 두는 것과 같다. 위치 보정이 되어도 틀어지지 않는다). 로봇이 움직여도 TF 로 지금 어디 있는지 안다 → 찾기는 기억한 곳부터 간다.
  //   다시 보면 고치고, 보일 자리인데 연달아 안 보이면 지운다
  struct Memory {
    std::string category, label;
    srf::msgs::Vector3 at;  // odom (z = 물체 가운데 높이)
    int seen = 0, misses = 0;
    srf::msgs::Vector3 scale;  // 크기 (m): x 긴 축 · y 짧은 축 · z 높이 — 손목 깊이로 잰 보이는 폭·높이 (Pi 는 깊이가 없어 안 잰다)
    double yaw = 0.0;          // 긴 축 방향 (map, rad)
    int id = 0;                // 처음 기억할 때 붙는 고유 번호 — 자리가 갱신돼도 그대로 (마커 이름·속성 id)
  };
  std::vector<Memory> memory_;
  int next_id_ = 1;  // 기억 고유 번호 (물품·박스 공통, 미션이 바뀌어도 이어진다)
  std::map<std::string, srf::msgs::Vector3> known_bins_;  // 회수통: 종류 → 안쪽 가운데 (map)
  std::map<std::string, double> bin_normal_;  // 회수통: 종류 → 태그 면 법선 (map, rad: 통 밖 로봇 쪽) — 태그 자세에서만 (정확하다)
  std::map<std::string, double> bin_yaw_;  // 회수통: 종류 → 앞에서 안쪽으로 보는 방향 (map, rad) — 마커 상자 방향
  double yaw_in_map(double base_yaw) const;  // base_link 방향 → map 방향
  // 영상을 찍은 때의 몸 기준 3D (검출·카메라 자세) 를 지금 몸 기준으로 옮긴다 — 검출기 왕복 동안 로봇이 움직이거나 돌면
  //   (100배속이면 수 초) 그만큼 기억·접근이 통째로 틀어졌다. 검출 직후 한 번 (기억하기 전)
  bool to_now(Look& view);
  std::optional<Look> capture_rs(double after, bool observer, std::string& error);  // 영상 + 검출 + 3D (기억은 하지 않는다)
  std::optional<Look> capture_pi(double after, bool observer, std::string& error);
  void start_observer();
  void stop_observer();
  void observe_loop();
  void watch_loop();
  void absorb_observations();  // 관측 큐 → 자세 보정 → 기억 (미션 스레드에서만)
  bool pause(double seconds, bool observer);  // 벽시계로 잠깐 (관측을 끄면 관측 스레드는 바로 나온다)
  std::optional<srf::msgs::Transform> odom_from_base_at(double stamp) const;  // 영상 찍은 때의 odom ← base_link
  struct Box {
    srf::msgs::Vector3 at;  // 박스 가운데 (map): 검출 상자 가운데를 역투영한 앞면 점 → 시선 방향으로 반 깊이 안쪽
    int seen = 0, misses = 0;
    srf::msgs::Vector3 scale{0.20, 0.20, 0.20};  // x 시선 방향 깊이 · y 보이는 폭 · z 높이 (m)
    double yaw = 0.0;                            // 처음 본 시선 방향 (map, rad)
    int id = 0;                                  // 고유 번호 (Memory 와 같다)
  };
  std::vector<std::pair<srf::msgs::Vector3, int>> pushed_at_;  // 민 자리 (map) · 횟수 — 같은 자리를 계속 밀면 박스가 아니다
  std::vector<Box> boxes_;  // 본 박스 — 화면에 없어도 막은 라이다 점이 박스인지 안다. 보일 자리인데 없으면 지운다 (밀려 갔다)
  void remember(const Look& view);  // 영상마다: 검출을 기억에 더하고, 보일 자리인데 없으면 지운다
  void publish_memory();  // 기억 → map_marker 휘발성 마커 (persistent=false, owner=recycler): scan_object_filter · viz
  std::set<std::string> memory_markers_;  // map_marker 에 넣어 둔 기억 마커 이름 (없어진 것은 지운다)
  std::string map_text(const srf::msgs::Vector3& base_point) const;  // 로그용 지도 좌표
  bool on_body(const srf::msgs::Vector3& p) const;  // base_link 점이 로봇 몸 위인가
  bool too_big(const recycler::Detection& d) const;  // 물품 종류인데 실제 크기가 박스만 하다
  std::optional<Memory> recall(const std::string& what);  // 지금 갈 기억 (가까운 것, 넘긴 것·회수통 안은 빼고)
  void forget(const srf::msgs::Vector3& odom);            // 그 자리 기억을 지운다 (집었다·가 봤더니 없다)
  std::optional<recycler::Detection> visit(const Memory& m, const std::string& what, Look& view, std::string& error);
  std::vector<srf::msgs::Vector3> bins_;        // 본 회수통 자리 (map) — 안에 든 물체는 대상에서 뺀다
  std::vector<srf::msgs::Point> visited_spots_; // 둘러본 자리 (지도)
  std::optional<std::array<double, 3>> start_;  // 출발 자리 (지도 x, y, yaw) — 다 끝나면 돌아온다
  mutable std::mutex status_mutex_;
  std::string phase_, detail_, state_ = "idle";
  std::string holding_;                         // 쥔 물체 (종류/이름, 없으면 빈 글자)
  std::string focus_kind_, focus_label_;        // 향하는 곳
  std::optional<srf::msgs::Vector3> focus_at_;  // 향하는 곳 (map)
};

}  // namespace srf_recycling_ws
