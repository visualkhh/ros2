#pragma once

#include <any>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <limits>
#include <optional>
#include <map>
#include <random>
#include <set>
#include <thread>
#include <string>
#include <vector>

#include "nodes/detect/perception.hpp"
#include "nodes/nav/nav_cell_planner.hpp"
#include "nodes/mission/mission_policy.hpp"
#include "nodes/mission/skills/skills.hpp"
#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/net/rpc.hpp"
#include "srf/net/rpc_codec.hpp"
#include "srf/node.hpp"
#include "srf/nodes/moveit/move_group.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

// 분리수거 미션 노드 (documents/strategy-2v.md):
//   분리수거해: 탐색 경로 (마커 search_N) 1번 자리까지 셀 이동 → 탐색 점마다 가서 둘러본다 (높게 · 숙여 · 발밑, 고개 좌우 + 몸 한 바퀴)
//               → 대상 (캔·페트·종이 마커) 이 보이면: 집고 → 그 종류 회수통 approach 로 가서 넣고 → 마지막 탐색 점으로 돌아와 이어 탐색
//   중지하고 처음위치로: 하던 것을 멈추고 robot_home 으로 셀 이동
//   action  recycle (goal·feedback·result = String): viz 분리수거 탭의 명령 문장 "분리수거해" · "중지하고 처음위치로"
//   service recycle/stop (Trigger): 하던 미션 중지 (그 자리에 선다) — 스킬 전부
//   topic   recycle/status (String JSON, 래치): {"state": idle|running|done|failed|stopped, "command", "detail"}
//   스킬 (skills/skills.hpp): goal 은 명령 문장 또는 {"skill":"clear"} · {"skill":"pose","name":"stow"} — 같은 자원을 쓰는 스킬이 돌면 거부
//   service skills/stop (String {"skill"}): 그 스킬 중지 · topic skills/status (String JSON, 래치): 바뀔 때 + 1 초마다
//   부르는 것: object_detector/set_watch (SetBool) · object_detector/seen (구독) · bt_navigator navigate_through_poses
//   가는 길에 검출한 물체 (map_markers owner=object_detector) 가 원본 scan 으로 바로 앞을 막으면: 주행 취소 → 붙어서 팔 (move_action) 로 옆으로 쓸고 → 다시 간다
//   (cmd_vel_recycle: 붙는 걸음, 충돌 감시가 보지 않는다 — 라이다로 직접 선다)
namespace srf_recycling_ws {

// action "recycle" (goal·feedback·result 모두 String) 을 네트워크로 주고받는 코덱.
//   srf 의 도메인 액션 코덱 등록 방식 (srf/net/rpc.hpp register_action_codec). 로봇(mission)과 viz-web 양쪽이 부른다.
inline void register_recycle_action_codec() {
  static std::once_flag once;
  std::call_once(once, [] {
    const auto encode = [](const std::any& value) -> std::vector<std::uint8_t> {
      const auto* text = std::any_cast<srf::msgs::String>(&value);
      if (text == nullptr) return {};
      srf::net::RpcWriter w;
      w.str(text->data);
      return std::move(w.data);
    };
    const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any {
      srf::net::RpcReader r(data, size);
      srf::msgs::String text{r.str()};
      if (!r.ok()) return {};
      return std::any(std::move(text));
    };
    srf::net::ActionCodec codec;
    codec.name = "recycle";
    codec.encode_goal = encode;
    codec.decode_goal = decode;
    codec.encode_feedback = encode;
    codec.decode_feedback = decode;
    codec.encode_result = encode;
    codec.decode_result = decode;
    srf::net::register_action_codec(std::move(codec));
  });
}

// 명령 문장 → 스킬 이름 ("recycle" · "home" (중지하고 처음위치로) · "track" · "clear" · "detect"). 모르는 문장이면 nullopt
std::optional<std::string> parse_command(const std::string& text);
// 탐색 경로: 마커 kind=search (search_1, search_2, … 번호 순) 의 자리·방향. 없으면 빈 목록
std::vector<srf::msgs::Pose2D> search_route(const srf::msgs::MapMarkers& markers);
// 찾을 물체: object_detector 마커 중 찾는 종류 (wanted) · 두 번 넘게 본 것 · 넘긴 것 (skipped: 이름 → 그때 본 횟수, 5번 더 보이면 다시) 아님 · (x, y) 에서 range 안 — 가장 가까운 것
const srf::msgs::MapMarker* pick_target(const srf::msgs::MapMarkers& markers, const std::set<std::string>& wanted,
                                        const std::map<std::string, int>& skipped, double x, double y, double range);
// object_detector/seen 한 장 (RealSense) 의 물체들: 종류 · 3D 자리 (base_link, 찍은 때) · 화면 세로 가운데 (0~1000). 3D 없는 것은 뺀다
struct SeenObject {
  std::string category;
  srf::msgs::Point base;
  double cy = 500.0;
  double cx = 500.0;
  bool has_base = true;
  double axis_yaw = std::numeric_limits<double>::quiet_NaN();  // 깊이 덩어리의 바닥 위 긴 축 (base_link, rad)
  double elongation = 0.0;
  double image_angle = std::numeric_limits<double>::quiet_NaN();  // 검출 모델이 준 화면 속 긴 축 (도, 0 = 화면 가로)
  double image_angle_confidence = 0.0;
  std::int64_t track_id = -1;  // object_detector 트랙 (seen 의 track.id) — 없으면 -1  // 깊이로 3D 를 잡았다 (아니면 화면 상자만 — 그리퍼 사이 시야 맞추기에만 쓴다)
};
// with_boxes: 3D 없는 상자도 (화면 자리 cx·cy 만) 넣는다
std::vector<SeenObject> parse_seen(const srf::Json& seen, bool with_boxes = false);
// 팔 (joint1~4) 자세에서 카메라 (link5 에서 본 cam) 와 손끝 (그리퍼 사이) 의 base_link 자리 — URDF 기구학
// 손끝 (base_link) 을 그 pitch (rad, 아래로 +) 로 둘 수 있나 — OpenMANIPULATOR-X 기하
bool arm_reaches(const srf::msgs::Point& tcp, double pitch, double footprint_z);
constexpr double kArmYawX = 0.08;  // joint1 축이 base_link 뒤 0.08 m
std::array<srf::msgs::Point, 2> arm_camera_tcp(const std::array<double, 4>& q, const srf::msgs::Point& cam, double footprint_z);
// 그리퍼 축 (손목 → 손끝) 이 at 을 지나고 at 이 카메라 화면 안에 드는 팔 자세 — 손끝이 at 에서 standoff 쯤, 손목 pitch_deg 쪽.
//   그런 자세가 없으면 (멀다) 카메라 광축이 at 을 지나는 자세. 둘 다 없으면 nullopt
//   joint1 은 j1_min ~ j1_max 안에서만 (joint1 = 0 은 몸 뒤)
//   camera_first: 카메라 광축 자세를 먼저 (트래킹 — 카메라를 물체에서 0.3 m 쯤 두면 그리퍼 축 자세에서는 물체가 화면 위 끝에 걸려 잘렸다)
std::optional<std::array<double, 4>> aim_joints(const srf::msgs::Point& at, const srf::msgs::Point& cam, double footprint_z, double standoff, double pitch_deg,
                                               double j1_min = -2.82, double j1_max = 2.82, bool camera_first = false);
// 화면 서보 (skills/track.cpp): 팔 q 에서 물체 obj (base_link) 가 + 시선 (ray: 광학 x/z · y/z) 에서 벗어난 각 (가로 · 세로 rad) 과 카메라 → 물체 거리.
//   link5_camera: TF link5 → camera_color_optical_frame
std::array<double, 3> servo_error(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj,
                                  const std::array<double, 2>& ray, double footprint_z);
// 주행 트래킹 (skills/drive_track.cpp): 팔 q (joint2~4 는 그대로) 에서 물체 obj 를 + 시선 (ray) 가로에 둘 joint1 — 가로 각 오차를 joint1 로 뉴턴 한 걸음. 못 풀면 q[0]
double joint1_aim(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj, const std::array<double, 2>& ray, double footprint_z);
// 흔들림 줄이기 한 틱: 목표 aim 을 want 쪽으로 smooth 만큼 (저역 통과). aim 이 q 에서 deadband (rad) 안이면 그 자리,
//   밖이면 넘은 만큼만 joint1 을 옮긴다 (한 틱 max_step 까지 — 속도 제한). 돌려줌 {다음 joint1, 다음 aim}
std::array<double, 2> joint1_follow(double q, double aim, double want, double deadband, double smooth, double max_step);
// 누운 것 정렬 (사용자 2026-12-10): 물체 가운데 (base_link x,y) · 긴 축 (base_link rad) · 길이 → 긴 축이 팔 방향 (joint1 축 = base_link x -arm_x) 과
//   off_limit 넘게 어긋났으면 먼 끝을 팔 방향 선 쪽으로 미는 바닥 호 {반지름 (joint1 축에서), 시작 각, 끝 각, 어긋난 각}. 안 어긋났으면 없음
std::optional<std::array<double, 4>> align_push_arc(double px, double py, double axis, double length, double arm_x, double off_limit, double over);
// 한 걸음: 물체가 + 시선 위 · 카메라에서 standoff 에 오게 (+ 에 두기가 먼저 — 닿지 않으면 거리는 덜 맞춘다) 남은 오차의 gain 만큼, 관절마다 max_step 까지
std::array<double, 4> visual_servo_step(const std::array<double, 4>& q, const srf::msgs::Transform& link5_camera, const srf::msgs::Point& obj,
                                        const std::array<double, 2>& ray, double standoff, double pitch_rad, double footprint_z, double gain, double max_step);
// 몸 앞 통로 (base_link, x > 몸 앞 끝 0.07 · |y| < half_width) 안 가장 가까운 라이다 점 (base_link). 없으면 nullopt
std::optional<srf::msgs::Point> front_point(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& base_from_scan, double half_width);
// 지도 점 (x, y) 이 object_detector 가 올린 물체 (회수통 빼고) 둘레 (반경 radius + margin) 안이면 그 마커
// 앞 점 (base_link) 에 붙은 물체의 옆 끝 (y 최소·최대): 앞 점 깊이 둘레의 라이다 점을 옆으로 이어 가다 깊이가 멀리 튀는 곳. 앞 점이 스캔에 없으면 nullopt
std::optional<std::pair<double, double>> front_extent(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& base_from_scan,
                                                     const srf::msgs::Point& front);
const srf::msgs::MapMarker* object_at(const srf::msgs::MapMarkers& markers, double x, double y, double margin);
// 이동 스킬 목표: {"marker": 이름} (그 마커 자리 · 방향) 또는 {"x","y"} (방향은 from 에서 가는 쪽). "yaw" (rad) 를 주면 그 방향. 못 정하면 nullopt (error)
std::optional<srf::msgs::Pose2D> goto_goal(const srf::Json& args, const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& from, std::string& error);
// 둘러보기 스킬: after 에 새로 생긴 object_detector 마커 — before 에 같은 이름이나 same_m 안 마커가 있던 것은 뺀다
std::vector<srf::msgs::MapMarker> new_markers(const srf::msgs::MapMarkers& before, const srf::msgs::MapMarkers& after, double same_m = 0.15);

class MissionManager final : public srf::Node {
 public:
  // aim_offset: artifacts/configs/ 아래 그리퍼 조준 offset 파일 (시뮬레이터는 sim_ 것)
  // camera: 손목 RealSense 화각 (object_detector 와 같은 값 — 치우기 전 depth 로 크기를 잰다)
  explicit MissionManager(srf::Context& context, std::string aim_offset = "offset/real_vla_gripper_offset.json", detector::CameraModel camera = {});
  ~MissionManager() override;

  MissionManager(const MissionManager&) = delete;
  MissionManager& operator=(const MissionManager&) = delete;

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using Handle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
  struct Blocker {
    std::string name, category;
    srf::msgs::Point front;   // 막은 라이다 점 (base_link)
    srf::msgs::Point center;  // 물체 마커 가운데 (base_link)
    srf::msgs::Point map;     // 물체 마커 가운데 (map)
    double yaw = 0.0;         // 마커 방향 (map) — depth 로 잰 긴 축
    srf::msgs::Vector3 size;  // 마커 크기 (depth 로 잰 길이·폭·높이)
  };
  using VlaClient = srf::ActionClient<srf::msgs::String, srf::msgs::String, srf::msgs::String>;  // vla_pilot 의 vla_pick
  using ThroughClient = srf::ActionClient<srf::msgs::nav2::NavigateThroughPosesGoal, srf::msgs::nav2::NavigateThroughPosesFeedback,
                                          srf::msgs::nav2::NavigateThroughPosesResult>;
  enum class Drive { Arrived, Found, Stopped, Failed };
  struct Target {  // 찾은 물체 (object_detector 마커 — depth 로 잰 자리·긴 축·크기)
    std::string name, category;
    srf::msgs::Point map;
    double yaw = 0.0;
    srf::msgs::Vector3 size;
  };

  struct SkillEnd {
    std::string state, detail;  // state: done · failed · stopped
  };
  srf::msgs::String run(Handle& handle);  // 스킬 하나: 자원을 쥐고 → run_skill → 상태판에 끝
  srf::msgs::String run_skill(Handle& handle, const std::string& command, const std::string& text, const srf::Json& args);
  srf::msgs::String shape_detect(Handle& handle);  // 형태 감지: 깊이만으로 3D 마킹 (shape_* 마커) — 중지할 때까지
  srf::msgs::String detect(Handle& handle);  // 감지: 검출을 켜고 중지할 때까지 — 결과는 확정 트랙 (1 s 마다)
  srf::msgs::String remember(const srf::Json& args);  // 기억: 이름 붙인 위치 마커 넣기 · 지우기 (object_detector/remember · forget)
  SkillEnd skill_track(Handle& handle, int generation, const std::string& target, srf::Json& result);  // skills/track.cpp — target: 트랙 id · 마커 이름 ("" = + 에 가장 가까운 것)
  SkillEnd skill_approach(Handle& handle, int generation, const srf::Json& args, srf::Json& result);  // skills/approach.cpp — {target, standoff_m}
  // skills/approach.cpp — 스킬 대상 (다가가기 · 줍기): 마커 이름이면 그 마커, 아니면 지금 화면에서 (트랙 id 또는 + 에 가장 가까운 물품, 3 s 까지). id = 트랙 (없으면 -1). 못 찾으면 false (error)
  bool skill_target(Handle& handle, int generation, const std::string& target, Target& t, std::int64_t& id, std::string& error);
  SkillEnd skill_pick(Handle& handle, int generation, const srf::Json& args, srf::Json& result);  // skills/pick.cpp — {target}: 골라 집고 쥔 채 끝낸다
  // 화면 서보 상태 (skills/track.cpp): 물체 자리는 odom 에 (검출 사이는 TF 로 예측), 틱마다 arm_servo/joint_target
  struct Tracker {
    std::string wanted;                     // 트랙 id (숫자) · 마커 이름 · "" (+ 에 가장 가까운 것)
    std::string category;                   // hint 로 찾을 때 이 종류만
    std::optional<srf::msgs::Point> hint;   // 처음 볼 자리 (map) — 보기 전에는 여기를 겨눈다
    double hint_m = 0.35;
    double standoff = 0.30;                 // 카메라 → 물체 (m)
    std::array<double, 4> q{};              // 낸 관절
    srf::msgs::Transform link5_camera;
    double footprint_z = 0.0;
    std::int64_t want_id = -1, track_id = -1;
    bool has = false, confirmed = false, lost_now = false;  // 겨눌 자리가 있다 · 눈으로 봤다 · 지금 놓쳤다
    srf::msgs::Point odom;                  // 물체 자리 (odom)
    std::string category_seen;
    std::optional<SeenObject> fresh;        // 이번 틱에 새로 본 대상 (base_link, 찍은 때)
    double fresh_yaw = 0.0;                 // 그때 몸 방향 (odom)
    std::array<double, 2> cross{500.0, 500.0}, last_px{0.0, 0.0}, bias{0.0, 0.0};  // bias: 상자 가운데 − 3D 투영 (화면 px)
    std::array<double, 3> error{};  // 낸 관절로 본 남은 오차 (가로 · 세로 rad, 카메라 거리)
    int ticks = 0;
    std::array<double, 4> step{};  // 앞 틱에 낸 관절 걸음
    int seq = -1;
    std::chrono::steady_clock::time_point started{}, seen_at{}, actual_at{};
    std::optional<std::array<double, 4>> actual;
    int frames = 0, hits = 0, in_cross = 0, lost = 0, jumps = 0;  // 시험 숫자 (track_stats)
    double max_speed = 0.0, speed = 0.0;  // 실제 관절 속도 최대 · 이번 틱 (rad/s)
    bool still = false;                  // 이번 본 장: 물체 · 몸이 서 있었다
    bool joint1_only = false;            // 주행 자세 그대로 joint1 만 (다가가기 — 사용자 2026-12-10: lock on 때 팔이 막 움직인다)
    double aim1 = 0.0;                   // joint1_only: 저역 통과한 joint1 목표
  };
  bool track_begin(Tracker& tr, std::string& error);
  bool track_tick(Tracker& tr);  // 50 ms 기다리고 한 틱 (track_see + 팔 네 관절 화면 서보). 겨눌 자리가 없으면 false (주행 자세 쪽으로)
  void track_see(Tracker& tr);   // 50 ms 기다리고 새 검출로 물체 자리 (odom) · 트랙 id 를 잇는다 — 팔은 안 움직인다 (주행 트래킹도 쓴다)
  std::array<double, 2> track_ray(const std::array<double, 2>& px) const;  // 화면 자리 (0~1000) → 광학 시선 (x/z, y/z)
  srf::msgs::String drive_track(Handle& handle, const srf::Json& args);
  srf::msgs::String grip_check(Handle& handle);  // skills/grip.cpp — 잡기 확인 (계속, 자원 없음)
  SkillEnd skill_place(Handle& handle, int generation, const srf::Json& args, srf::Json& result);  // skills/grip.cpp — 넣기  // skills/drive_track.cpp — 주행 트래킹 (계속, 감지처럼 run_skill 밖: goto 와 같이 돈다)
  void track_end(Tracker& tr);
  double track_lost_s(const Tracker& tr) const;  // 마지막 본 뒤 (못 봤으면 시작 뒤) 초
  std::optional<srf::msgs::Point> track_where(const Tracker& tr);  // 지금 base_link 자리 (예측)
  srf::Json track_stats(const Tracker& tr);
  SkillEnd skill_clear(Handle& handle, int generation);  // skills/clear.cpp
  SkillEnd skill_pose(Handle& handle, int generation, const std::string& name, srf::Json& result);  // skills/pose.cpp
  SkillEnd skill_goto(Handle& handle, int generation, const srf::Json& args, srf::Json& result);  // skills/goto.cpp
  SkillEnd skill_shape_scan(Handle& handle, int generation, srf::Json& result);  // skills/shape_scan.cpp
  SkillEnd skill_look_around(Handle& handle, int generation, srf::Json& result);  // skills/look_around.cpp
  SkillEnd skill_action(Handle& handle, int generation, const std::string& name, srf::Json& result);  // skills/action.cpp — 팔 행동 (actions_)
  const std::array<double, 4>& pose(const std::string& name) const;  // poses_ 의 관절 — 없으면 예외 "자세 없음: …"
  void publish_skills();
  // 셀 이동: 지금 자리 → 자리들 (goals) 을 차례로. look 이면 가는 동안 wanted 가 보이면 멈춘다 (Found, found_ 에 종류)
  // aim (map): 가는 동안 고개를 그 마커 쪽으로 (1.5 m 안). look: 탐색 — 고개를 천천히 위아래로 (발밑까지)
  Drive drive(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look, std::string& error,
              const srf::msgs::Point* aim = nullptr);  // 갇히면 뒤로 빼고 다시 (2번)
  void back_out(Handle& handle, int generation, double meters);  // 똑바로 뒤로 (뒤 라이다를 보며)
  void clear_deck(Handle& handle, int generation);  // 차체 위에 떨어진 것을 팔로 쳐내 바닥에 떨군다
  Drive drive_once(Handle& handle, int generation, const std::vector<srf::msgs::Pose2D>& goals, bool look, std::string& error,
                   const srf::msgs::Point* aim = nullptr);
  bool alive(Handle& handle, int generation) const { return generation_.load() == generation && !handle.is_cancel_requested(); }
  void set_watch(bool on);
  std::optional<Target> visible_target();                  // 로봇 둘레 (kSeeRange) 에 찾는 물체가 있으면
  std::optional<Target> refresh(const Target& t, double radius = 0.15);
  std::optional<bool> holding(std::string& why);  // 쥐고 있나: 전류 (있으면) · 그리퍼 위치. 모르면 nullopt (끝까지 닫혔는데 전류가 없다)
  bool still_on_floor(const std::string& category, const srf::msgs::Point& spot);  // 그 자리 (map, floor_match_m) 트랙이 집은 뒤에 다시 보였나 (object_detector/tracks)          // 같은 이름 마커의 새 자리 (없으면 nullopt)
  bool collect(Handle& handle, int generation, const Target& t, std::string& error);  // 집기 → 회수통 넣기
  bool pick(Handle& handle, int generation, const Target& t, std::string& error);
  bool vla_pick(Handle& handle, int generation, const Target& t, const srf::msgs::Point& at, std::string& error);
  // 팔이 선 뒤의 손목 color · depth 한 쌍 + 그 시각 TF (locate_shape 에 넣는 꼴)
  bool grab_frame(Handle& handle, int generation, detector::Frame& frame, std::string& why);
  // AI 서버 (tools/cloude/cloude_ai_server.py POST /<provider>/vla) 한 번의 답: 몸 미세 조정 (돌고 → 앞으로) 다음 팔 관절 차례 (j1~j4 · 그리퍼)
  struct AiPlan {
    std::optional<bool> standing;                // 서 있나 (모르면 nullopt)
    double turn_rad = 0.0, forward_m = 0.0;      // 먼저 제자리에서 돌고 (+ 왼쪽) 앞으로
    std::vector<std::array<double, 5>> joints;   // 그다음 이 차례로 (준비 → 내려가기 → 쥐기 → 들기)
  };
  // 손목 영상 + 지금 상태 (TF · 관절 · 카메라 · lock on 대상) 를 한 번 보낸다 (사용자 2026-12-11: 호출 한 번에 다 받는다).
  //   상자를 depth 로 재면 p (base_link) 를 고친다 — AI 관절로 못 집으면 스크립트 집기가 그 p 로
  AiPlan claude_plan(Handle& handle, int generation, const Target& t, srf::msgs::Point& p);
  // AI 답대로 몸을 움직이고 관절 차례를 밟아 쥔다 (범위 · 바닥 검사에 걸리면 움직이지 않고 false). 몸을 움직였으면 p 를 새 몸 기준으로 고친다
  bool claude_grasp(Handle& handle, int generation, const Target& t, const AiPlan& plan, srf::msgs::Point& p, std::string& error);
  // 쥔 뒤: 들고 가는 자세 (carry) 로 옮기고 쥐었나 본다 (그리퍼 · 전류, 모르면 집은 자리를 다시 본다)
  bool carry_and_check(Handle& handle, int generation, const Target& t, const srf::msgs::Point& pick_spot, std::string& error);
  // tcp (base_link) 가 heights 높이마다 팔이 닿게: 안 닿으면 몸을 앞뒤로 (15 cm 까지) 옮기고 tcp 를 다시 잰다
  bool fit_reach(Handle& handle, int generation, srf::msgs::Point& tcp, const std::vector<double>& heights, std::string& error);
  // skills/approach.cpp — 화면 서보로 물체를 붙든 채 바퀴로 몸 정면 stand_x (lock_stand_x_ 또는 lockon.pick_x_m) 까지. where = 몸 앞 물체 (base_link)
  //   align: 누운 것은 긴 축이 몸 앞 방향과 realign_off_rad 안이 되게 (멀면 실패 + lie_axis (map) — 부른 쪽이 긴 축 끝으로 다시 간다)
  bool approach_to(Handle& handle, int generation, const Target& t, srf::msgs::Point& where, std::string& error, bool align = false, double* lie_axis = nullptr,
                   std::int64_t track_id = -1);
  // 그리퍼 사이 시야로 맞춘다: 손 위 (height) 에서 손목 카메라 화면의 물체 상자 가운데를 손끝이 비치는 화면 자리로 오게 p (base_link) 를 고친다
  void align_between_fingers(Handle& handle, int generation, const Target& t, srf::msgs::Point& p, double height, double prefer);  // 눈 lock on 접근 → where = 몸 앞 물체 (base_link)
  bool deliver(Handle& handle, int generation, const std::string& category, std::string& error);
  bool release(Handle& handle, int generation, std::string& error);  // 그리퍼를 연다 (쥔 것을 놓는다)
  Drive look_around(Handle& handle, int generation, std::string& error);  // 선 자리에서 고개·몸을 돌려 본다 (Found · Arrived = 다 봤다)
  bool turn(Handle& handle, int generation, double radians, double speed = 1.6);  // 제자리 회전 (cmd_vel_nav — 충돌 감시를 받는다). 못 돌면 false
  std::optional<srf::msgs::Point> front();                 // 원본 scan 으로 몸 앞 통로의 가장 가까운 점 (base_link)
  std::optional<Blocker> blocker(double stop_x);           // 그 점이 stop_x 보다 가깝고 검출한 물체면
  bool clear_aside(Handle& handle, int generation, const Blocker& b, std::string& error);  // 붙어서 팔로 옆으로 쓴다
  bool arm(Handle& handle, int generation, srf::msgs::moveit::MoveGroupGoal goal, std::string& error);
  bool arm_pose(Handle& handle, int generation, const std::array<double, 4>& q, const std::string& preset, std::string& error);  // 관절 자세 또는 자세 이름 (poses_ — stow · cruise …)
  // prefer: 먼저 해 볼 손목 각 (도, 아래로 +) — 서 있는 것 집기는 88 (위에서), 그 밖 60
  bool arm_to(Handle& handle, int generation, const srf::msgs::Point& tcp, double grip, double speed, std::string& error, double prefer = 60.0);
  void base(double vx, double wz = 0.0);  // cmd_vel_recycle (0 = 선다)
  double side_room(bool left);
  double turn_room(double* angle = nullptr);  // angle: 가장 가까운 점의 방향 (rad, 앞 0)  // 앞 (±40°) 밖 라이다 최소 거리 — 제자리로 돌아도 몸이 안 닿나 (shortcut: 라이다 중심 기준 원, 몸 다각형은 안 본다)  // 옆 (60~120°) 라이다 최소 거리 — 쓸 쪽을 고른다
  void sim_sleep(double seconds);  // 로봇 시간으로 기다린다 (배속과 같은 뜻)
  void publish_status(const std::string& state, const std::string& command, const std::string& detail);

  std::unique_ptr<Server> server_;
  std::unique_ptr<ThroughClient> through_;
  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<VlaClient> vla_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
  srf::Subscription<srf::msgs::OccupancyGrid> map_subscription_;
  std::optional<srf::msgs::OccupancyGrid> map_;  // 정적 지도 (벽 · 회수통) — 라이다로 막은 것이 지도에 없으면 치울 물체
  std::optional<srf::msgs::LaserScan> scan_;
  srf::Subscription<srf::msgs::Image> color_subscription_, depth_subscription_;
  srf::msgs::Image color_, depth_;  // 손목 RealSense 마지막 영상 (mutex_) — 치우기 전 크기 재기
  detector::CameraModel camera_;
  srf::Subscription<srf::msgs::JointState> joint_subscription_;
  std::optional<std::array<double, 5>> joints_;
  double grip_current_ = 0.0 / 0.0;  // 그리퍼 모터 전류 (A, joint_states effort) — 없으면 NaN
  std::atomic<bool> carrying_{false};     // 쥔 채 회수통으로 가는 중 — drive 가 걸음마다 쥐고 있나 본다  // joint1~4 · gripper_left_joint (쓸기 끝나면 이 자세로 돌아간다)
  std::atomic<bool> holding_base_{false};  // 치우는 중: 팔이 움직이는 동안도 cmd_vel_recycle 로 세워 둔다
  bool head_held_ = false;  // 미션이 고개를 직접 쥐었다 (arm_joint_command_mission) — 다음 MoveIt 동작 전에 mux timeout (0.5 s) 만큼 놓는다
  std::string aim_offset_file_;
  std::array<double, 2> aim_offset_px_{0.0, 0.0};  // artifacts/configs/<aim_offset_file_> (명령마다 다시 읽는다)
  std::mutex poses_mutex_;      // poses_ 바꾸기 · skills/status 읽기 (스킬 코드는 그 스킬만 바꾸니 그냥 읽는다)
  std::vector<ArmPose> poses_;  // 팔 자세 (artifacts/configs/poses/manipulator.json — 명령마다 다시 읽는다)
  std::vector<ArmAction> actions_;  // 팔 행동 (같은 파일의 actions — 자세를 차례로)
  SkillBoard skills_;
  srf::Timer skills_timer_;            // skills/status 1 초마다
  std::atomic<bool> detect_stop_{false};
  std::atomic<bool> shape_detect_stop_{false};
  std::atomic<bool> drive_track_stop_{false};
  std::atomic<bool> grip_check_stop_{false};
  std::string held_category_;  // 지금 쥔 것의 종류 (줍기 · 분리수거가 쥐면, 넣으면 비운다) — mutex_
  std::atomic<int> arm_moving_{0};                // arm() (MoveIt) 이 팔을 움직이는 중 — 주행 트래킹이 비켜 준다
  std::atomic<double> drive_track_sent_{-1e9};    // 주행 트래킹이 arm_servo 에 마지막으로 낸 때 (로봇 시간) — arm() 이 mux 가 풀릴 때까지 기다린다
  std::chrono::steady_clock::time_point joints_at_{};  // 마지막 joint_states (mutex_) — 끊겼다 다시 오면 OpenCR 가 다시 켜진 것 → 수납
  MissionPolicy pol_;      // 지금 명령의 정책 (run() 이 명령마다 artifacts/configs/policy/mission/<이름>.yaml 에서 다시 읽는다)
  std::vector<std::pair<srf::msgs::Point, int>> pushed_at_;  // 쓸어 본 자리 (map) · 횟수 — 같은 자리가 또 막히면 그만
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::String> seen_subscription_;
  srf::Subscription<srf::msgs::String> tracks_subscription_;
  srf::Json tracks_ = srf::Json::array();  // object_detector/tracks (mutex_) — 감지 결과 · 집은 자리 다시 보기 · 트래킹
  std::vector<SeenObject> seen_;  // 마지막 RealSense 검출 (mutex_)
  int seen_seq_ = 0;
  double seen_stamp_ = 0.0;  // 그 영상을 찍은 때 (로봇 시간) — 트래킹이 그때 TF 로 3D 를 odom 에 둔다
  std::vector<SeenObject> seen_view_;  // 마지막 RealSense 검출 상자 전부 (3D 없는 것도) — 그리퍼 사이 시야 맞추기 (mutex_)
  std::optional<std::array<double, 2>> seen_gripper_;  // 그 영상에서 손끝이 비치는 화면 자리 (0~1000)
  std::mutex mutex_;
  srf::msgs::MapMarkers markers_;
  std::set<std::string> wanted_;           // 아직 안 넣은 종류 (찾는 것)
  std::optional<Target> found_;            // 찾은 물체 (drive · look_around 가 채운다)
  std::map<std::string, int> skipped_;     // 집기·넣기를 못 해 넘긴 마커 → 그때 본 횟수 (5번 더 보이면 다시 고른다)
  // 눈으로 한 번도 못 본 채 lock on 을 놓친 자리 (종류 · map) → 횟수. 세 번이면 그 둘레 10 cm 마커는 헛것 (검출기가 박스·벽을 이름만 바꿔 계속 부른다)
  struct Ghost {
    std::string category;
    double x = 0.0, y = 0.0;
    int count = 0;
  };
  std::vector<Ghost> ghosts_;
  void skip_ghosts();  // mutex_ 를 쥐고 부른다: 헛것 자리의 마커를 skipped_ 에 넣는다
  // lock on 막판 (집는 자리 20 cm 안) 에 눈으로 본 종류 다수 — 마커 종류와 다르면 이 종류 통에 넣는다 (마커 종류만 믿고 종이를 캔 통에 넣었다, seed 16·25·33)
  std::string eyed_category_;
  std::optional<srf::msgs::Point> lock_far_;
  std::optional<srf::msgs::Point> seen_at_;
  double lock_stand_x_ = 0.0;  // lock on 이 설 거리 (0 = lockon.pick_x_m) — VLA 집기 앞에서는 pick.vla.start_m
  std::string aim_category_;
  std::map<std::pair<int, int>, double> interest_;  // 공간 관심 지도 (map 10 cm 칸) — 탐색 고개 훑기 머무름. 미션마다 비운다
  double update_interest();
  bool wall_between(const srf::msgs::Point& at);
  // 몸 → at (map) 직선에 정적 지도 벽이 있나  // 지금 화면이 덮은 칸을 갱신하고 그중 가장 큰 점수를 돌려준다
  // 지도에 가는 대상을 target_object 마커 (자홍 — 카메라 LOCK 과 같은 색) 로 보인다. at 이 없으면 지운다
  void show_target(const std::optional<srf::msgs::Point>& at, const std::string& name = "");  // 가는 대상의 종류 — 가는 길 영상 추적은 이 종류만 잡는다 (옆 다른 물품으로 갈아타 오갔다)   // 대상에 가는 동안 RealSense 로 잰 그 물체 자리 (map) — lock on 이 마커 대신 여기서 시작한다  // lock on 이 멀다고 돌려준 그 물체 자리 (map) — pick() 이 cell 경로로 간다
  // 미션 단계 (recycle/status 의 phase · target): 탐색 → 대상 (마커로 고른 것으로 간다) → lockon (서서 보고 눈으로 붙든다) → 집기 → 넣기 → 귀환
  std::string phase_, phase_target_;
  void set_phase(const std::string& phase, const std::string& target = "");
  void beep(const std::string& sound);  // buzzer/play — robot_status 가 OpenCR 부저로 (mission_* 멜로디)
  std::string delivered_category_;  // collect 가 넣은 통 종류
  std::map<std::string, int> tries_;  // 종류 → 잇달아 못 집은 횟수 (다가가는 쪽 · 높이를 바꾼다)
  std::mt19937 rng_{20261207};  // 다시 집을 때 다가가는 방향을 흔든다 (씨앗 고정 — 재현)
  std::set<std::string> paused_;      // 이 탐색 점에서는 쉬는 종류 (kMaxTries 번 못 집었다)
  std::string last_candidates_;            // 진단 로그: 후보가 바뀔 때만
  std::atomic<int> generation_{0};         // 새 명령·중지마다 +1 → 하던 run 은 멈춘다
  std::atomic<int> active_{0};             // 돌고 있는 run 수
  std::atomic<bool> closing_{false};
  std::thread boot_;                       // 켜질 때 · OpenCR 가 다시 켜질 때 팔 수납 (자세 스킬 stow)
};

}  // namespace srf_recycling_ws
