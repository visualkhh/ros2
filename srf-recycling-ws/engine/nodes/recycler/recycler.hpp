#pragma once

#include <array>
#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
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
//   서치 → 선택(가장 큰 것) → lock on 접근 → 정렬(쳐서 세로로) → pick → 확인 → 회수통 서치 → 태그 확인 → place → 반복.
//   인식은 추적기(object_tracker: 검출기 서버 + 손목 RealSense 깊이 + TF 로 3D 추적·예측)의 objects/tracked 를 쓴다.
//   팔은 MoveIt(move_action) 관절·자세 목표, 바퀴는 cmd_vel_nav (서치: 충돌 감시) · cmd_vel_recycle (물체·회수통 바로 앞 접근).
// action:  recycle         goal String (명령 문장 또는 "can"|"pet"|"paper") → result String JSON {"ok","category","placed","error"?}
//                         한 번에 하나만 (돌고 있으면 새 goal 을 거절한다). 스케줄러도 이 action 에 문장을 보낸다.
// service: recycle/stop    (Trigger) 하던 미션 중지 — 바퀴 정지·MoveIt 취소
// topic:   recycle/status  (String JSON, 래치) {"state":"idle|running|done|failed|stopped","phase","category","detail","placed","goal_id"}
class Recycler final : public srf::Node {
 public:
  struct Options {
    recycler::CameraModel camera;  // 화각 (화면 상자 → 고개 각도)
  };

  Recycler(srf::Context& context, Options options);
  ~Recycler();

  void emergency_stop();

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using MoveClient = srf::ActionClient<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                       srf::msgs::moveit::MoveGroupResult>;
  using Joints = std::array<double, 4>;

  // 한 번의 관측: 추적기가 지금 이후에 찍힌 영상을 처리한 결과 (물체마다 base_link 위치·크기·화면 상자)
  struct Look {
    recycler::Seen seen;
  };

  srf::msgs::String run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle);
  void set_phase(const std::string& phase, const std::string& detail = {});
  void publish_status(const std::string& state);

  // ---- 미션 단계 (실패하면 error 에 사유) ----
  // what: 물체 종류 또는 "bin". 찾으면 그 검출과 관측을 돌려준다
  std::optional<recycler::Detection> search(const std::string& what, Look& look, std::string& error);
  bool lock_on(const std::string& what, recycler::Detection& target, Look& look, std::string& error);
  // 물체 바로 앞(집을 거리)까지 연속 추종(servo) — 끝나면 target·where(base_link 물체 중심)
  bool approach_item(recycler::Detection& target, Look& look, srf::msgs::Vector3& where, std::string& error);
  bool align_item(recycler::Detection& target, Look& look, srf::msgs::Vector3& where, std::string& error);
  bool pick_item(const recycler::Detection& target, const Look& look, const srf::msgs::Vector3& where, std::string& error);
  bool verify_pick(const srf::msgs::Vector3& where, std::string& error);
  bool deliver(std::string& error);  // 회수통 찾기 → 태그 확인 → place

  // ---- 감각 ----
  std::optional<Look> look(std::string& error);
  std::optional<srf::msgs::Vector3> to_odom(const srf::msgs::Vector3& base_point) const;
  std::optional<srf::msgs::Vector3> to_base(const srf::msgs::Vector3& odom_point) const;
  bool near_known(const std::vector<srf::msgs::Vector3>& places, const srf::msgs::Vector3& odom_point, double radius) const;
  Joints joints() const;
  bool push_box(const recycler::Detection& box, double side, std::string& error);  // 길을 막은 박스를 그리퍼로 옆으로 민다
  double side_clearance(bool left) const;  // 옆 60~120° 라이다 최소 거리 (비켜 갈 쪽)
  double front_clearance() const;  // 로봇이 곧게 지나갈 폭 안 라이다 점까지 앞 거리 (m), 모르면 큰 값

  // ---- 움직임 ----
  bool move_joints(const Joints& goal, double grip, std::string& error, double speed = 1.0);
  bool move_pose(const srf::msgs::Vector3& tcp, const std::vector<double>& pitches_deg, double grip, std::string& error,
                 double speed = 1.0);
  bool grip(double width, std::string& error);
  bool move_base(double meters, double degrees, bool close_range, std::string& error, double turn_speed = 0.0);
  bool move_preset(const std::string& preset, std::string& error);  // MoveIt preset (home·stow)
  bool navigate_to(double x, double y, std::optional<double> yaw, std::string& error);  // 지도 좌표로 Nav2
  bool navigate_near(const srf::msgs::Vector3& target, double standoff, std::string& error);  // 물체 앞으로 Nav2
  std::optional<recycler::Detection> recall(const std::string& what);  // 기억(추적기) 중 가장 가까운 그 종류
  std::optional<recycler::Detection> bring_into_view(const recycler::Detection& target, const std::string& what, Look& view,
                                                     std::string& error);
  bool look_around(std::string& error);  // 제자리 한 바퀴 (추적기가 기억한다)
  std::optional<srf::msgs::Point> next_spot();  // 아직 안 둘러본 지도 자리
  // 연속 추종: 새 영상마다 검출 → 팔 고개(joint1·joint4)로 화면 중앙 + 몸을 돌리고 깊이 거리만큼 전진. 집을 거리면 멈춘다
  bool servo_approach(recycler::Detection& target, Look& view, srf::msgs::Vector3& where, std::string& error);
  bool manual_arm(bool on);  // arm_command_controller (관절 명령을 바로) ↔ joint_trajectory_controller (MoveIt)
  void command_arm(const Joints& q, double grip);
  void stop_base();
  bool wait(double seconds);  // 시뮬레이션 시각으로 (배속에도 맞는다). 중지되면 false
  bool stopping() const;

  Options options_;
  std::unique_ptr<Server> server_;
  std::unique_ptr<MoveClient> move_;
  std::unique_ptr<srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal, srf::msgs::nav2::NavigateToPoseFeedback,
                                    srf::msgs::nav2::NavigateToPoseResult>> nav_;
  srf::Subscription<srf::msgs::OccupancyGrid> map_subscription_;
  srf::msgs::OccupancyGrid map_;
  bool map_seen_ = false;
  std::vector<srf::msgs::Point> visited_spots_;     // 이 미션에서 둘러본 자리 (지도)
  std::optional<std::array<double, 3>> start_;       // 출발 자리 (지도 x, y, yaw) — 다 끝나면 돌아온다
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::String> tracked_subscription_;
  srf::Subscription<srf::msgs::JointState> joint_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;

  mutable std::mutex mutex_;
  std::string tracked_;               // 마지막 objects/tracked
  double tracked_frame_stamp_ = -1.0;  // 그 결과가 처리한 영상 시각
  Joints joints_{};
  double gripper_ = 0.0;
  bool joints_seen_ = false;
  srf::msgs::LaserScan scan_;
  bool scan_seen_ = false;

  std::atomic<bool> running_{false};
  bool blocked_ = false;
  std::atomic<int> locked_track_{0};  // 지금 lock on 한 추적 번호 (recycle/status → viz 강조)  // 마지막 추종 접근이 앞이 막혀 멈췄나 (그러면 Nav2 로 돌아간다)
  std::atomic<bool> stop_{false};
  srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>* handle_ = nullptr;  // 도는 goal (run 안에서만)
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::moveit::MoveGroupGoal, srf::msgs::moveit::MoveGroupFeedback,
                                        srf::msgs::moveit::MoveGroupResult>> arm_goal_;
  std::mutex arm_mutex_;

  // 미션 상태 (run 스레드만 쓴다; status 는 status_mutex_)
  std::string category_;
  std::string goal_id_;
  int placed_ = 0;
  std::vector<srf::msgs::Vector3> skipped_;  // 집지 못하고 넘긴 물체 자리 (odom)
  std::vector<srf::msgs::Vector3> bins_;     // 본 회수통 자리 (odom) — 안에 든 물체는 대상에서 뺀다
  std::vector<srf::msgs::Vector3> wrong_bins_;  // 태그가 다른 종류였던 회수통 (odom)
  std::mutex status_mutex_;
  std::string phase_, detail_, state_ = "idle";
};

}  // namespace srf_recycling_ws
