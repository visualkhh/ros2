#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include "srf/action.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/util/json.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf_recycling_ws {

// 지도/코스트맵 기반 behavior. 둘 다 action (goal String "{}" → feedback String JSON → result String JSON {"ok",...}):
//   nav/hide     : 현재 위치에서 벽에 가려진 free cell을 골라 nav2로 이동
//   nav/approach : 전방 라이다를 보며 벽/물체 앞 0.28m까지 접근
//   취소하면 바로 멈추고 cancelled 로 끝난다. 한 번에 하나 (다른 것이 돌고 있으면 바로 실패).
// service: nav/stop (Trigger)   topic: nav/status (String JSON, 화면용 — feedback 과 같은 내용)
class NavBehaviorNode final : public srf::Node {
 public:
  NavBehaviorNode(srf::Context& context, std::string costmap_topic,
                  std::string scan_topic);
  ~NavBehaviorNode() override;

  NavBehaviorNode(const NavBehaviorNode&) = delete;
  NavBehaviorNode& operator=(const NavBehaviorNode&) = delete;

  void emergency_stop();

 private:
  using NavClient = srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal,
                                        srf::msgs::nav2::NavigateToPoseFeedback,
                                        srf::msgs::nav2::NavigateToPoseResult>;
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using Handle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;

  srf::msgs::String execute(const std::string& action, Handle& handle);
  bool stopping(Handle& handle) const { return cancel_.load() || handle.is_cancel_requested(); }
  bool run_hide(Handle& handle, std::string& error);
  bool run_approach(Handle& handle, std::string& error);
  bool hide_goal(double& x, double& y, std::string& error) const;
  bool line_of_sight_blocked(const srf::msgs::OccupancyGrid& grid,
                             double x0, double y0, double x1, double y1) const;
  void publish_status(Handle& handle, const std::string& stage, srf::Json extra = srf::Json::object());

  std::string costmap_topic_;
  std::string scan_topic_;
  std::unique_ptr<NavClient> nav_;
  std::mutex nav_mutex_;
  std::string nav_goal_id_;

  std::unique_ptr<Server> hide_server_;
  std::unique_ptr<Server> approach_server_;
  std::atomic<bool> busy_{false};
  std::atomic<bool> cancel_{false};
  std::string last_stage_;  // publish_status 솎기 (한 번에 goal 하나라 잠금 없이)
  double last_status_ = 0.0;

  mutable std::mutex grid_mutex_;
  srf::msgs::OccupancyGrid grid_;
  bool grid_seen_ = false;

  mutable std::mutex scan_mutex_;
  srf::msgs::LaserScan scan_;
  bool scan_seen_ = false;

  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;

  srf::Subscription<srf::msgs::OccupancyGrid> grid_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
};

}  // namespace srf_recycling_ws
