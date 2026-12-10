#pragma once

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

// 셀 사이 이동 계획 (documents/strategy-2v.md): 지도 구역 kind=cell (네모 칸) · kind=gate (셀 테두리를 걸친 경유 구역).
//   게이트는 로봇이 들어갈 문이 아니라 "여기를 지나라" 는 표시다: 목표까지 어느 셀·게이트를 지날지 정하고 (Dijkstra)
//   게이트마다 상자의 두 끝 (들어오는 셀 쪽 → 나가는 셀 쪽) 을 웨이포인트로 찍어 bt_navigator navigate_through_poses 로 보낸다.
//   service (String JSON → String JSON):
//     목표 대신 "poses": [{"x","y","yaw"}...] 를 주면 그 자리들을 차례로 (탐색 경로). preview 는 start 가 없으면 첫 자리에서
//     nav_cell/plan  {"x","y","yaw"?}  → {"ok","cells":[이름...],"gates":[이름...],"waypoints":[{"x","y","yaw"}...]} | {"ok":false,"error"}
//     nav_cell/goto  {"x","y","yaw"?}  → plan 과 같고 + bt_navigator 에 보낸다 ("accepted")
//     nav_cell/preview {"start":{"x","y","yaw"?}, "goal":{"x","y","yaw"?}}
//                                      → plan 과 같고 + "path": [[x,y]...] Nav2 planner 가 낼 예상 경로 (로봇은 안 움직인다, 출발은 로봇이 아니라 start)
//     nav_cell/cancel {}               → 보낸 것 취소
namespace srf_recycling_ws {

struct CellPlan {
  std::vector<std::string> cells;  // 지나는 셀 (출발 셀 … 목표 셀)
  std::vector<std::string> gates;  // 지나는 게이트
  std::vector<srf::msgs::Pose2D> waypoints;  // 게이트마다 두 끝 (다음 점을 본다) + 목표
  std::vector<std::string> names;  // 웨이포인트마다: 게이트 이름 · 셀 이름 (탐색 경로) · "목표"
};

// 게이트 상자의 두 끝: from 셀 쪽 끝 → to 셀 쪽 끝
std::pair<srf::msgs::Point, srf::msgs::Point> gate_ends(const srf::msgs::MapZone& gate, const srf::msgs::MapZone& from,
                                                        const srf::msgs::MapZone& to);
// 출발 → 목표: 출발·목표가 든 셀을 찾고, 같은 셀을 공유하는 점끼리 (출발 · 게이트 가운데 · 목표) 이어 가장 짧은 길 (Dijkstra).
//   게이트가 셀에 닿는다 = 게이트 바닥 꼭짓점이나 가운데가 그 셀 안. 못 찾으면 nullopt + error
std::optional<CellPlan> plan_cells(const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& start, const srf::msgs::Pose2D& goal,
                                   std::string& error);
// 자리 목록 (탐색 경로 웨이포인트, 방향 포함) 을 차례로: 자리마다 plan_cells 를 이어 붙인다. 웨이포인트 이름은 1, 2, …
std::optional<CellPlan> plan_route(const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& start,
                                   const std::vector<srf::msgs::Pose2D>& goals, std::string& error);

// 플랜 웨이포인트 → bt_navigator navigate_through_poses 목표 (map 좌표)
srf::msgs::nav2::NavigateThroughPosesGoal through_poses_goal(const CellPlan& plan, const srf::msgs::Header& header);

class NavCellPlanner final : public srf::Node {
 public:
  explicit NavCellPlanner(srf::Context& context);

 private:
  using ThroughClient = srf::ActionClient<srf::msgs::nav2::NavigateThroughPosesGoal, srf::msgs::nav2::NavigateThroughPosesFeedback,
                                          srf::msgs::nav2::NavigateThroughPosesResult>;
  enum class Mode { Plan, Go, Preview };
  srf::msgs::String handle(const srf::msgs::String& request, Mode mode);
  using ComputeClient = srf::ActionClient<srf::msgs::nav2::ComputePathThroughPosesGoal, srf::msgs::nav2::ComputePathThroughPosesFeedback,
                                          srf::msgs::nav2::ComputePathThroughPosesResult>;
  std::unique_ptr<ComputeClient> compute_;

  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  // 예상 경로 (preview) 도 planner_server 가 plan (latched) 으로 내보낸다 → 지도에 "Nav2 마지막 경로" 로 남는다.
  //   preview 전 plan 을 기억했다가 끝나면 되돌린다 (없었으면 빈 경로)
  srf::Subscription<srf::msgs::Path> plan_subscription_;
  srf::msgs::Path real_plan_;
  bool previewing_ = false;
  std::unique_ptr<ThroughClient> through_;
  std::mutex mutex_;
  srf::msgs::MapMarkers markers_;
  std::shared_ptr<srf::ClientGoalHandle<srf::msgs::nav2::NavigateThroughPosesGoal, srf::msgs::nav2::NavigateThroughPosesFeedback,
                                        srf::msgs::nav2::NavigateThroughPosesResult>>
      goal_;
};

}  // namespace srf_recycling_ws
