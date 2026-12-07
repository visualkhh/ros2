#pragma once

#include <any>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <vector>

#include "nodes/nav/nav_cell_planner.hpp"
#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/net/rpc.hpp"
#include "srf/net/rpc_codec.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

// 분리수거 미션 노드 (documents/strategy-2v.md). 단계마다 채운다 — 지금은 1단계:
//   분리수거해: 탐색 경로 (구역 search_route) 1번 셀까지 셀 이동 (검출 끔) → 검출 켜고 나머지 셀을 돈다
//               → 대상 (캔·페트·종이) 이 보이면 이동을 멈추고 끝 (집기는 다음 단계)
//   중지하고 처음위치로: 하던 것을 멈추고 robot_home 으로 셀 이동
//   action  recycle (goal·feedback·result = String): viz 분리수거 탭의 명령 문장 "분리수거해" · "중지하고 처음위치로"
//   service recycle/stop (Trigger): 하던 미션 중지 (그 자리에 선다)
//   topic   recycle/status (String JSON, 래치): {"state": idle|running|done|failed|stopped, "command", "detail"}
//   부르는 것: object_detector/set_watch (SetBool) · object_detector/seen (구독) · bt_navigator navigate_through_poses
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

// 명령 문장 → "recycle" | "home" (중지하고 처음위치로). 모르는 문장이면 nullopt
std::optional<std::string> parse_command(const std::string& text);
// 탐색 경로: 구역 search_route 의 properties.cells ("cell_1,cell_2,…"). 없으면 빈 목록
std::vector<std::string> search_route(const srf::msgs::MapMarkers& markers);
// object_detector/seen 한 장에서 찾는 종류 (wanted) 중 보인 것 — 가장 큰 상자. 없으면 nullopt
std::optional<std::string> seen_wanted(const srf::Json& seen, const std::set<std::string>& wanted);

class MissionNode final : public srf::Node {
 public:
  explicit MissionNode(srf::Context& context);

  MissionNode(const MissionNode&) = delete;
  MissionNode& operator=(const MissionNode&) = delete;

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  using Handle = srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>;
  using ThroughClient = srf::ActionClient<srf::msgs::nav2::NavigateThroughPosesGoal, srf::msgs::nav2::NavigateThroughPosesFeedback,
                                          srf::msgs::nav2::NavigateThroughPosesResult>;
  enum class Drive { Arrived, Found, Stopped, Failed };

  srf::msgs::String run(Handle& handle);
  // 셀 이동: 지금 자리 → 셀 목록 (cells) 또는 자리 (goal). look 이면 가는 동안 wanted 가 보이면 멈춘다 (Found, found_ 에 종류)
  Drive drive(Handle& handle, int generation, const std::vector<std::string>& cells, const std::optional<srf::msgs::Pose2D>& goal,
              bool look, std::string& error);
  bool alive(Handle& handle, int generation) const { return generation_.load() == generation && !handle.is_cancel_requested(); }
  void set_watch(bool on);
  void publish_status(const std::string& state, const std::string& command, const std::string& detail);

  std::unique_ptr<Server> server_;
  std::unique_ptr<ThroughClient> through_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::String> seen_subscription_;
  std::mutex mutex_;
  srf::msgs::MapMarkers markers_;
  std::set<std::string> wanted_;           // 아직 안 넣은 종류 (찾는 것)
  std::optional<std::string> found_;       // 보인 것 (두 장 잇달아 보여야)
  std::string candidate_;                  // 바로 전 장에 보인 종류
  std::atomic<int> generation_{0};         // 새 명령·중지마다 +1 → 하던 run 은 멈춘다
  std::atomic<int> active_{0};             // 돌고 있는 run 수
};

}  // namespace srf_recycling_ws
