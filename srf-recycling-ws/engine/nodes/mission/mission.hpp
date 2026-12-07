#pragma once

#include <any>
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/net/rpc.hpp"
#include "srf/net/rpc_codec.hpp"
#include "srf/node.hpp"

// 분리수거 미션 노드 (documents/strategy-2v.md). 지금은 명령을 받기만 한다 — 동작은 2v 단계마다 채운다.
//   action  recycle (goal·feedback·result = String): viz 분리수거 탭의 명령 문장
//           "분리수거해" (모두) · "캔 분리수거해" · "종이 분리수거해" · "페트 분리수거해" · "처음위치로"
//   service recycle/stop (Trigger): 하던 미션 중지
//   topic   recycle/status (String JSON, 래치): {"state": idle|running|done|failed|stopped, "command", "detail"}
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

// 명령 문장 → "all" | "can" | "pet" | "paper" | "home". 모르는 문장이면 nullopt
std::optional<std::string> parse_command(const std::string& text);

class MissionNode final : public srf::Node {
 public:
  explicit MissionNode(srf::Context& context);

  MissionNode(const MissionNode&) = delete;
  MissionNode& operator=(const MissionNode&) = delete;

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  srf::msgs::String run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle);
  void publish_status(const std::string& state, const std::string& command, const std::string& detail);

  std::unique_ptr<Server> server_;
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_{false};
};

}  // namespace srf_recycling_ws
