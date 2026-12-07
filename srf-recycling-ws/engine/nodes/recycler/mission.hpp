#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"

// 분리수거 미션 노드 (documents/strategy-2v.md). 지금은 명령을 받기만 한다 — 동작은 2v 단계마다 채운다.
//   action  recycle (goal·feedback·result = String): viz 분리수거 탭의 명령 문장
//           "분리수거해" (모두) · "캔 분리수거해" · "종이 분리수거해" · "페트 분리수거해" · "처음위치로"
//   service recycle/stop (Trigger): 하던 미션 중지
//   topic   recycle/status (String JSON, 래치): {"state": idle|running|done|failed|stopped, "command", "detail"}
namespace srf_recycling_ws {

// 명령 문장 → "all" | "can" | "pet" | "paper" | "home". 모르는 문장이면 nullopt
std::optional<std::string> parse_command(const std::string& text);

class Mission final : public srf::Node {
 public:
  explicit Mission(srf::Context& context);

  Mission(const Mission&) = delete;
  Mission& operator=(const Mission&) = delete;

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  srf::msgs::String run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle);
  void publish_status(const std::string& state, const std::string& command, const std::string& detail);

  std::unique_ptr<Server> server_;
  std::atomic<bool> running_{false};
  std::atomic<bool> stop_{false};
};

}  // namespace srf_recycling_ws
