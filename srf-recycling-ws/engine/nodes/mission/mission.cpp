#include "mission.hpp"

#include <algorithm>
#include <cctype>

#include "srf/qos.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  // "중지하고 처음위치로" · "처음위치로" · "원위치" · "복귀" → 하던 것을 멈추고 출발 자리로
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류는 나누지 않는다: 보이는 것을 다 집어 종류대로 회수통에 넣는다
  if (has("분리수거") || has("recycle")) return "recycle";
  return std::nullopt;
}

MissionNode::MissionNode(srf::Context& context) : Node(context, "mission") {
  register_recycle_action_codec();
  publish_status("idle", "", "");
  server_ = std::make_unique<Server>(
      context, "recycle", [this](srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) { return run(handle); },
      [this](const srf::msgs::String& goal) {
        // 한 번에 하나. 단 "처음위치로" 는 하던 미션을 멈추게 하고 받는다
        if (parse_command(goal.data) == "home") {
          stop_.store(true);
          return true;
        }
        return !running_.load();
      });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("recycle/stop", [this](const srf::msgs::TriggerRequest&) {
    if (!running_.load()) return srf::msgs::TriggerResponse{false, "하던 미션이 없다"};
    stop_.store(true);
    return srf::msgs::TriggerResponse{true, "중지"};
  });
  logger().info("MissionNode: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

srf::msgs::String MissionNode::run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) {
  const std::string text = handle.goal().data;
  const auto command = parse_command(text);
  srf::Json result = srf::Json::object();
  result["command"] = command.value_or("");
  if (!command) {
    const std::string detail = "모르는 명령: \"" + text + "\" (분리수거해 · 중지하고 처음위치로, 중지는 recycle/stop)";
    publish_status("failed", "", detail);
    result["ok"] = false;
    result["error"] = detail;
    return srf::msgs::String{result.dump()};
  }
  running_.store(true);
  stop_.store(false);
  logger().info("MissionNode: 명령 %s (\"%s\")", command->c_str(), text.c_str());
  // shortcut: 아직 명령을 받기만 한다 — 이동·탐색·집기는 strategy-2v 단계마다 여기에 채운다
  const std::string detail = "받음: " + *command + " (동작은 아직 없다)";
  publish_status("done", *command, detail);
  running_.store(false);
  result["ok"] = true;
  result["detail"] = detail;
  return srf::msgs::String{result.dump()};
}

void MissionNode::publish_status(const std::string& state, const std::string& command, const std::string& detail) {
  srf::Json out = srf::Json::object();
  out["state"] = state;
  out["command"] = command;
  out["detail"] = detail;
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

}  // namespace srf_recycling_ws
