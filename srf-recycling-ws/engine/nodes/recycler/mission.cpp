#include "mission.hpp"

#include <algorithm>
#include <cctype>

#include "recycle_codec.hpp"
#include "srf/qos.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

std::optional<std::string> parse_command(const std::string& text) {
  std::string t = text;
  std::transform(t.begin(), t.end(), t.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  const auto has = [&](const char* word) { return t.find(word) != std::string::npos; };
  if ((has("처음") && (has("위치") || has("자리"))) || has("원위치") || has("복귀") || has("home")) return "home";
  // 종류 낱말 → 종류. 한 문장에 두 종류가 나오면 모른다
  std::optional<std::string> found;
  const auto check = [&](const char* category, std::initializer_list<const char*> words) {
    if (std::any_of(words.begin(), words.end(), has)) found = found ? std::string("?") : std::string(category);
  };
  check("can", {"캔", "can", "깡통"});
  check("pet", {"페트", "pet", "플라스틱"});
  check("paper", {"종이", "paper", "우유팩"});
  if (found) return *found == "?" ? std::nullopt : found;
  if (has("분리수거") || has("모두") || has("전부") || has("all")) return "all";
  return std::nullopt;
}

Mission::Mission(srf::Context& context) : Node(context, "mission") {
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
  logger().info("Mission: ready (action=recycle, service=recycle/stop, topic=recycle/status)");
}

srf::msgs::String Mission::run(srf::ServerGoalHandle<srf::msgs::String, srf::msgs::String>& handle) {
  const std::string text = handle.goal().data;
  const auto command = parse_command(text);
  srf::Json result = srf::Json::object();
  result["command"] = command.value_or("");
  if (!command) {
    const std::string detail = "모르는 명령: \"" + text + "\" (모두 · 캔 · 종이 · 페트 · 처음위치로)";
    publish_status("failed", "", detail);
    result["ok"] = false;
    result["error"] = detail;
    return srf::msgs::String{result.dump()};
  }
  running_.store(true);
  stop_.store(false);
  logger().info("Mission: 명령 %s (\"%s\")", command->c_str(), text.c_str());
  // shortcut: 아직 명령을 받기만 한다 — 이동·탐색·집기는 strategy-2v 단계마다 여기에 채운다
  const std::string detail = "받음: " + *command + " (동작은 아직 없다)";
  publish_status("done", *command, detail);
  running_.store(false);
  result["ok"] = true;
  result["detail"] = detail;
  return srf::msgs::String{result.dump()};
}

void Mission::publish_status(const std::string& state, const std::string& command, const std::string& detail) {
  srf::Json out = srf::Json::object();
  out["state"] = state;
  out["command"] = command;
  out["detail"] = detail;
  publish<srf::msgs::String>("recycle/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

}  // namespace srf_recycling_ws
