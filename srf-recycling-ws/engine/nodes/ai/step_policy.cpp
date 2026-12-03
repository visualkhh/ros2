#include "step_policy.hpp"

#include <algorithm>
#include <set>
#include <sstream>
#include <vector>

#include "srf/util/strings.hpp"
#include "vocabulary.hpp"

namespace srf_recycling_ws::ai {

namespace {

// 두 후보 중 a 를 먼저 집어야 하나 (규칙은 steps 위 주석)
bool better_target(const srf::Json& a, const srf::Json& b) {
  const bool a_lidar = a["lidar"].as_bool(false), b_lidar = b["lidar"].as_bool(false);
  if (a_lidar != b_lidar) return a_lidar;
  if (a.contains("bin_distance") && b.contains("bin_distance")) {
    const double da = a["bin_distance"].as_double(), db = b["bin_distance"].as_double();
    if (std::abs(da - db) > 0.02) return da < db;  // 2 cm 안쪽은 같다고 보고 아래 기준으로
  }
  return a["bbox"].as_array()[3].as_double() > b["bbox"].as_array()[3].as_double();
}


constexpr std::size_t kPromptHistory = 4;
constexpr int kMaxTries = 3;  // 같은 step 이 연달아 이만큼 실패하면 task 실패

srf::Json make(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json one(srf::Json step) {
  srf::Json list = srf::Json::array();
  list.push(std::move(step));
  return list;
}

const srf::Json& last(const srf::Json& history) {
  static const srf::Json none;
  return history.as_array().empty() ? none : history.as_array().back();
}

// 끝에서부터 연달아 실패한 같은 이름 step 수
int trailing_failures(const srf::Json& history, const std::string& name) {
  int n = 0;
  const auto& list = history.as_array();
  for (auto it = list.rbegin(); it != list.rend(); ++it) {
    if ((*it)["step"]["step"].as_string() != name) continue;
    if ((*it)["ok"].as_bool()) break;
    ++n;
  }
  return n;
}

// 끝에서부터 연달아 나온 wait(reason=look_again) 수 (다른 step 이 끼면 멈춘다)
int trailing_looks(const srf::Json& history) {
  int n = 0;
  const auto& list = history.as_array();
  for (auto it = list.rbegin(); it != list.rend(); ++it) {
    if ((*it)["step"]["step"].as_string() != "wait" || (*it)["step"]["reason"].as_string() != "look_again") break;
    ++n;
  }
  return n;
}

int successes(const srf::Json& history, const std::string& name) {
  int n = 0;
  for (const auto& h : history.as_array()) n += h["step"]["step"].as_string() == name && h["ok"].as_bool();
  return n;
}

// 그 마커에 도착했나: 0.35 m 안이거나 (Nav2 도착 허용 오차는 그보다 크다) 방금 그리로 이동이 성공했다
bool arrived(const srf::Json& history, const srf::Json& observation, const std::string& marker) {
  if (observation["near"].as_string() == marker) return true;
  const srf::Json& previous = last(history);
  return previous["ok"].as_bool() && previous["step"]["step"].as_string() == "navigate" && previous["step"]["marker"].as_string() == marker;
}

srf::Json navigate(const std::string& marker) { return make({{"step", "navigate"}, {"marker", marker}}); }

srf::Json sort_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  const std::string target = task["target"].as_string("all");
  const bool here = task["where"].as_string("work_mat") == "here";
  const std::string near = observation["near"].as_string();
  const std::string held = holding_of(history, observation);

  if (trailing_failures(history, "navigate") >= 2) return one(make({{"step", "fail"}, {"reason", "navigate_failed"}}));
  // 쥐고 있으면 그 바구니로
  if (!held.empty()) {
    const std::string bin = "bin_" + held;
    if (trailing_failures(history, "place") >= kMaxTries) return one(make({{"step", "fail"}, {"reason", "place_failed"}}));
    srf::Json steps = srf::Json::array();
    if (!arrived(history, observation, bin + "_approach")) steps.push(navigate(bin + "_approach"));
    steps.push(make({{"step", "place"}, {"bin", bin}}));
    return steps;
  }
  if (here && successes(history, "place") >= 1) return one(make({{"step", "done"}, {"reason", "placed"}}));
  if (trailing_failures(history, "pick") >= kMaxTries) return one(make({{"step", "fail"}, {"reason", "pick_failed"}}));
  // 바구니가 꽉 차서 비우기를 누르러 갔다 → 매트로 돌아오기 전에 버튼부터
  if (last(history)["step"]["step"].as_string() == "navigate" && last(history)["step"]["marker"].as_string() == "call_panel_approach" &&
      last(history)["ok"].as_bool()) {
    return one(make({{"step", "press"}, {"button", "empty"}}));
  }
  if (!here && !arrived(history, observation, "work_mat_approach")) return one(navigate("work_mat_approach"));
  // 매트 앞: 대상 고르기.
  //   ① 라이다에 걸린 (lidar) 물체 먼저: 내비게이션이 피해 다니는 = 길을 막는 물체라, 그것부터 치우면 집은 채 막히는 일이 줄어든다.
  //      눕힌·낮은 물체는 라이다에 안 걸려 내비게이션이 그냥 지나가니 나중에.
  //   ② 같은 그룹에서는 그 종류 회수통에서 가까운 것 먼저 (bin_distance: 통 앞이 비어 있게). 회수통 위치를 모르면 화면 아래 (로봇에 가까운 것) 먼저.
  const srf::Json* best = nullptr;
  for (const auto& o : observation["objects"].as_array()) {
    const std::string category = o["category"].as_string();
    if (category != "can" && category != "pet" && category != "paper") continue;
    if (target != "all" && category != target) continue;
    if (o["bbox"].as_array().size() != 4) continue;
    if (best == nullptr || better_target(o, *best)) best = &o;
  }
  if (best == nullptr) {
    if (trailing_looks(history) < 2) return one(make({{"step", "wait"}, {"seconds", 0.5}, {"reason", "look_again"}}));
    // 미로에서는 물체가 흩어져 있어 시야 밖일 수 있다: 제자리에서 72° 씩 돌며 (다섯 번 = 한 바퀴) 찾아보고 나서야 "없다"
    if (observation["explore"].as_bool(false) && successes(history, "turn") < 5) return one(make({{"step", "turn"}, {"degrees", 72}}));
    // 매트 앞인데 안 보인다: 서 있는 자리·방향이 어긋났을 수 있다 → 접근 자세로 다시 가서 (방향도 맞춘다) 한 번 더 본다.
    // 이 task 에서 매트로 간 적이 없으면 (처음부터 근처에 있었다) 한 번 가 본다.
    bool went_to_mat = false;
    for (const auto& h : history.as_array()) {
      went_to_mat = went_to_mat || (h["step"]["step"].as_string() == "navigate" && h["step"]["marker"].as_string() == "work_mat_approach");
    }
    if (!went_to_mat && !here) return one(navigate("work_mat_approach"));
    return one(make({{"step", "done"}, {"reason", "absent"}}));
  }
  const std::string category = (*best)["category"].as_string();
  const std::string bin = "bin_" + category;
  const srf::Json bins = bins_of(history, observation);
  const srf::Json& fill = bins[bin];
  if (fill.contains("capacity") && fill["count"].as_int() >= fill["capacity"].as_int()) {
    if (task["when_bin_full"].as_string("stop") != "request_empty") return one(make({{"step", "fail"}, {"reason", "bin_full"}}));
    srf::Json steps = srf::Json::array();
    steps.push(navigate("call_panel_approach"));
    steps.push(make({{"step", "press"}, {"button", "empty"}}));
    return steps;
  }
  srf::Json steps = srf::Json::array();
  steps.push(make({{"step", "pick"}, {"category", category}, {"bbox", (*best)["bbox"]}}));
  steps.push(navigate(bin + "_approach"));
  steps.push(make({{"step", "place"}, {"bin", bin}}));
  return steps;
}

srf::Json press_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  const srf::Json& previous = last(history);
  if (previous["step"]["step"].as_string() == "press" && previous["ok"].as_bool()) return one(make({{"step", "done"}, {"reason", "pressed"}}));
  if (trailing_failures(history, "navigate") >= 2) return one(make({{"step", "fail"}, {"reason", "navigate_failed"}}));
  if (trailing_failures(history, "press") >= kMaxTries) return one(make({{"step", "fail"}, {"reason", "press_failed"}}));
  srf::Json steps = srf::Json::array();
  if (!arrived(history, observation, "call_panel_approach")) steps.push(navigate("call_panel_approach"));
  steps.push(make({{"step", "press"}, {"button", task["button"]}}));
  return steps;
}

}  // namespace

std::string holding_of(const srf::Json& history, const srf::Json& observation) {
  if (observation.contains("holding")) return observation["holding"].as_string();
  std::string held;
  for (const auto& h : history.as_array()) {
    if (!h["ok"].as_bool()) continue;
    const std::string name = h["step"]["step"].as_string();
    if (name == "pick") held = h["step"]["category"].as_string();
    if (name == "place") held.clear();
  }
  return held;
}

srf::Json bins_of(const srf::Json& history, const srf::Json& observation) {
  srf::Json out = srf::Json::object();
  for (const auto& [bin, info] : observation["bins"].as_object()) {
    std::int64_t count = 0;
    if (info.contains("count")) {
      count = info["count"].as_int();
    } else {
      for (const auto& h : history.as_array()) {
        if (!h["ok"].as_bool()) continue;
        const auto& s = h["step"];
        if (s["step"].as_string() == "press" && s["button"].as_string() == "empty") count = 0;
        if (s["step"].as_string() == "place" && s["bin"].as_string() == bin) ++count;
      }
    }
    out[bin] = make({{"count", count}, {"capacity", info["capacity"].as_int(5)}});
  }
  return out;
}

std::string step_prompt(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  std::ostringstream out;
  out << "Task: " << describe(task) << "\n";
  out << "Steps:";
  for (const auto& s : step_vocabulary().as_array()) {
    out << " " << s["name"].as_string() << "(";
    bool first = true;
    for (const auto& [arg, spec] : s["args"].as_object()) {
      (void)spec;
      out << (first ? "" : ",") << arg;
      first = false;
    }
    out << ")";
  }
  const std::string held = holding_of(history, observation);
  out << "\nRobot: near=" << (observation["near"].as_string().empty() ? "none" : observation["near"].as_string())
      << " holding=" << (held.empty() ? "none" : held) << "\n";
  out << "Bins:";
  const srf::Json bins = bins_of(history, observation);
  if (bins.as_object().empty()) out << " unknown";
  for (const auto& [bin, fill] : bins.as_object()) {
    out << " " << bin << " " << fill["count"].as_int() << "/" << fill["capacity"].as_int();
  }
  out << "\nHistory:";
  const auto& list = history.as_array();
  if (list.empty()) out << " none";
  const std::size_t from = list.size() > kPromptHistory ? list.size() - kPromptHistory : 0;
  for (std::size_t i = from; i < list.size(); ++i) {
    out << "\n- " << describe(list[i]["step"]) << ": " << (list[i]["ok"].as_bool() ? "ok" : "failed");
  }
  out << "\nWhat are the next steps? Reply in JSON.";
  return out.str();
}

std::optional<srf::Json> parse_steps(const std::string& answer, std::string& error) {
  std::string text = srf::strings::trim(answer);
  if (text.rfind("```", 0) == 0) {  // 코드 울타리
    const auto newline = text.find('\n');
    const auto fence = text.rfind("```");
    text = newline == std::string::npos || fence <= newline ? std::string{} : text.substr(newline + 1, fence - newline - 1);
  }
  const auto doc = srf::Json::parse(text);
  if (!doc) {
    error = "VLM 답이 JSON 이 아니다";
    return std::nullopt;
  }
  const srf::Json list = doc->is_array() ? *doc : (*doc)["steps"];
  if (!list.is_array() || list.as_array().empty()) {
    error = "VLM 답에 steps 가 없다";
    return std::nullopt;
  }
  for (const auto& s : list.as_array()) {
    if (auto problem = check_step(s)) {
      error = *problem;
      return std::nullopt;
    }
  }
  return list;
}

std::optional<std::string> inconsistent(const srf::Json& first, const srf::Json& history, const srf::Json& observation) {
  const std::string name = first["step"].as_string();
  const std::string held = holding_of(history, observation);
  if (!held.empty()) {
    if (name == "pick" || name == "wait") return "쥐고 있는데(" + held + ") " + name;
    if (name == "place") {
      const std::string bin = "bin_" + held;
      if (first["bin"].as_string() != bin) return "쥔 것(" + held + ")과 다른 바구니 " + first["bin"].as_string();
      if (!arrived(history, observation, bin + "_approach")) return "바구니 앞에 가지 않고 place";
    }
  } else if (name == "place") {
    return "쥔 것이 없는데 place";
  } else if (name == "navigate" && first["marker"].as_string().rfind("bin_", 0) == 0) {
    return "쥔 것이 없는데 바구니로 이동";  // 바구니 접근은 집은 뒤에만 한다
  }
  return std::nullopt;
}

srf::Json rule_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  const std::string name = task["task"].as_string();
  if (name == "sort") return sort_steps(task, history, observation);
  if (name == "press") return press_steps(task, history, observation);
  return one(make({{"step", "fail"}, {"reason", "unreachable"}}));
}

}  // namespace srf_recycling_ws::ai
