#include "step_policy.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <set>
#include <sstream>
#include <vector>

#include "srf/util/strings.hpp"
#include "vocabulary.hpp"

namespace srf_recycling_ws::ai {

namespace {

// 두 후보 중 a 를 먼저 집어야 하나: 라이다에 걸린 (내비게이션이 피해 다니는 = 길을 막는) 물체 먼저, 그 안에서는 화면 아래 (로봇에 가까운) 것 먼저
bool better_target(const srf::Json& a, const srf::Json& b) {
  const bool a_lidar = a["lidar"].as_bool(false), b_lidar = b["lidar"].as_bool(false);
  if (a_lidar != b_lidar) return a_lidar;
  const double ab = a["bbox"].as_array()[3].as_double(), bb = b["bbox"].as_array()[3].as_double();
  if (ab != bb) return ab > bb;
  const auto& ax = a["base_xyz"].as_array();  // 같으면 (지도 기억은 bbox 가 없다) 가까운 것
  const auto& bx = b["base_xyz"].as_array();
  if (ax.size() != 3 || bx.size() != 3) return false;
  return std::hypot(ax[0].as_double(), ax[1].as_double()) < std::hypot(bx[0].as_double(), bx[1].as_double());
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

// 바닥에 흩어진 물체를 바로 줍는다: 보이는 것 중 하나를 골라 → 그쪽으로 돌고 → 팔 닿는 거리까지 다가가 → 집고 → 그 회수통으로
constexpr double kPickReach = 0.32;  // base_link 앞 이 안이면 집는다 (vla scripted grasp 의 IK 범위)
constexpr double kStandoff = 0.24;   // 다가갈 때 물체 앞 이만큼에서 멈춘다
constexpr double kAimDeg = 10.0;     // 물체가 이 각도 밖이면 먼저 돈다
constexpr std::array<double, 4> kSearchTurns{72.0, 72.0, -216.0, -72.0};  // 0 → +72 → +144 → -72 → -144
constexpr double kLookRange = 0.7;
constexpr double kWristVfovDeg = 42.0;  // 손목 RealSense color 세로 화각   // 이 안이면 팔을 내려 손목 카메라로 본다
constexpr double kViewHalfDeg = 31.0;  // base_xyz 가 없을 때 bbox 가로 위치로 방향을 어림한다 (Pi 카메라 hfov 62°)

int trailing_turns(const srf::Json& history) {
  int n = 0;
  const auto& list = history.as_array();
  for (auto it = list.rbegin(); it != list.rend(); ++it) {
    const std::string name = (*it)["step"]["step"].as_string();
    if (name == "wait") continue;
    if (name != "turn") break;
    ++n;
  }
  return n;
}

srf::Json sort_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  const std::string target = task["target"].as_string("all");
  const std::string held = holding_of(history, observation);

  if (trailing_failures(history, "navigate") >= 2) return one(make({{"step", "fail"}, {"reason", "navigate_failed"}}));
  if (trailing_failures(history, "drive") >= 2) return one(make({{"step", "fail"}, {"reason", "unreachable"}}));
  // 쥐고 있으면 그 바구니로
  if (!held.empty()) {
    const std::string bin = "bin_" + held;
    if (trailing_failures(history, "place") >= kMaxTries) return one(make({{"step", "fail"}, {"reason", "place_failed"}}));
    srf::Json steps = srf::Json::array();
    if (!arrived(history, observation, bin + "_approach")) steps.push(navigate(bin + "_approach"));
    steps.push(make({{"step", "place"}, {"bin", bin}}));
    return steps;
  }
  if (trailing_failures(history, "pick") >= kMaxTries) return one(make({{"step", "fail"}, {"reason", "pick_failed"}}));
  // 바구니가 꽉 차서 비우기를 누르러 갔다 → 버튼부터
  if (last(history)["step"]["step"].as_string() == "navigate" && last(history)["step"]["marker"].as_string() == "call_panel_approach" &&
      last(history)["ok"].as_bool()) {
    return one(make({{"step", "press"}, {"button", "empty"}}));
  }
  // 대상 고르기: ① 라이다에 걸린 (길을 막는) 물체 먼저 ② 화면 아래 (가까운) 것 먼저 ③ 이미 회수통 안 (in_bin) 은 빼고
  const srf::Json* best = nullptr;
  for (const auto& o : observation["objects"].as_array()) {
    const std::string category = o["category"].as_string();
    if (category != "can" && category != "pet" && category != "paper") continue;
    if (target != "all" && category != target) continue;
    if (o["bbox"].as_array().size() != 4) continue;
    if (o["in_bin"].as_bool(false)) continue;
    if (best == nullptr || better_target(o, *best)) best = &o;
  }
  if (best == nullptr) {
    if (trailing_looks(history) < 3) return one(make({{"step", "wait"}, {"seconds", 0.5}, {"reason", "look_again"}}));  // 검출이 프레임마다 들쭉날쭉
    // 시야 밖일 수 있다: 제자리에서 돌며 다섯 방향 (0 → +72 → +144 → -72 → -144) 을 보고 나서야 "없다".
    // 한쪽으로만 돌면 유선 전원 선이 꼬인다: 좌우로 번갈아 (한쪽 최대 144°)
    const int turns = trailing_turns(history);
    if (observation["explore"].as_bool(false) && turns < static_cast<int>(kSearchTurns.size())) {
      return one(make({{"step", "turn"}, {"degrees", kSearchTurns[static_cast<std::size_t>(turns)]}}));
    }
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
  // 멀면 다가간다 (돌기 → 앞으로). 다가간 뒤에는 새 관측으로 다시 고른다
  constexpr double kPi = 3.14159265358979323846;
  const auto& xyz = (*best)["base_xyz"].as_array();
  const auto& box = (*best)["bbox"].as_array();
  double bearing = 0.0, distance = -1.0;  // distance < 0: 모른다
  if (xyz.size() == 3) {
    bearing = std::atan2(xyz[1].as_double(), xyz[0].as_double()) * 180.0 / kPi;
    distance = std::hypot(xyz[0].as_double(), xyz[1].as_double());
  } else {
    bearing = (0.5 - (box[0].as_double() + box[2].as_double()) / 2000.0) * 2.0 * kViewHalfDeg;
  }
  if (std::abs(bearing) > kAimDeg) return one(make({{"step", "turn"}, {"degrees", std::round(bearing)}}));
  // 낮은 Pi 카메라로만 보이는데 가까워졌다: 팔을 내려 손목 RealSense 로 바닥을 본다 (가까이 붙으면 Pi 화면 아래로 빠지고, 깊이로 정확히 집는다)
  bool looked = false;
  for (const auto& h : history.as_array()) looked = looked || (h["step"]["step"].as_string() == "look" && h["ok"].as_bool());
  const std::string seen_by = (*best)["camera"].as_string();  // "": Pi 영상, "map": 기억 (지금 영상엔 없다), 그 밖: 손목 카메라
  if (seen_by.empty() || seen_by == "map") {
    if (distance > (seen_by == "map" ? 0.0 : kPickReach) && distance < kLookRange && !looked) return one(make({{"step", "look"}, {"pose", "floor"}}));
  }
  // 기억만 있고 팔 닿는 데까지 왔는데 영상엔 안 보인다: 집지 않고 다시 본다 (기억 위치는 수 cm~20 cm 어긋난다)
  if (seen_by == "map" && distance <= kPickReach) {
    if (trailing_looks(history) < 3) return one(make({{"step", "wait"}, {"seconds", 0.5}, {"reason", "look_again"}}));
    return one(make({{"step", "done"}, {"reason", "absent"}}));
  }
  // 손목 카메라로 잡은 물체: 다가가는 동안 화면 가운데에 두게 손목(joint4)을 숙인다/든다 (화면 아래 = 더 숙인다). 놓치지 않고 계속 본다
  if (!seen_by.empty() && seen_by != "map" && distance > kPickReach) {
    const double v = (box[1].as_double() + box[3].as_double()) / 2000.0;  // 0 위 ~ 1 아래
    if (std::abs(v - 0.5) > 0.2) return one(make({{"step", "look"}, {"pose", "tilt"}, {"degrees", std::round((v - 0.5) * kWristVfovDeg)}}));
  }
  if (distance < 0.0 || distance > kPickReach) {
    const double meters = distance < 0.0 ? 0.3 : std::clamp(distance - kStandoff, 0.05, 1.0);
    return one(make({{"step", "drive"}, {"meters", std::round(meters * 100.0) / 100.0}}));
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
    if (s["name"].as_string() == "drive" || s["name"].as_string() == "look") continue;  // 규칙 정책 전용 (옛 VLM 은 모른다)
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
  if (name == "navigate" && first["marker"].as_string().rfind("work_mat", 0) == 0) return "매트는 없다 (바닥에서 바로 줍는다)";  // 옛 모델 (v12 이하) 이 배운 길
  return std::nullopt;
}

srf::Json rule_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation) {
  const std::string name = task["task"].as_string();
  if (name == "sort") return sort_steps(task, history, observation);
  if (name == "press") return press_steps(task, history, observation);
  return one(make({{"step", "fail"}, {"reason", "unreachable"}}));
}

}  // namespace srf_recycling_ws::ai
