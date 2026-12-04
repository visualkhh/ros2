#include "vocabulary.hpp"

#include <initializer_list>
#include <utility>
#include <vector>

namespace srf_recycling_ws::ai {

namespace {

using Fields = std::initializer_list<std::pair<const char*, srf::Json>>;

srf::Json fields(Fields items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json arg(const char* type, const char* description, std::vector<const char*> choices = {}, bool required = false) {
  srf::Json out = fields({{"type", type}, {"description", description}});
  for (const auto* c : choices) out["enum"].push(c);
  if (required) out["required"] = true;
  return out;
}

// examples: (사람 말 → task 목록 JSON). 작은 모델은 설명보다 예시를 따라 한다.
srf::Json task(const char* name, const char* kind, const char* description, srf::Json args,
               std::vector<std::pair<const char*, const char*>> examples) {
  srf::Json out = fields({{"name", name}, {"kind", kind}, {"description", description}, {"args", std::move(args)}});
  out["examples"] = srf::Json::array();
  for (const auto& [say, tasks] : examples) {
    out["examples"].push(fields({{"say", say}, {"tasks", srf::Json::parse(tasks).value_or(srf::Json::array())}}));
  }
  return out;
}

srf::Json step(const char* name, const char* description, srf::Json args) {
  return fields({{"name", name}, {"description", description}, {"args", std::move(args)}});
}

const char* kWhen =
    "when to run: crontab 'min hour day month weekday' (weekday 0=Sun), @daily, @hourly, "
    "'@at YYYY-MM-DD HH:MM' (once), or '@in 10m' / '@in 2h' (once, from now)";

srf::Json build_tasks() {
  srf::Json list = srf::Json::array();
  // ---- vision: VLM 이 장면을 보고 step 을 만든다 ----
  list.push(task("sort", "vision",
                 "recycling: find recyclables lying on the floor, drive to each, pick it and put it into its bin; "
                 "repeat until none is left (looks around before giving up). when_bin_full: what to do "
                 "if the bin for an item is full (request_empty = press the empty button to call a worker, then "
                 "continue; stop = stop and tell)",
                 fields({{"target", arg("string", "", {"can", "pet", "paper", "all"}, true)},
                         {"when_bin_full", arg("string", "default stop", {"stop", "request_empty"})}}),
                 {{"캔 분리수거해", R"([{"task":"sort","target":"can"}])"},
                  {"페트병 정리해", R"([{"task":"sort","target":"pet"}])"},
                  {"전부 분리수거해", R"([{"task":"sort","target":"all"}])"},
                  {"분리수거해", R"([{"task":"sort","target":"all"}])"},  // 종류를 말하지 않으면 전부
                  {"앞에 있는 캔을 주워 분리수거해", R"([{"task":"sort","target":"can"}])"},
                  {"분리수거하다가 통이 꽉 차면 치워 달라고 요청해",
                   R"([{"task":"sort","target":"all","when_bin_full":"request_empty"}])"}}));
  list.push(task("press", "vision",
                 "go to the call panel and press a call button with the gripper. supply = ask a worker to bring more "
                 "items (refill), empty = ask a worker to empty the bins",
                 fields({{"button", arg("string", "", {"supply", "empty"}, true)}}),
                 {{"작업 리필 요청해", R"([{"task":"press","button":"supply"}])"},
                  {"바구니 비워 달라고 요청해", R"([{"task":"press","button":"empty"}])"},
                  {"분리수거하고 다 끝나면 리필 요청해", R"([{"task":"sort","target":"all"},{"task":"press","button":"supply"}])"}}));
  // ---- direct: coordinator 가 바로 실행한다 ----
  list.push(task("stop", "direct",
                 "stop moving right now (wheels, arm, VLA, navigation). The previous job is already cancelled when "
                 "this command arrives",
                 srf::Json::object(), {{"멈춰", R"([{"task":"stop"}])"}, {"그만해", R"([{"task":"stop"}])"}}));
  list.push(task("reply", "direct",
                 "only answer in words (questions about what the camera sees, greetings, things no task can do). "
                 "text = the answer in the user's language",
                 fields({{"text", arg("string", "the answer", {}, true)}}),
                 {{"안녕", R"([{"task":"reply","text":"안녕하세요! 무엇을 도와드릴까요?"}])"},
                  {"오늘 날씨 어때?", R"([{"task":"reply","text":"날씨는 알 수 없어요."}])"}}));
  list.push(task("go_to", "direct", "navigate to a known place (a name from the known places list)",
                 fields({{"place", arg("string", "a map marker name from the known places", {}, true)}}),
                 {{"캔 회수통으로 가", R"([{"task":"go_to","place":"bin_can"}])"},
                  {"캔 다 넣고 충전소로 가", R"([{"task":"sort","target":"can"},{"task":"go_to","place":"충전소"}])"}}));
  list.push(task("remember_place", "direct",
                 "remember the robot's current position as a NEW named place. role start = the initial position of "
                 "this map (the robot assumes it starts there when the map is loaded)",
                 fields({{"name", arg("string", "the new place name in the user's words (empty = automatic)")},
                         {"role", arg("string", "default place", {"place", "start"})}}),
                 {{"여기를 충전소로 기억해", R"([{"task":"remember_place","name":"충전소"}])"},
                  {"지금 위치를 초기 위치로 기억해", R"([{"task":"remember_place","name":"","role":"start"}])"}}));
  list.push(task("save_map", "direct", "save the current map and its markers",
                 fields({{"name", arg("string", "map name the user said; empty = automatic name")}}),
                 {{"지금까지 한 거 저장해", R"([{"task":"save_map","name":""}])"}}));
  list.push(task("explore", "direct",
                 "drive around, build a new map with SLAM and record what the camera sees as map markers",
                 srf::Json::object(), {{"주변을 둘러보며 환경을 조사해", R"([{"task":"explore"}])"}}));
  list.push(task("drive", "direct", "move or turn the base. left/right turns in place by degrees (default 90)",
                 fields({{"direction", arg("string", "", {"forward", "backward", "left", "right"}, true)},
                         {"meters", arg("number", "distance in METERS for forward/backward (50cm = 0.5)")},
                         {"degrees", arg("number", "angle for left/right")}}),
                 {{"앞으로 1m 가", R"([{"task":"drive","direction":"forward","meters":1}])"},
                  {"왼쪽으로 90도 돌아", R"([{"task":"drive","direction":"left","degrees":90}])"}}));
  list.push(task("arm_preset", "direct", "move the arm to a preset pose",
                 fields({{"preset", arg("string", "", {"home", "stow"}, true)}}),
                 {{"팔 접어", R"([{"task":"arm_preset","preset":"stow"}])"}}));
  list.push(task("buzzer", "direct", "play a sound or melody on the buzzer (singing = melody)",
                 fields({{"melody", arg("string", "", {"beep", "success", "alarm", "mario_death"}, true)}}),
                 {{"노래 불러줘", R"([{"task":"buzzer","melody":"success"}])"}}));
  list.push(task("dance", "direct", "body motion for fun (moves the base and arm)",
                 fields({{"style", arg("string", "", {"dance", "spin", "wiggle", "bow", "celebrate", "show", "wave"}, true)}}),
                 {{"춤춰", R"([{"task":"dance","style":"dance"}])"}, {"인사해", R"([{"task":"dance","style":"bow"}])"}}));
  list.push(task("hide", "direct", "move somewhere not visible from here (behind cover)", srf::Json::object(),
                 {{"숨어", R"([{"task":"hide"}])"}}));
  list.push(task("approach", "direct", "drive forward close to the wall/object ahead", srf::Json::object(),
                 {{"앞에 붙어", R"([{"task":"approach"}])"}}));
  list.push(task("schedule_add", "direct",
                 "register a repeating or one-time job. command = the sentence to run then (natural words, not JSON)",
                 fields({{"name", arg("string", "short unique id, english snake_case", {}, true)},
                         {"when", arg("string", kWhen, {}, true)},
                         {"command", arg("string", "the command to run at that time, in the user's words", {}, true)}}),
                 {{"매일 아침 9시에 분리수거해",
                   R"([{"task":"schedule_add","name":"daily_sort","when":"0 9 * * *","command":"전부 분리수거해"}])"},
                  {"10분 뒤에 충전소로 가", R"([{"task":"schedule_add","name":"dock_10m","when":"@in 10m","command":"충전소로 가"}])"}}));
  list.push(task("schedule_update", "direct", "change a registered schedule (when, command, or turn it on/off)",
                 fields({{"name", arg("string", "a name from the Schedules list", {}, true)},
                         {"when", arg("string", kWhen)},
                         {"command", arg("string", "new command sentence")},
                         {"enabled", arg("boolean", "false = pause, true = resume")}}),
                 {{"아침 분리수거 스케줄 잠깐 꺼", R"([{"task":"schedule_update","name":"daily_sort","enabled":false}])"}}));
  list.push(task("schedule_remove", "direct", "delete a registered schedule",
                 fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                 {{"아침 분리수거 스케줄 지워", R"([{"task":"schedule_remove","name":"daily_sort"}])"}}));
  list.push(task("schedule_list", "direct", "tell the registered schedules", srf::Json::object(),
                 {{"스케줄 뭐 있어?", R"([{"task":"schedule_list"}])"}}));
  list.push(task("schedule_history", "direct", "tell past runs of schedules",
                 fields({{"name", arg("string", "a name from the Schedules list; empty = all")}}),
                 {{"아침 분리수거 잘 됐어?", R"([{"task":"schedule_history","name":"daily_sort"}])"}}));
  list.push(task("schedule_run", "direct", "run a registered schedule now",
                 fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                 {{"daily_sort 지금 돌려", R"([{"task":"schedule_run","name":"daily_sort"}])"}}));
  list.push(task("schedule_cancel", "direct", "stop a running scheduled job",
                 fields({{"name", arg("string", "a name from the Schedules list", {}, true)}}),
                 {{"돌고 있는 스케줄 취소해", R"([{"task":"schedule_cancel","name":"daily_sort"}])"}}));
  return list;
}

srf::Json build_steps() {
  srf::Json list = srf::Json::array();
  list.push(step("navigate", "drive to a map marker with Nav2 (use the _approach markers in front of bins, panels)",
                 fields({{"marker", arg("string", "map marker name", {}, true)}})));
  list.push(step("pick", "grasp one object seen in the image",
                 fields({{"category", arg("string", "", {"can", "pet", "paper"}, true)},
                         {"bbox", arg("array", "[x0,y0,x1,y1] in 0-1000 image coordinates", {}, true)}})));
  list.push(step("place", "put the held object into a bin",
                 fields({{"bin", arg("string", "", {"bin_can", "bin_pet", "bin_paper"}, true)}})));
  list.push(step("press", "press a call button on the call panel",
                 fields({{"button", arg("string", "", {"supply", "empty"}, true)}})));
  list.push(step("turn", "turn the base in place to look elsewhere (positive = left)",
                 fields({{"degrees", arg("number", "-180 to 180", {}, true)}})));
  // 규칙 정책이 바닥 물체에 다가갈 때 쓴다. VLM 프롬프트에는 넣지 않는다 (step_prompt: 학습 데이터와 글자가 같아야 한다)
  list.push(step("drive", "drive straight toward the object to pick (negative = back)",
                 fields({{"meters", arg("number", "-1 to 1", {}, true)}})));
  list.push(step("look", "aim the wrist camera: floor = lower the arm to look at the floor in front, tilt = tilt the wrist by degrees (+ = down)",
                 fields({{"pose", arg("string", "", {"floor", "tilt"}, true)}, {"degrees", arg("number", "-30 to 30")}})));  list.push(step("wait", "wait and look again (a person is in the way, the view is unclear)",
                 fields({{"seconds", arg("number", "0.5 to 10", {}, true)}, {"reason", arg("string", "")}})));
  list.push(step("done", "the task is finished", fields({{"reason", arg("string", "")}})));
  list.push(step("fail", "the task cannot go on; a person must help",
                 fields({{"reason", arg("string", "", {"absent", "ambiguous", "bin_full", "unreachable", "pick_failed",
                                                          "place_failed", "press_failed", "navigate_failed", "no_depth"},
                                        true)}})));
  return list;
}

const srf::Json* find_in(const srf::Json& list, const std::string& name) {
  for (const auto& item : list.as_array()) {
    if (item["name"].as_string() == name) return &item;
  }
  return nullptr;
}

std::optional<std::string> check_args(const srf::Json& item, const srf::Json& spec, const std::string& key) {
  if (!item.is_object()) return std::string("JSON 객체가 아니다");
  const std::string name = item[key].as_string();
  for (const auto& [arg_name, arg_spec] : spec["args"].as_object()) {
    const srf::Json& value = item[arg_name];
    const bool missing = value.is_null() || (value.is_string() && value.as_string().empty());
    if (missing) {
      if (arg_spec["required"].as_bool()) return name + " 에 " + arg_name + " 가 없다";
      continue;
    }
    const std::string type = arg_spec["type"].as_string("string");
    const bool type_ok = (type == "string" && value.is_string()) || (type == "number" && value.is_number()) ||
                         (type == "boolean" && value.is_bool()) || (type == "array" && value.is_array());
    if (!type_ok) return name + " 의 " + arg_name + " 는 " + type + " 이어야 한다";
    if (arg_spec.contains("enum")) {
      bool listed = false;
      for (const auto& choice : arg_spec["enum"].as_array()) listed = listed || choice.as_string() == value.as_string();
      if (!listed) return name + " 의 " + arg_name + " 값이 목록에 없다: " + value.as_string();
    }
  }
  return std::nullopt;
}

}  // namespace

const srf::Json& task_vocabulary() {
  static const srf::Json list = build_tasks();
  return list;
}

const srf::Json& step_vocabulary() {
  static const srf::Json list = build_steps();
  return list;
}

const srf::Json* find_task(const std::string& name) { return find_in(task_vocabulary(), name); }
const srf::Json* find_step(const std::string& name) { return find_in(step_vocabulary(), name); }

std::optional<std::string> check_task(const srf::Json& item) {
  const std::string name = item["task"].as_string();
  const srf::Json* spec = find_task(name);
  if (spec == nullptr) return "할 수 있는 task 가 아니다: " + (name.empty() ? item.dump() : name);
  return check_args(item, *spec, "task");
}

std::optional<std::string> check_step(const srf::Json& item) {
  const std::string name = item["step"].as_string();
  const srf::Json* spec = find_step(name);
  if (spec == nullptr) return "할 수 있는 step 이 아니다: " + (name.empty() ? item.dump() : name);
  if (auto error = check_args(item, *spec, "step")) return error;
  if (name == "pick") {
    const auto& box = item["bbox"].as_array();
    if (box.size() != 4 || !(box[2].as_double() > box[0].as_double()) || !(box[3].as_double() > box[1].as_double())) {
      return std::string("pick 의 bbox 는 [x0,y0,x1,y1] (x1>x0, y1>y0)");
    }
  }
  return std::nullopt;
}

std::set<std::string> resources(const srf::Json& task) {
  const std::string name = task["task"].as_string();
  if (name == "reply" || name.rfind("schedule_", 0) == 0) return {};
  if (name == "buzzer") return {"speaker"};
  if (name == "arm_preset") return {"arm"};
  if (name == "save_map") return {"map"};
  if (name == "remember_place") return {"base", "map"};  // 지금 자리를 기억한다 → 바퀴가 움직이면 안 된다
  if (name == "explore") return {"base", "arm", "map"};
  if (name == "sort" || name == "press" || name == "go_to" || name == "drive" || name == "dance" || name == "hide" ||
      name == "approach") {
    return {"base", "arm"};
  }
  return {"base", "arm", "speaker", "map"};  // stop · 모르는 이름
}

bool conflicts(const std::set<std::string>& a, const std::set<std::string>& b) {
  for (const auto& r : a) {
    if (b.count(r) != 0) return true;
  }
  return false;
}

std::string describe(const srf::Json& item) {
  std::string out = item.contains("task") ? item["task"].as_string() : item["step"].as_string();
  for (const auto& [key, value] : item.as_object()) {
    if (key == "task" || key == "step" || key == "target_xyz" || value.is_null()) continue;
    out += " " + key + "=" + (value.is_string() ? value.as_string() : value.dump());
  }
  return out;
}

std::string category_word(const std::string& category) {
  if (category == "pet") return "PET bottle";
  if (category == "can" || category == "paper") return category;
  return "item";
}

std::string vla_instruction(const srf::Json& step) {
  const std::string name = step["step"].as_string();
  if (name == "pick") return "pick up the " + category_word(step["category"].as_string());
  if (name == "place") {
    const std::string bin = step["bin"].as_string();
    const std::string category = bin.rfind("bin_", 0) == 0 ? bin.substr(4) : bin;
    return "put the " + category_word(category) + " in the " + category + " bin";
  }
  if (name == "press") return step["button"].as_string() == "supply" ? "press the supply button" : "press the empty bins button";
  return describe(step);
}

}  // namespace srf_recycling_ws::ai
