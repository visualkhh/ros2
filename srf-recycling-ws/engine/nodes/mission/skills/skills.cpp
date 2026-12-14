#include "skills.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "srf/util/env.hpp"

#ifndef SRF_RECYCLING_WS_CONFIG_DIR
#define SRF_RECYCLING_WS_CONFIG_DIR "artifacts/configs"
#endif

namespace srf_recycling_ws {

const std::vector<Skill>& skill_table() {
  // "감지" 는 검출을 켜고 트랙 (object_detector/tracks) 을 결과로 · "기억" 은 이름 붙인 위치 마커 (object_detector/remember · forget) — 자원 없음
  static const std::vector<Skill> table{
      {"recycle", "분리수거", {"팔", "바퀴", "그리퍼", "카메라"}, false},
      {"track", "트래킹", {"팔", "그리퍼", "카메라"}, true},
      {"drive_track", "주행 트래킹", {"카메라"}, true},
      {"grip_check", "잡기 확인", {}, true},  // 그리퍼로 쥐었나 계속 본다 — 자원 없음 (skills/grip.cpp)
      {"reorder_depth", "3D lockon 마커 재정렬(depth)", {"팔", "그리퍼"}, false},  // 벽 · 모서리에 붙어 쥘 자리가 안 나오는 물체를 팔로 끌어낸다 (지금 깊이로 보며)
      {"pick_depth", "3D lockon 마커 pick(depth)", {"팔", "그리퍼"}, false},
      {"pick_vla", "3D lockon 마커 pick(VLA)", {"팔", "그리퍼"}, false},  // IK 나오는 자리면 VLA 로 집기만 (안 나오면 그렇다고)  // lock on 마커를 깊이로 본 그대로 MoveIt 로 집는다 (몸은 안 움직인다)
      {"approach_fine", "3D lockon 마커 접근(depth)", {"팔", "바퀴", "카메라"}, false},  // 다가간 뒤 lock on 마커를 깊이로 보며 쥘 자리 (IK) 가 나올 때까지 몸을 옮긴다
      {"approach", "3D 마커 중 가까운 곳으로 접근", {"팔", "바퀴", "카메라"}, false},  // 긴 축 끝 (둘레 넓은 쪽) 을 바라보게 nav_cell 로, 가는 동안 고개는 그 마커 쪽
      {"place", "넣기", {"팔", "바퀴", "그리퍼", "카메라"}, false},  // 쥔 것을 그 종류 회수통에 (deliver)  // 팔 · 바퀴를 안 쥔다 — 주행 (goto · home · 조이스틱) 과 같이 돌고, 팔이 실제로 움직이면 비켜 준다 (skills/drive_track.cpp)
      {"clear", "치우기", {"팔", "바퀴", "그리퍼", "카메라"}, false},
      {"pose", "자세", {"팔", "그리퍼"}, false},
      {"home", "처음 위치로", {"팔", "바퀴", "그리퍼"}, false},
      {"goto", "이동", {"팔", "바퀴", "그리퍼"}, false},  // drive() 가 길 막은 것을 팔로 치운다 — 그래서 팔 · 그리퍼도
      {"look_around", "둘러보기", {"팔", "바퀴", "그리퍼", "카메라"}, false},
      {"action", "행동", {"팔", "그리퍼"}, false},  // 팔 행동 (manipulator.json actions) — 바퀴 안 씀
      {"shape_detect", "오브젝트 형태 감지 (깊이 · 보이는 대로 3D 마킹)", {}, true},  // 깊이만으로 바닥 위 덩어리의 3D 상자를 마커 (shape_*) 로 — 검출기 서버를 안 쓰므로 카메라 자원도 안 쥔다 (정보 감지와 같이 돈다)
      {"shape_scan", "오브젝트 형태 스캔 (joint1 한 바퀴 × 손목 두 각)", {"팔", "카메라"}, false},  // 스캔 자세에서 joint1 을 한 바퀴씩 두 번 (손목 90° · 117°) — 팔 행동 shape_scan, 형태 감지를 알아서 켠다
      {"remember", "기억", {}, false},
  };
  return table;
}

const Skill* find_skill(const std::string& name) {
  for (const auto& s : skill_table())
    if (s.name == name) return &s;
  return nullptr;
}

namespace {

// 받침 있으면 a (을 · 이), 없으면 b (를 · 가) — 끝 글자가 한글이 아니면 b
std::string josa(const std::string& word, const char* a, const char* b) {
  if (word.size() >= 3) {
    const auto* p = reinterpret_cast<const unsigned char*>(word.data() + word.size() - 3);
    const int c = ((p[0] & 0x0f) << 12) | ((p[1] & 0x3f) << 6) | (p[2] & 0x3f);
    if ((p[0] & 0xf0) == 0xe0 && c >= 0xac00 && c <= 0xd7a3) return word + ((c - 0xac00) % 28 ? a : b);
  }
  return word + b;
}

bool exclusive(const std::string& resource) { return resource != "카메라"; }

}  // namespace

bool SkillBoard::running_locked(const std::string& name) const {
  const auto it = states_.find(name);
  return it != states_.end() && it->second.state == "사용중";
}

std::string SkillBoard::check_locked(const std::string& name) const {
  const Skill* s = find_skill(name);
  if (!s) return "모르는 스킬: " + name;
  if (running_locked(name)) return josa(s->title, "은", "는") + " 이미 사용중";
  for (const auto& r : s->uses) {
    if (!exclusive(r)) continue;
    for (const auto& other : skill_table())
      if (other.name != name && running_locked(other.name) && std::count(other.uses.begin(), other.uses.end(), r))
        return josa(r, "을", "를") + " " + josa(other.title, "이", "가") + " 쓰는 중";
  }
  return {};
}

std::string SkillBoard::check(const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return check_locked(name);
}

std::string SkillBoard::start(const std::string& name, double now) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (auto why = check_locked(name); !why.empty()) return why;
  states_[name] = SkillState{"사용중", now, "", srf::Json::object()};
  return {};
}

double SkillBoard::finish(const std::string& name, const std::string& state, srf::Json result, double now) {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& s = states_[name];
  const double took = now - s.since;
  s.state = state;
  s.since = now;
  s.result = std::move(result);
  return took;
}

void SkillBoard::detail(const std::string& name, const std::string& text) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_locked(name)) states_[name].detail = text;
}

void SkillBoard::result(const std::string& name, srf::Json result) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (running_locked(name)) states_[name].result = std::move(result);
}

void SkillBoard::reject(const std::string& name, const std::string& reason, double now) {
  std::lock_guard<std::mutex> lock(mutex_);
  rejected_ = srf::Json::object();
  rejected_["skill"] = name;
  rejected_["reason"] = reason;
  rejected_["at"] = now;
}

std::string SkillBoard::holder(const std::string& resource) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& s : skill_table())
    if (running_locked(s.name) && std::count(s.uses.begin(), s.uses.end(), resource)) return s.name;
  return {};
}

bool SkillBoard::running(const std::string& name) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return running_locked(name);
}

bool SkillBoard::camera_busy(const std::string& except) const {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& s : skill_table())
    if (s.name != except && running_locked(s.name) && std::count(s.uses.begin(), s.uses.end(), "카메라")) return true;
  return false;
}

srf::Json SkillBoard::json(double now) const {
  std::lock_guard<std::mutex> lock(mutex_);
  srf::Json out = srf::Json::object();
  out["now"] = now;
  auto skills = srf::Json::array();
  auto resources = srf::Json::object();
  for (const auto& s : skill_table()) {
    const auto it = states_.find(s.name);
    const SkillState state = it == states_.end() ? SkillState{} : it->second;
    srf::Json j = srf::Json::object();
    j["name"] = s.name;
    j["title"] = s.title;
    j["state"] = state.state;
    j["since"] = state.since;
    auto uses = srf::Json::array();
    for (const auto& r : s.uses) uses.push(r);
    j["uses"] = uses;
    j["detail"] = state.detail;
    j["result"] = state.result;
    j["continuous"] = s.continuous;
    j["blocked"] = state.state == "사용중" ? "" : check_locked(s.name);  // 지금 누르면 거부될 이유 (viz 가 흐리게)
    skills.push(j);
    if (state.state == "사용중")
      for (const auto& r : s.uses)
        if (exclusive(r)) resources[r] = s.title;
  }
  out["skills"] = skills;
  out["resources"] = resources;
  if (rejected_.is_object()) out["rejected"] = rejected_;
  return out;
}

std::string arm_poses_path() {
  return (std::filesystem::path(srf::env::get("SRF_RECYCLING_WS_CONFIG_DIR", SRF_RECYCLING_WS_CONFIG_DIR)) / "poses" / "manipulator.json").string();
}

std::vector<ArmPose> parse_arm_poses(const std::string& text, std::string& error) {
  std::vector<ArmPose> out;
  const auto json = srf::Json::parse(text);
  if (!json || !(*json)["poses"].is_object()) return error = "poses 객체가 없다", out;
  for (const auto& [name, p] : (*json)["poses"].as_object()) {
    const auto& q = p["joints"];
    if (!q.is_array() || q.as_array().size() != 4) {
      error = name + ": joints 는 4개 (joint1~4, rad)";
      continue;
    }
    ArmPose pose{name, p["title"].as_string(name), {}, p["grip"].as_string()};
    for (std::size_t i = 0; i < 4; ++i) pose.joints[i] = q.as_array()[i].as_double();
    out.push_back(std::move(pose));
  }
  return out;
}

namespace {
template <typename T>
std::vector<T> load_from_poses_file(std::vector<T> (*parse)(const std::string&, std::string&), std::string& error) {
  const auto path = arm_poses_path();
  std::ifstream in(path);
  if (!in) return error = path + " 을 못 읽었다", std::vector<T>{};
  std::stringstream text;
  text << in.rdbuf();
  auto out = parse(text.str(), error);
  if (!error.empty()) error = path + ": " + error;
  return out;
}
}  // namespace

std::vector<ArmPose> load_arm_poses(std::string& error) { return load_from_poses_file(parse_arm_poses, error); }

std::vector<ArmAction> parse_arm_actions(const std::string& text, std::string& error) {
  std::vector<ArmAction> out;
  const auto json = srf::Json::parse(text);
  if (!json || !(*json)["actions"].is_object()) return out;  // 행동이 없어도 된다
  for (const auto& [name, a] : (*json)["actions"].as_object()) {
    if (!a["steps"].is_array() || a["steps"].as_array().empty()) {
      error = name + ": steps 가 없다";
      continue;
    }
    ArmAction action{name, a["title"].as_string(name), {}};
    for (const auto& s : a["steps"].as_array()) {
      ArmStep step{s["pose"].as_string(), std::nullopt, s["speed"].as_string("fast"), std::nullopt, s["grip"].as_string()};
      if (s["joint1_deg"].is_number()) step.joint1_deg = s["joint1_deg"].as_double();
      if (s["joints"].is_array() && s["joints"].as_array().size() == 4) {
        std::array<double, 4> q{};
        for (std::size_t i = 0; i < 4; ++i) q[i] = s["joints"].as_array()[i].as_double();
        step.joints = q;
      }
      if ((step.pose.empty() && !step.joints) || (step.speed != "fast" && step.speed != "sweep" && step.speed != "scan")) {
        error = name + ": 걸음마다 pose (자세 이름) 또는 joints (rad 4개), speed (fast · sweep · scan)";
        action.steps.clear();
        break;
      }
      action.steps.push_back(step);
    }
    if (!action.steps.empty()) out.push_back(std::move(action));
  }
  return out;
}

std::vector<ArmAction> load_arm_actions(std::string& error) { return load_from_poses_file(parse_arm_actions, error); }

const ArmAction* find_action(const std::vector<ArmAction>& actions, const std::string& name) {
  for (const auto& a : actions)
    if (a.name == name) return &a;
  return nullptr;
}

const ArmPose* find_pose(const std::vector<ArmPose>& poses, const std::string& name) {
  for (const auto& p : poses)
    if (p.name == name) return &p;
  return nullptr;
}

std::string pose_missing(const std::vector<ArmPose>& poses, const std::string& name) {
  std::string have;
  for (const auto& p : poses) have += (have.empty() ? "" : ", ") + p.name;
  return "자세 없음: " + name + " (있는 것: " + (have.empty() ? "없음" : have) + ")";
}

}  // namespace srf_recycling_ws
