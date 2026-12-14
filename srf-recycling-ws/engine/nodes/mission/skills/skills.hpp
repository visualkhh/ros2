#pragma once

#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/util/json.hpp"

// 스킬 틀 (사용자 2026-12-10): 모든 기능은 스킬 — 이름 · 상태 (대기 → 사용중 → 완료 | 실패 | 중지) · 진행 글 · 결과 JSON · 쓰는 자원.
//   같은 자원 (팔 · 바퀴 · 그리퍼) 을 쓰는 스킬은 같이 못 돈다 — 나중 요청을 거부한다. 카메라는 읽기만이라 같이 쓴다.
//   mission_manager 가 이 표로 시작 · 중지 · 거부하고 skills/status 로 알린다. 스킬 동작은 skills/<이름>.cpp
namespace srf_recycling_ws {

struct Skill {
  std::string name, title;
  std::vector<std::string> uses;  // 팔 · 바퀴 · 그리퍼 · 카메라
  bool continuous = false;        // 계속 도는 것 — 중지할 때까지 사용중
};
const std::vector<Skill>& skill_table();
const Skill* find_skill(const std::string& name);

struct SkillState {
  std::string state = "대기";  // 대기 · 사용중 · 완료 · 실패 · 중지
  double since = 0.0;         // 이 상태가 된 때 (로봇 시간)
  std::string detail;
  srf::Json result = srf::Json::object();
};

// 스킬 상태판 (스레드 안전)
class SkillBoard {
 public:
  std::string check(const std::string& name) const;          // 거부 이유 ("" = 돌 수 있다)
  std::string start(const std::string& name, double now);    // check 를 지나면 사용중으로 — 거부 이유 ("" = 시작)
  double finish(const std::string& name, const std::string& state, srf::Json result, double now);  // 돈 시간 (s)
  void detail(const std::string& name, const std::string& text);
  void result(const std::string& name, srf::Json result);  // 도는 동안 결과 (계속 도는 스킬)
  void reject(const std::string& name, const std::string& reason, double now);
  std::string holder(const std::string& resource) const;    // 그 자원을 쥔 스킬 이름 ("" = 없음)
  bool running(const std::string& name) const;
  bool camera_busy(const std::string& except) const;        // except 말고 카메라를 쓰는 스킬이 도나
  srf::Json json(double now) const;                         // skills/status 본문

 private:
  std::string check_locked(const std::string& name) const;
  bool running_locked(const std::string& name) const;
  mutable std::mutex mutex_;
  std::map<std::string, SkillState> states_;
  srf::Json rejected_;
};

// 팔 자세 (artifacts/configs/poses/manipulator.json — 엔진 · 미션 · MoveIt · viz 가 같이 읽는다)
struct ArmPose {
  std::string name, title;
  std::array<double, 4> joints{};
  std::string grip;  // open · close · "" (그대로)
};
std::string arm_poses_path();
std::vector<ArmPose> parse_arm_poses(const std::string& text, std::string& error);
std::vector<ArmPose> load_arm_poses(std::string& error);
const ArmPose* find_pose(const std::vector<ArmPose>& poses, const std::string& name);
std::string pose_missing(const std::vector<ArmPose>& poses, const std::string& name);  // "자세 없음: <이름> (있는 것: …)"

// 팔 행동 = 단순 동작 (위 자세) 을 차례로 부르는 것 (사용자 2026-12-10: 간단한 동작을 만들어 두고 불러 쓴다) — manipulator.json 의 "actions"
//   한 걸음: 자세 이름 또는 joints (rad 4개 — 녹화에서 뽑은 경유 자세) + joint1_deg (있으면 joint1 만 그 각으로) + speed (fast · sweep · scan — 형태 스캔, pick.scan_speed) + grip (open · close)
struct ArmStep {
  std::string pose;
  std::optional<double> joint1_deg;
  std::string speed = "fast";
  std::optional<std::array<double, 4>> joints;
  std::string grip;  // "" = 자세의 grip (joints 걸음은 그대로)
};
struct ArmAction {
  std::string name, title;
  std::vector<ArmStep> steps;
};
std::vector<ArmAction> parse_arm_actions(const std::string& text, std::string& error);
std::vector<ArmAction> load_arm_actions(std::string& error);
const ArmAction* find_action(const std::vector<ArmAction>& actions, const std::string& name);

}  // namespace srf_recycling_ws
