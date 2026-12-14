// VLA 시범 데이터 생성기 (헤드리스): 시뮬레이터 "진실값 선생"이 물체의 진짜 위치로 바퀴·팔·그리퍼를 움직이고,
// 10 Hz 마다 로봇이 실기에서도 받는 관측(RealSense color 640x360 · depth 640x360 · 모터 상태 · odom · 라이다)과
// 선생의 행동을 기록한다. 학습할 VLA 는 영상과 모터 상태만 보고 선생처럼 움직이는 법을 배운다 (진실값은 truth 에만, 입력이 아니다).
//
//   srf_recycling_ws_vla_demos --out DIR --episodes 200 --seed 1
//
// - 명령은 실기와 같은 OpenCrDevice(SimulatorOpenCr)로 내리고, 영상은 SimulatorRealSense 로 받는다.
// - 회차 = lock on ~ 집기: 대상에서 0.45~0.85 m 떨어진 자리 (탐색이 넘겨준 자리 흉내) → 다가가 집어 들고 흔들어 본다.
//   넣으러 가기·탐색은 미션 코드 몫이라 여기 없다.
// - --pick-only: 몸 (바퀴) 은 서 있고 팔로만 집는다 (다가가기는 미션 몫). 집기는 실기 미션 MoveIt 집기 (skill_pick_depth 의 스크립트 집기) 와
//   같은 방법 · 같은 값 (미션 정책 파일 pick.*): 위 → 내리기 → 닫기 → 들기, 손목 각 차례 · 엔진 MoveIt 궤적 (관절 공간). 대상은 팔이 닿는 자리 (IK) 안에서 어깨 기준 거리 · 좌우 각 ·
//   (누운 것) 긴 축과 방사 방향 사이 각을 고르게, 일부는 벽 · 상자 · 수거함 옆 0~5 cm. 바퀴 행동은 늘 0. depth 는 color 에 맞춘 것 (depth_aligned/).
//   손목 카메라 장착 자세를 회차마다 조금 흩뜨린다 (렌더만). 회차 분포는 episodes.jsonl 의 "pick".
// - --eval: 영상 · steps 를 남기지 않고 (카메라도 안 그린다) episodes.jsonl 만 — 조교 시험장 (ml/vla/teacher-eval.sh)
// - DART: 일부 회차는 실행 행동에 잡음을 넣고 라벨은 선생의 깨끗한 행동 → 틀어졌을 때 되돌아오는 법을 배운다.
// - 출력 (형식은 ml/vla/README.md): DIR/episodes/NNNNNN/{rgb/KKKK.jpg, depth/KKKK.png, steps.jsonl}, DIR/episodes.jsonl
#include <QApplication>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "hardwares/opencr/simulator_opencr.hpp"
#include "hardwares/realsense/align_depth.hpp"
#include "hardwares/realsense/simulator_realsense.hpp"
#include "nodes/mission/grasp.hpp"  // --pick-only: 미션 MoveIt 집기와 같은 계산 (쥘 높이 · 손목 각 차례)
#include "nodes/vla/vla_pilot.hpp"  // --vla: 엔진 vla_pilot 과 같은 요청 (vla_request · parse_vla_reply)
#include "srf/util/http.hpp"
#include "robot/arm_collision.hpp"
#include "robot/waffle_pi_arm.hpp"
#include "srf/manipulation/arm_chain.hpp"
#include "srf/urdf.hpp"
#include "srf/util/args.hpp"
#include "srf/util/env.hpp"
#include "srf/util/json.hpp"
#include "world/recycling_world.hpp"

namespace {

using srf_recycling_ws::sim::Category;
using srf_recycling_ws::sim::RecyclableItem;
using srf_recycling_ws::sim::RecyclingWorld;
using srf_recycling_ws::sim::WafflePiArm;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.01;          // 시뮬레이션 스텝
constexpr int kTicksPerAction = 10;   // 10 Hz (VLA 행동 주기)
constexpr double kActionPeriod = kDt * kTicksPerAction;
const int kStuckSteps = static_cast<int>(4.0 / kActionPeriod);  // 4 초 동안 진행이 없으면 실패
constexpr double kStuckProgress = 0.02 * kActionPeriod;           // 진행으로 치는 최소 변화 (스텝당)
constexpr double kBaseLinkZ = 0.010;  // base_footprint → base_link
const std::array<double, 4> kReady{0.0, -1.0, 0.3, 0.7};  // 들고 다니는 자세 (카메라 시야를 가리지 않는다)

double clampd(double v, double lo, double hi) { return std::max(lo, std::min(hi, v)); }
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }

struct Base {  // 월드 → base_link 2D
  double x, y, c, s;
  explicit Base(const srf::msgs::Pose2D& p) : x(p.x), y(p.y), c(std::cos(p.theta)), s(std::sin(p.theta)) {}
  [[nodiscard]] std::array<double, 2> local(double wx, double wy) const {
    const double dx = wx - x, dy = wy - y;
    return {c * dx + s * dy, -s * dx + c * dy};
  }
};

srf::Json numbers(const double* v, std::size_t n) {
  srf::Json out = srf::Json::array();
  for (std::size_t i = 0; i < n; ++i) out.push(std::round(v[i] * 1e4) / 1e4);  // 0.1 mm · 0.0001 rad
  return out;
}

struct Action {
  double v = 0.0, w = 0.0;
  std::array<double, 4> joints{};
  double gripper = 0.0;
};

struct Expert {
  const srf::manipulation::ArmChain& chain;
  const srf_recycling_ws::sim::ArmCollision* collision = nullptr;

  // 이 관절 자세가 자기·바닥 충돌 없이 설 수 있나 (닿으면 시뮬레이터 팔이 그 자리에서 멈춘다 — 실제 서보처럼)
  [[nodiscard]] bool free_of_collision(const std::array<double, 4>& q) const {
    if (collision == nullptr) return true;
    const std::map<std::string, double> joints{{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]},
                                               {"gripper_left_joint", 0.019}, {"gripper_right_joint", 0.019}};
    return collision->contacts(joints).empty();
  }

  // TCP 목표(base_link) → 관절. 여러 하향 각도를 돌려 보고, 충돌 없는 해를 고른다 (없으면 nullopt).
  [[nodiscard]] std::optional<std::array<double, 4>> ik(double x, double y, double z, double pitch_deg,
                                                        const std::array<double, 4>& seed) const {
    for (const double p : {pitch_deg, pitch_deg + 10.0, pitch_deg - 10.0, pitch_deg + 20.0, pitch_deg - 20.0, pitch_deg + 30.0,
                           pitch_deg - 30.0}) {
      std::array<double, 4> q{};
      std::string error;
      if (chain.ik({x, y, z}, p * kPi / 180.0, seed, q, error) && free_of_collision(q)) return q;
    }
    return std::nullopt;
  }
};

void step_toward(std::array<double, 4>& from, const std::array<double, 4>& goal, double max_step) {
  for (std::size_t i = 0; i < 4; ++i) from[i] += clampd(goal[i] - from[i], -max_step, max_step);
}

// tol 0.06: 시뮬 팔 (MuJoCo P 서보) 도 실기처럼 중력에 ~0.035 rad 처진다.
// 닫는 중 (grip < 0) 은 물체에 막혀 어디서 설지 모르니 그리퍼는 보지 않는다 (실기 OpenCR 도 0 아래는 읽지 않는다)
bool reached(const std::array<double, 5>& q, const std::array<double, 4>& goal, double grip, double tol = 0.06) {
  for (std::size_t i = 0; i < 4; ++i)
    if (std::abs(q[i] - goal[i]) > tol) return false;
  return grip < 0.0 || std::abs(q[4] - grip) < 0.002;
}

const char* category_word(Category c, std::mt19937& rng) {
  static const std::vector<const char*> can{"can", "aluminum can", "drink can"};
  static const std::vector<const char*> pet{"PET bottle", "plastic bottle"};
  static const std::vector<const char*> paper{"paper", "paper box", "carton"};
  const auto& words = c == Category::Can ? can : c == Category::Pet ? pet : paper;
  return words[std::uniform_int_distribution<std::size_t>(0, words.size() - 1)(rng)];
}

// 티쳐(조교) 파라미터. ml/vla/teacher.json 에서 읽는다. 없으면 아래 기본값.
struct TeacherConfig {
  std::array<double, 4> ready = kReady;
  double standoff_pick = 0.20;
  double base_max_v = 0.08;
  double base_min_v = -0.06;
  double base_max_w = 0.50;
  double base_v_gain = 1.0;
  double base_w_gain = 2.0;
  double base_align_angle = 0.30;
  double shoulder_offset = 0.08;
  double grasp_min_z_lying = 0.0;  // 누운 물품 (지름이 작아 더 낮게 내려간다)
  double grasp_below_top = 0.045;  // 선 물품: 윗면에서 이만큼 아래를 쥔다 (m)
  double pet_lying_shift = 0.023;  // 누운 PET: 병 가운데에서 바닥 쪽으로 이만큼 (몸통 가운데, m)
  double grasp_min_z = 0.0;      // 집는 높이 하한 (base_link, m): 이보다 낮은 곳은 팔이 닿지 않는다
  double align_tol_pos = 0.03;   // 누운 물품: 축 방향 standoff 지점 도착 허용 (m)
  double align_tol_yaw = 0.04;   // 누운 물품: 축 방향 정렬 허용 (rad)
  double approach_tol_x = 0.025;
  double approach_tol_y = 0.02;
  double ready_tol = 0.05;
  double joint_step_min = 0.05;
  double joint_step_max = 0.25;
  double pregrasp_dz = 0.07;
  double pregrasp_pitch = 35.0;
  double descend_dz = 0.015;
  double descend_dz_lying = 0.0;  // 누운 물품은 가운데 높이까지 내려가야 손가락이 지름을 감싼다 (위만 잡으면 미끄러진다)
  double descend_pitch = 45.0;
  double lift_dz = 0.12;
  double lift_pitch = 20.0;
  // pick 은 먼저 팔을 앞으로 뻗는다: 팔 어깨가 카메라보다 뒤에 있어 접은 채로는 화면 속 물체에 손이 닿지 않는다
  double reach_x = 0.22;      // 뻗은 손끝 (base_link, m)
  double reach_z = 0.16;
  double reach_pitch = 30.0;
  // 들어 올린 뒤 흔들어 본다 (joint1 ±shake_amp 를 shake_count 번) → 그래도 쥐고 있으면 집기 성공
  double shake_amp = 0.18;
  int shake_count = 1;
  // --pick-only: 대상 자리 뽑기 (닿는지는 IK 가 거른다 → 닿는 범위 안에서 고르게)
  double pick_r_min = 0.10, pick_r_max = 0.50;  // 어깨 (joint1) → 물체 가운데 (m)
  double pick_bearing_max = 90.0;               // 좌우 (joint1 각) ± (deg)
  double pick_lying_axis_max = 90.0;            // 누운 것: 긴 축과 방사 방향 사이 0~이 각 (deg)
  double pick_wall_ratio = 0.3;                 // 대상을 벽 · 상자 · 수거함 옆 (0~5 cm) 으로 옮기는 회차 비율
  double cam_jitter_m = 0.003, cam_jitter_deg = 1.5;  // 손목 카메라 장착 오차 (렌더만)
};

TeacherConfig load_teacher(const std::string& path) {
  TeacherConfig t;
  std::ifstream file(path);
  if (!file) {
    std::cerr << "[vla_demos] teacher 없음: " << path << " → 기본값 사용\n";
    return t;
  }
  std::stringstream text;
  text << file.rdbuf();
  const auto doc = srf::Json::parse(text.str());
  if (!doc || !doc->is_object()) {
    std::cerr << "[vla_demos] teacher JSON 실패: " << path << " → 기본값 사용\n";
    return t;
  }
  const auto& j = *doc;
  const auto num = [&](const char* key, double fallback) { return j[key].as_double(fallback); };
  t.standoff_pick = num("standoff_pick", t.standoff_pick);
  t.base_max_v = num("base_max_v", t.base_max_v);
  t.base_min_v = num("base_min_v", t.base_min_v);
  t.base_max_w = num("base_max_w", t.base_max_w);
  t.base_v_gain = num("base_v_gain", t.base_v_gain);
  t.base_w_gain = num("base_w_gain", t.base_w_gain);
  t.base_align_angle = num("base_align_angle", t.base_align_angle);
  t.shoulder_offset = num("shoulder_offset", t.shoulder_offset);
  t.grasp_min_z_lying = num("grasp_min_z_lying", t.grasp_min_z_lying);
  t.grasp_min_z = num("grasp_min_z", t.grasp_min_z);
  t.grasp_below_top = num("grasp_below_top", t.grasp_below_top);
  t.pet_lying_shift = num("pet_lying_shift", t.pet_lying_shift);
  t.align_tol_pos = num("align_tol_pos", t.align_tol_pos);
  t.align_tol_yaw = num("align_tol_yaw", t.align_tol_yaw);
  t.approach_tol_x = num("approach_tol_x", t.approach_tol_x);
  t.approach_tol_y = num("approach_tol_y", t.approach_tol_y);
  t.ready_tol = num("ready_tol", t.ready_tol);
  t.joint_step_min = num("joint_step_min", t.joint_step_min);
  t.joint_step_max = num("joint_step_max", t.joint_step_max);
  t.pregrasp_dz = num("pregrasp_dz", t.pregrasp_dz);
  t.pregrasp_pitch = num("pregrasp_pitch", t.pregrasp_pitch);
  t.descend_dz = num("descend_dz", t.descend_dz);
  t.descend_dz_lying = num("descend_dz_lying", t.descend_dz_lying);
  t.descend_pitch = num("descend_pitch", t.descend_pitch);
  t.lift_dz = num("lift_dz", t.lift_dz);
  t.lift_pitch = num("lift_pitch", t.lift_pitch);
  t.reach_x = num("reach_x", t.reach_x);
  t.reach_z = num("reach_z", t.reach_z);
  t.reach_pitch = num("reach_pitch", t.reach_pitch);
  t.shake_amp = num("shake_amp", t.shake_amp);
  t.shake_count = static_cast<int>(num("shake_count", t.shake_count));
  t.pick_r_min = num("pick_r_min", t.pick_r_min);
  t.pick_r_max = num("pick_r_max", t.pick_r_max);
  t.pick_bearing_max = num("pick_bearing_max", t.pick_bearing_max);
  t.pick_lying_axis_max = num("pick_lying_axis_max", t.pick_lying_axis_max);
  t.pick_wall_ratio = num("pick_wall_ratio", t.pick_wall_ratio);
  t.cam_jitter_m = num("cam_jitter_m", t.cam_jitter_m);
  t.cam_jitter_deg = num("cam_jitter_deg", t.cam_jitter_deg);
  if (const auto& pose = j["ready_pose"]; pose.is_array() && pose.as_array().size() == 4) {
    for (int i = 0; i < 4; ++i) t.ready[i] = pose.as_array()[i].as_double(t.ready[i]);
  }
  std::cout << "[vla_demos] teacher=" << path << " (pick standoff=" << t.standoff_pick
            << " m, joint step=" << t.joint_step_min << "~" << t.joint_step_max << " rad)\n";
  return t;
}

}  // namespace

int main(int argc, char** argv) {
  bool view = false, pick_only = false, eval_only = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--view") view = true;
  }
  if (!view) qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication application(argc, argv);

  std::string out_dir = "vla_demos";
  int episodes = 20;
  std::uint32_t seed = 1;
  std::uint32_t width = 640, height = 360;  // 실기 D435 color (depth 는 SimulatorRealSense 가 왼쪽 IR 자리에서 640x360 으로 따로 그린다)
  double dart_ratio = 0.5;
  int max_steps = static_cast<int>(35.0 / kActionPeriod);  // 35초
  std::string teacher_path = "ml/vla/teacher.json";
  std::string task_override;  // --task "<문장>": VLA 에 주는 명령을 이것으로 (종류 이름이 필요한지 비교, 사용자 2026-12-14)
  std::string vla_url;   // --vla <서버>/act/<run>/<step>: 조교 대신 VLA 서버 행동으로 닫힌 고리 (집기만, --pick-only --eval 과 같이 — 사용자 2026-12-14)
  double carry_s = 0.0;  // --carry-s: 놓기 전에 쥔 채로 들고 다니는 시간 (미션처럼, 2026-12-14)
  const srf::Args args(argc, argv, {"--view", "--pick-only", "--eval"});
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_vla_demos --out DIR [--episodes 20] [--seed 1] [--camera 640x360]\n"
                 "       [--dart 0.5 (잡음 넣는 회차 비율)] [--max-steps 350]\n"
                 "       [--teacher ml/vla/teacher.json (조교 파라미터)] [--view (카메라 창으로 보기)]\n"
                 "       [--pick-only (몸은 서 있고 팔로만 집기)] [--eval (영상 없이 episodes.jsonl 만 — 조교 시험)]\n";
    return 0;
  }
  try {
    out_dir = args.get("--out", out_dir);
    episodes = args.get("--episodes", episodes);
    seed = args.get("--seed", seed);
    if (const auto v = args.numbers("--camera", 'x'); v && v->size() == 2) {
      width = static_cast<std::uint32_t>((*v)[0]);
      height = static_cast<std::uint32_t>((*v)[1]);
    }
    dart_ratio = args.get("--dart", dart_ratio);
    max_steps = args.get("--max-steps", max_steps);
    teacher_path = args.get("--teacher", teacher_path);
    carry_s = args.get("--carry-s", carry_s);
    vla_url = args.get("--vla", vla_url);
    task_override = args.get("--task", task_override);
    view = args.flag("--view");
    pick_only = args.flag("--pick-only");
    eval_only = args.flag("--eval");
  } catch (const std::invalid_argument& error) {
    std::cerr << error.what() << "\n";
    return 2;
  }
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n";
      return 2;
    }
  }

  const TeacherConfig teacher = load_teacher(teacher_path);
  // 집기 값 (그리퍼 · 쥘 높이 · 손목 · 위 높이 · 속도) 은 실기 미션과 같은 정책 파일 (artifacts/configs/policy/mission/<SRF_MISSION_POLICY>.yaml 의 pick)
  const auto policy = srf_recycling_ws::load_mission_policy(srf::env::get("SRF_RECYCLING_WS_POLICY_DIR", SRF_RECYCLING_WS_POLICY_DIR), srf::env::get("SRF_MISSION_POLICY", "default"));
  for (const auto& w : policy.warnings) std::cerr << "[vla_demos] 정책 " << policy.policy.name << ": " << w << "\n";
  const auto& pick = policy.policy.pick;

  QWidget view_window;
  QLabel* view_image = nullptr;
  QLabel* view_info = nullptr;
  if (view) {
    view_window.setWindowTitle("VLA teacher — D435");
    auto* layout = new QVBoxLayout(&view_window);
    view_image = new QLabel;
    view_image->setMinimumSize(static_cast<int>(width), static_cast<int>(height));
    view_image->setAlignment(Qt::AlignCenter);
    view_image->setStyleSheet("background:#111;color:#eee;");
    view_info = new QLabel("waiting...");
    view_info->setStyleSheet("font-family:monospace;color:#ddd;background:#222;padding:4px;");
    layout->addWidget(view_image);
    layout->addWidget(view_info);
    view_window.resize(640, 420);
    view_window.show();
    application.processEvents();
  }

  std::ifstream urdf_file(SRF_RECYCLING_WS_URDF_PATH);
  std::stringstream urdf_text;
  urdf_text << urdf_file.rdbuf();
  std::string chain_error;
  const auto chain = srf::manipulation::ArmChain::from_urdf(srf::parse_urdf(urdf_text.str()), "base_link",
                                                            "end_effector_link",
                                                            {"joint1", "joint2", "joint3", "joint4"}, chain_error);
  if (!chain) {
    std::cerr << "팔 체인 실패: " << chain_error << "\n";
    return 1;
  }
  const srf_recycling_ws::sim::ArmCollision arm_collision(SRF_RECYCLING_WS_URDF_PATH, SRF_RECYCLING_WS_SRDF_PATH);
  const Expert expert{*chain, &arm_collision};
  // 쥐는 자세: 원하는 높이부터 1 cm 씩 올려 가며 팔이 닿는 가장 낮은 높이 (손가락이 바닥에 닿는 자세는 IK 가 거른다)
  // 손목 하향각 (deg, 옛 회차): 0 = 위 (pregrasp) · 1 = 내리기 · 2 = 들기
  const auto pitch_of = [&](int which, bool) { return which == 0 ? teacher.pregrasp_pitch : which == 1 ? teacher.descend_pitch : teacher.lift_pitch; };
  const auto lift_ik = [&](double x, double y, double z, const std::array<double, 4>& seed) { return expert.ik(x, y, z + teacher.lift_dz, teacher.lift_pitch, seed); };
  const auto descend_ik_for = [&](double x, double y, double z, bool lying, const std::array<double, 4>& seed) {
    std::optional<std::array<double, 4>> q;
    for (int up = 0; up <= 4 && !q; ++up) q = expert.ik(x, y, z + (lying ? teacher.descend_dz_lying : teacher.descend_dz) + 0.01 * up, pitch_of(1, lying), seed);
    return q;
  };
  // (x,y,z) 에 놓인 물체를 위 → 내리기 → 들기 세 자세 모두 IK 로 풀 수 있나
  const auto graspable = [&](double x, double y, double z, bool lying, const std::array<double, 4>& seed) {
    return expert.ik(x, y, z + teacher.pregrasp_dz, pitch_of(0, lying), seed).has_value() && descend_ik_for(x, y, z, lying, seed).has_value() &&
           lift_ik(x, y, z, seed).has_value();
  };
  // 쥐는 높이 (base_link): 누운 것은 가운데, 선 것은 윗면 grasp_below_top 아래 (가운데 + 3 cm 보다 높지 않게 — PET 어깨 · 목은 미끄럽다)
  //   선 것을 가운데 + descend_dz 로 쥐면 190 ml 종이팩 (높이 10 cm) 은 윗면 5 mm 아래를 집어 빈손이었다
  const auto grasp_height = [&](const RecyclableItem& item) {
    const double center = std::max(0.02, item.z + item.height / 2) - kBaseLinkZ;
    if (item.lying) return std::max(center, teacher.grasp_min_z_lying);
    const double top = item.z + item.height - kBaseLinkZ;
    return std::max(std::min(top - teacher.grasp_below_top, center + 0.03), teacher.grasp_min_z);
  };
  // --pick-only: 미션 arm_to 한 번 — 손목 각을 wrist_order 차례로 IK (엔진 moveit_planner 처럼 seed 가 joint1 반대쪽 해를 골랐으면 목표 yaw 를 seed 로 한 번 더,
  //   tool yaw 가 0.12 rad 넘게 틀리면 다음 각) · 충돌 없는 해 → 엔진 MoveIt 궤적 (plan_trajectory: arm_to 는 cartesian=false 라 관절 공간,
  //   속도는 MoveGroupGoal.speed 배 — engine.cpp max_joint_speed 0.35 rad/s · max_joint_accel 1.0) 을 행동 주기로 뽑은 관절 목표들
  struct Move {
    std::array<double, 4> goal{};
    std::vector<std::array<double, 4>> path;
  };
  const auto plan_move = [&](double x, double y, double z, double prefer, double speed, const std::array<double, 4>& start) -> std::optional<Move> {
    const double yaw = std::atan2(y, x + srf_recycling_ws::kArmYawX);
    for (const double pitch : srf_recycling_ws::wrist_order({x, y, z}, prefer, -kBaseLinkZ)) {
      std::array<double, 4> q{};
      std::string error;
      if (!chain->ik({x, y, z}, pitch * kPi / 180.0, start, q, error)) continue;
      if (std::abs(wrap(chain->tool_yaw(q) - yaw)) > 0.12) {
        std::array<double, 4> retry = start;
        retry[0] = yaw;
        if (!chain->ik({x, y, z}, pitch * kPi / 180.0, retry, q, error) || std::abs(wrap(chain->tool_yaw(q) - yaw)) > 0.12) continue;
      }
      // 충돌 (시뮬 팔이 멈추는 것과 같이): 손가락 ↔ 바닥만 빼고 — 미션 쥘 높이 (누운 것 바닥 위 0.8~3 cm) 는 손가락 끝이 바닥에 닿는다
      //   (미션 MoveIt 은 충돌을 안 보고, 실기 서보 · 시뮬 물리는 바닥을 누르고 선다)
      const auto contacts = arm_collision.contacts({{"joint1", q[0]}, {"joint2", q[1]}, {"joint3", q[2]}, {"joint4", q[3]}, {"gripper_left_joint", 0.019}, {"gripper_right_joint", 0.019}});
      if (std::any_of(contacts.begin(), contacts.end(), [](const auto& c) { return !((c.a == "floor" || c.b == "floor") && (c.a.rfind("gripper_", 0) == 0 || c.b.rfind("gripper_", 0) == 0)); })) continue;
      srf::manipulation::PlanOptions options;
      options.cartesian = false;
      options.max_joint_speed = 0.35 * speed;
      options.max_joint_accel = 1.0 * speed;
      options.sample_time = 0.05;
      const auto trajectory = srf::manipulation::plan_trajectory(*chain, start, q, options, error);
      if (!trajectory || trajectory->points.empty()) continue;
      Move move{q, {}};
      const auto& points = trajectory->points;
      const int n = std::max(1, static_cast<int>(std::ceil(points.back().time / kActionPeriod - 1e-9)));
      std::size_t j = 0;
      for (int i = 1; i <= n; ++i) {
        const double t = std::min(i * kActionPeriod, points.back().time);
        while (j + 1 < points.size() && points[j + 1].time < t) ++j;
        std::array<double, 4> p = points[j].position;
        if (j + 1 < points.size()) {
          const double s = clampd((t - points[j].time) / std::max(points[j + 1].time - points[j].time, 1e-9), 0.0, 1.0);
          for (std::size_t k = 0; k < 4; ++k) p[k] += (points[j + 1].position[k] - p[k]) * s;
        }
        move.path.push_back(p);
      }
      move.path.back() = q;
      return move;
    }
    return std::nullopt;
  };
  // 미션이 집을 수 있는 자리인가 (시작 자세에서 위 · 위에서 쥘 자리 둘 다 MoveIt 계획이 나온다)
  const auto mission_reaches = [&](const std::array<double, 4>& g) {
    const auto above = plan_move(g[0], g[1], g[2] + pick.pre_grasp_m, g[3], pick.arm_fast, teacher.ready);
    return above && plan_move(g[0], g[1], g[2], g[3], pick.arm_sweep, above->goal).has_value();
  };
  // 쥘 자리 (base_link): 물체 가운데 위 · 미션 쥘 높이 (진실값: 선 것 = 안 누운 것, 높이 = 윗면) · 미션 손목
  const auto mission_grasp = [&](const RecyclableItem& item, double x, double y) {
    return std::array<double, 4>{x, y, srf_recycling_ws::grip_height(pick, item.z + item.height, !item.lying) - kBaseLinkZ, item.lying ? pick.wrist_lying_deg : pick.wrist_standing_deg};
  };

  RecyclingWorld world;
  auto* robot = static_cast<WafflePiArm*>(world.add(
      std::make_unique<WafflePiArm>(true, seed, SRF_RECYCLING_WS_URDF_PATH, SRF_RECYCLING_WS_SRDF_PATH),
      world.layout().robot_start));
  robot->set_manual_arm(false);
  srf_recycling_ws::sim::SimulatorOpenCr opencr(*robot, true, seed);
  srf_recycling_ws::sim::SimulatorRealSense camera(*robot, SRF_RECYCLING_WS_URDF_PATH, true, seed, width, height);
  if (!eval_only) camera.start();  // --eval: 그리지 않는다 (조교는 진실값만 본다)

  // depth → color 정렬 (--pick-only): 두 광학 프레임은 한 카메라 몸에 붙어 사이 자세가 늘 같다 → 한 번만 잰다
  namespace render = srf_recycling_ws::sim::render;
  namespace d435 = srf_recycling_ws::sim::d435;
  srf_recycling_ws::CameraIntrinsics color_k, depth_k;
  srf_recycling_ws::CameraExtrinsics color_from_depth;
  {
    render::Camera color_cam;
    color_cam.width = static_cast<int>(width);
    color_cam.height = static_cast<int>(height);
    d435::set_intrinsics(color_cam, d435::kColor640x360);
    const auto joints = robot->joint_positions();
    const render::Pose color_pose = camera.robot_mesh().link_pose("camera_color_optical_frame", robot->pose, joints);
    const render::Camera depth_cam = d435::depth_camera(camera.robot_mesh().link_pose("camera_depth_optical_frame", robot->pose, joints));
    const render::Pose c = color_pose.inverse() * depth_cam.world_from_optical;
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) color_from_depth.r[a * 3 + b] = c.r[a][b];
    color_from_depth.t[0] = c.t.x, color_from_depth.t[1] = c.t.y, color_from_depth.t[2] = c.t.z;
    color_k = {color_cam.width, color_cam.height, color_cam.fx, color_cam.fy, color_cam.cx, color_cam.cy};
    depth_k = {depth_cam.width, depth_cam.height, depth_cam.fx, depth_cam.fy, depth_cam.cx, depth_cam.cy};
  }

  std::filesystem::create_directories(std::filesystem::path(out_dir) / "episodes");
  std::ofstream index(std::filesystem::path(out_dir) / "episodes.jsonl");
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::normal_distribution<double> gauss(0.0, 1.0);
  const auto started = std::chrono::steady_clock::now();
  int written = 0, successes = 0;
  std::array<double, 5> commanded{};  // 마지막으로 보낸 팔 목표 (컨트롤러 보간 시작점)

  // 행동 하나를 kActionPeriod 동안 실행한다: 바퀴 twist 는 그대로, 팔은 궤적 컨트롤러처럼 목표까지 선형 보간.
  const auto execute = [&](const Action& a) {
    srf::msgs::Twist twist;
    twist.linear.x = a.v;
    twist.angular.z = a.w;
    opencr.write(twist);
    const auto from = commanded;
    const std::array<double, 5> to{a.joints[0], a.joints[1], a.joints[2], a.joints[3], a.gripper};
    for (int t = 1; t <= kTicksPerAction; ++t) {
      std::array<double, 5> q{};
      for (std::size_t i = 0; i < 5; ++i) q[i] = from[i] + (to[i] - from[i]) * t / kTicksPerAction;
      opencr.write_arm(q);
      world.step(kDt);
    }
    commanded = to;
  };

  // 로봇 순간이동: MuJoCo 몸을 옮긴다 (robot->pose 만 바꾸면 물리가 다음 step 에 원래 자리로 덮어쓴다)
  const auto teleport = [&](const srf::msgs::Pose2D& p) {
    robot->pose = p;
    if (auto* physics = world.physics()) {
      if (const int id = physics->body("base_footprint"); id >= 0) {
        srf::simulator::Pose3D pose = physics->body_pose(id);
        pose.x = p.x;
        pose.y = p.y;
        pose.q = {std::cos(p.theta / 2.0), 0.0, 0.0, std::sin(p.theta / 2.0)};
        physics->place("base_footprint", pose);
      }
    }
  };

  const auto set_arm_now = [&](const std::array<double, 5>& q) {
    commanded = q;
    opencr.write_arm(q);
    world.step(kDt);
  };

  // 월드 점 (x,y) 가 벽·기둥·박스에서 margin 이상 떨어져 있나 (로봇 몸이 들어가는 자리)
  const auto spot_ok = [&](double x, double y, double margin) {
    if (world.layout().wall_clearance(x, y) < margin) return false;
    for (const auto& o : world.obstacles()) {
      if (o.distance(x, y) < margin) return false;
    }
    return true;
  };
  // 두 점을 잇는 직선 길이 장애물에 막히지 않나 (직선으로 다가가는 teacher 가 상자에 부딪혀 멈추지 않게)
  const auto path_ok = [&](double x0, double y0, double x1, double y1, double margin) {
    for (int i = 0; i <= 12; ++i) {
      const double t = i / 12.0;
      if (!spot_ok(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t, margin)) return false;
    }
    return true;
  };

  srf::Json episode_meta = srf::Json::object();  // --pick-only: 이 회차 대상 자리 (분포 표)
  // 점에서 가장 가까운 벽 · 상자 · 수거함 바깥면까지 (m) 와 그 종류
  const auto surface = [&](double x, double y) {
    std::pair<double, const char*> best{world.layout().wall_clearance(x, y), "wall"};
    for (const auto& o : world.obstacles())
      if (const double d = o.distance(x, y); d < best.first) best = {d, "box"};
    for (const auto& b : world.layout().bins) {
      const auto r = b.inner();
      const double d = std::hypot(std::max({r.min_x - b.wall - x, 0.0, x - r.max_x - b.wall}), std::max({r.min_y - b.wall - y, 0.0, y - r.max_y - b.wall}));
      if (d < best.first) best = {d, "bin"};
    }
    return best;
  };
  // 물체 (가운데 x,y) 바깥면 → 가장 가까운 면: 누운 것은 긴 축 위 다섯 점, 굵기는 반지름으로
  const auto item_gap = [&](const RecyclableItem& it, double x, double y) {
    const double half = it.lying ? it.length / 2 : 0.0;
    std::pair<double, const char*> best{1e9, ""};
    for (int i = -2; i <= 2; ++i)
      if (const auto s = surface(x + std::cos(it.pose.theta) * half * i / 2, y + std::sin(it.pose.theta) * half * i / 2); s.first < best.first) best = s;
    best.first -= it.diameter / 2;
    return best;
  };
  // 물체 가운데에서 가장 가까운 면 쪽 방향 (월드, rad): 면까지 거리의 기울기 반대
  const auto wall_dir = [&](double x, double y) {
    constexpr double h = 0.005;
    return std::atan2(surface(x, y - h).first - surface(x, y + h).first, surface(x - h, y).first - surface(x + h, y).first);
  };
  // 한 회차 실행 + 기록: lock on 을 넘겨받은 자리에서 대상에 다가가 집어 들고 흔들어 본다. 반환: 성공 여부
  const auto run_episode = [&](const RecyclableItem& item, const std::string& instruction, bool dart) -> bool {
    char name[64];
    std::snprintf(name, sizeof(name), "%06d", written + 1);
    const auto dir = std::filesystem::path(out_dir) / "episodes" / name;
    std::ofstream steps;  // --eval: 열지 않는다 (쓰기는 아무 일도 안 한다)
    if (!eval_only) {
      for (const char* sub : {"rgb", pick_only ? "depth_aligned" : "depth"}) std::filesystem::create_directories(dir / sub);
      steps.open(dir / "steps.jsonl");
    }
    int recorded = 0;
    std::array<double, 6> close_tcp{};  // 쥐기 시작할 때 손끝 · 물체 (base_link) — 조교 시험 진단
    bool close_seen = false;

    enum class Phase { Reach, Approach, Pregrasp, Descend, Close, Lift, Shake, Carry, Done };
    // 팔 뻗기 → (뻗은 채) 다가가기 → 위 → 내리기 → 쥐기 → 들기 → 흔들기 → 뻗은 자세
    Phase phase = pick_only ? Phase::Pregrasp : Phase::Reach;  // pick-only: 미션 집기는 시작 자세에서 바로 위로
    const char* phase_names[] = {"reach", "approach", "pregrasp", "descend", "close", "lift", "shake", "carry", "done"};
    std::array<double, 4> goal = teacher.ready;
    std::array<double, 4> reach = teacher.ready;  // 앞으로 뻗은 자세 (첫 관측에서 IK)
    bool reach_ready = false;
    std::array<double, 4> lifted{};  // 들어 올린 자세 (흔들기의 가운데)
    int shake = 0;                   // 흔든 횟수 (한쪽 끝에 닿을 때마다 1)
    // 회차마다 관절 최대 변화량을 다르게 (teacher.json 은 0.25 s 당 값 → 이 주기로 환산)
    const double joint_step =
        (teacher.joint_step_min + u(rng) * (teacher.joint_step_max - teacher.joint_step_min)) * kActionPeriod / 0.25;
    double grip_goal = pick.grip_open;
    // 엔진 MoveIt 한 번은 궤적 시간 + 0.5 s (joint_trajectory_controller goal_time_tolerance) 에 끝난다 — 팔이 닿았는지는 안 본다
    const std::size_t kGoalWait = static_cast<std::size_t>(std::lround(0.5 / kActionPeriod));
    std::optional<Move> move;          // pick-only: 이 단계의 MoveIt 궤적 (단계에 들어설 때 지금 관절에서 한 번 계획 — 미션 arm_to 처럼)
    std::size_t move_i = 0;            // 그 궤적에서 다음에 낼 칸
    std::array<double, 4> grasp_at{};  // pick-only: 쥘 자리 (x, y, z base_link) · 손목 선호 각 — 미션처럼 처음 한 번 잰다
    bool held_after_close = false;
    std::string reason = "timeout";
    std::string fail_phase;  // stuck·ik 로 끝났을 때 어느 phase 에서였나 (teacher 점검용)
    bool success = false;
    // 팔이 닿는 자리를 찾아 선다: 기본 standoff 에서 IK 가 안 풀리면 앞뒤로 2 cm 씩 옮겨 가며 풀리는 자리를 고른다
    double chosen_standoff = -1.0;
    int align_mode = -1;
    int align_side = -1, pending_side = -1;  // 누운 물체 정렬: 0 = 축 방향, 1 = 반대 방향 (한 번 정하면 유지)
    bool progress_reset = false;  // 단계가 바뀐 스텝: 이번 스텝 진행도는 옛 목표 기준이라 버린다
    int stuck = 0;
    double last_progress = 1e9;
    Phase last_phase = phase;
    std::array<double, 3> grasp{};  // 닫기 시작할 때의 물체 위치 (들어 올리면 물체가 손과 같이 움직인다)
    const auto descend_ik = [&](double x, double y, double z, const std::array<double, 4>& seed) { return descend_ik_for(x, y, z, item.lying, seed); };
    srf::Json summary_extra = srf::Json::object();  // --vla 진단 (episodes.jsonl 의 vla)
    std::vector<srf_recycling_ws::VlaAction> vla_chunk;  // --vla: 받은 행동 묶음
    srf::Json vla_chunk_json = srf::Json::array();     // 그 묶음 (기록용)
    std::vector<double> vla_sent_state;                // 마지막 요청에 보낸 상태 9
    int vla_asked_at = -1;                              // 마지막 요청을 보낸 걸음
    std::size_t vla_used = 2;
    // 진단 (왜 못 집었나): 닫기 명령 횟수 · 그리퍼가 가장 닫힌 값 · 처음 닫을 때 손끝 − 물체 (base_link) · 회차 동안 손끝과 물체 가장 가까운 거리 · 손가락이 닿았나
    int vla_close_cmds = 0;
    double vla_min_grip = 1.0, vla_min_dist = 1e9;
    std::optional<std::array<double, 3>> vla_close_off;
    bool vla_touched = false;
    int vla_requests = 0;
    double vla_ms = 0.0;

    for (int k = 0; k < max_steps && phase != Phase::Done; ++k) {
      // ---- 관측 (행동 전) ----
      const auto status = opencr.arm_status();
      const Base base(robot->pose);
      const double wheel_l = opencr.left_velocity(), wheel_r = opencr.right_velocity();
      const double odom_v = WafflePiArm::kWheelRadius * (wheel_l + wheel_r) / 2;
      const double odom_w = WafflePiArm::kWheelRadius * (wheel_r - wheel_l) / WafflePiArm::kWheelSeparation;
      const auto scan = robot->state().scan_ranges;
      double front = 0.0;
      if (!scan.empty()) {
        front = 1e9;
        const int n = static_cast<int>(scan.size());
        for (int b = -n / 18; b <= n / 18; ++b) {  // 앞 ±20°
          const float r = scan[static_cast<std::size_t>((b + n) % n)];
          if (std::isfinite(r) && r > 0.0F) front = std::min(front, static_cast<double>(r));
        }
      }
      const std::array<double, 4> q4{status.position[0], status.position[1], status.position[2], status.position[3]};
      const auto tcp = chain->tcp(q4);
      const auto item_local = base.local(item.pose.x, item.pose.y);
      const double item_center = std::max(0.02, item.z + item.height / 2) - kBaseLinkZ;
      const std::array<double, 3> target_truth{item_local[0], item_local[1], item_center};
      // 쥘 자리 (조교만): 누운 PET 은 몸통 가운데 — 병 가운데는 몸통 끝 · 어깨 쪽이라 쥐고 흔들면 빠졌다. theta = 바닥 → 뚜껑 방향
      const double grip_shift = item.lying && item.category == Category::Pet ? teacher.pet_lying_shift : 0.0;
      const auto grip_local = base.local(item.pose.x - grip_shift * std::cos(item.pose.theta), item.pose.y - grip_shift * std::sin(item.pose.theta));

      char rgb_name[32], depth_name[32];
      std::snprintf(rgb_name, sizeof(rgb_name), "rgb/%04d.jpg", k);
      std::snprintf(depth_name, sizeof(depth_name), pick_only ? "depth_aligned/%04d.png" : "depth/%04d.png", k);
      if (const auto color = camera.snapshot_color()) {
        QImage image(color->data.data(), static_cast<int>(color->width), static_cast<int>(color->height),
                     static_cast<int>(color->step), QImage::Format_RGB888);
        image.save(QString::fromStdString((dir / rgb_name).string()), "JPG", 90);
        if (view && view_image != nullptr) {
          view_image->setPixmap(QPixmap::fromImage(image).scaled(
              view_image->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
          view_window.setWindowTitle(QString("VLA teacher — %1 · step %2").arg(QString(name)).arg(k));
        }
      }
      if (const auto depth = camera.snapshot_depth(); depth && pick_only) {
        if (static_cast<int>(depth->width) == depth_k.width && static_cast<int>(depth->height) == depth_k.height) {
          std::vector<std::uint16_t> mm(static_cast<std::size_t>(depth_k.width) * static_cast<std::size_t>(depth_k.height));
          for (int y = 0; y < depth_k.height; ++y)
            std::memcpy(mm.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(depth_k.width), depth->data.data() + static_cast<std::size_t>(y) * depth->step,
                        static_cast<std::size_t>(depth_k.width) * 2);
          const auto aligned = srf_recycling_ws::align_depth_to_color(mm, depth_k, color_k, color_from_depth);
          QImage(reinterpret_cast<const uchar*>(aligned.data()), color_k.width, color_k.height, color_k.width * 2, QImage::Format_Grayscale16)
              .save(QString::fromStdString((dir / depth_name).string()), "PNG");
        }
      } else if (depth) {
        QImage(depth->data.data(), static_cast<int>(depth->width), static_cast<int>(depth->height),
               static_cast<int>(depth->step), QImage::Format_Grayscale16)
            .save(QString::fromStdString((dir / depth_name).string()), "PNG");
      }

      // ---- VLA 행동 (--vla): 엔진 vla_pilot 과 같이 — 상태 9 (관절 4 · 그리퍼 · 그리퍼 전류 · 대상 xyz base_link), 영상 RealSense RGB · 컬러에 맞춘 깊이 (학습과 같다),
      //   행동 묶음에서 2 칸 쓰면 다시 묻는다. done (8 번째) 이 서면 끝 ----
      if (!vla_url.empty()) {
        if (vla_used >= 2 || vla_used >= vla_chunk.size()) {
          const auto color = camera.snapshot_color();
          const auto depth = camera.snapshot_depth();
          if (!color || !depth) {
            reason = "vla_no_image";
            phase = Phase::Done;
            continue;
          }
          srf::msgs::Image c;
          c.width = color->width, c.height = color->height, c.encoding = "rgb8", c.step = color->step, c.data = color->data;
          std::vector<std::uint16_t> mm(static_cast<std::size_t>(depth_k.width) * static_cast<std::size_t>(depth_k.height));
          for (int y = 0; y < depth_k.height; ++y)
            std::memcpy(mm.data() + static_cast<std::size_t>(y) * static_cast<std::size_t>(depth_k.width), depth->data.data() + static_cast<std::size_t>(y) * depth->step,
                        static_cast<std::size_t>(depth_k.width) * 2);
          const auto aligned = srf_recycling_ws::align_depth_to_color(mm, depth_k, color_k, color_from_depth);
          srf::msgs::Image d;
          d.width = static_cast<std::uint32_t>(color_k.width), d.height = static_cast<std::uint32_t>(color_k.height), d.encoding = "16UC1", d.step = d.width * 2;
          d.data.resize(aligned.size() * 2);
          std::memcpy(d.data.data(), aligned.data(), d.data.size());
          std::vector<double> state(status.position.begin(), status.position.begin() + 5);
          state.push_back(status.current[4]);
          state.insert(state.end(), target_truth.begin(), target_truth.end());
          vla_sent_state = state;
          vla_asked_at = k;
          const auto req = srf_recycling_ws::vla_request(task_override.empty() ? instruction : task_override, state, c, d);
          const auto t0 = std::chrono::steady_clock::now();
          const auto response = srf::http::post(vla_url, req.content_type, req.body, 10.0);
          vla_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count(), ++vla_requests;
          std::string error;
          const auto actions = srf_recycling_ws::parse_vla_reply(response.body, error);
          if (!actions) {
            reason = "vla_error";
            fail_phase = error;
            phase = Phase::Done;
            continue;
          }
          vla_chunk = *actions, vla_used = 0;
          vla_chunk_json = srf::Json::array();
          for (const auto& row : vla_chunk) vla_chunk_json.push(numbers(row.data(), row.size()));
        }
        const auto& act = vla_chunk[vla_used++];
        {
          const double dx = tcp.x - target_truth[0], dy = tcp.y - target_truth[1], dz = tcp.z - target_truth[2];
          vla_min_dist = std::min(vla_min_dist, std::sqrt(dx * dx + dy * dy + dz * dz));
          vla_min_grip = std::min(vla_min_grip, status.position[4]);
          vla_touched = vla_touched || status.current[4] > 0.5;
          if (act[6] < 0.0) {
            ++vla_close_cmds;
            if (!vla_close_off) vla_close_off = std::array<double, 3>{dx, dy, dz};
          }
        }
        Action run{};
        run.joints = {act[2], act[3], act[4], act[5]};
        run.gripper = act[6];
        {  // 걸음마다 다 남긴다 (원인 분석, 사용자 2026-12-14): 영상 이름 · 보낸 것 · 받은 것 · 실제 상태 · 진실값
          srf::Json line = srf::Json::object();
          line["step"] = k;
          line["time"] = world.time();
          line["rgb"] = rgb_name;
          line["depth_aligned"] = depth_name;
          srf::Json& sent = line["vla_sent"];
          sent["task"] = task_override.empty() ? instruction : task_override;
          sent["state"] = numbers(vla_sent_state.data(), vla_sent_state.size());
          sent["asked_at_step"] = vla_asked_at;
          srf::Json& got = line["vla_got"];
          got["chunk"] = vla_chunk_json;
          got["index"] = static_cast<std::int64_t>(vla_used - 1);
          got["action"] = numbers(act.data(), act.size());
          got["done"] = act[7];
          srf::Json& st = line["state"];
          st["arm"]["position"] = numbers(status.position.data(), 5);
          st["arm"]["velocity"] = numbers(status.velocity.data(), 5);
          st["arm"]["current"] = numbers(status.current.data(), 5);
          st["tcp"] = numbers(std::array<double, 3>{tcp.x, tcp.y, tcp.z}.data(), 3);
          srf::Json& tr = line["truth"];
          tr["target_xyz"] = numbers(target_truth.data(), 3);
          tr["item"] = numbers(std::array<double, 4>{item.pose.x, item.pose.y, item.z, item.pose.theta}.data(), 4);
          tr["lying"] = item.lying;
          tr["holding"] = robot->holding();
          tr["blocked"] = robot->arm_blocked_by();
          tr["tcp_minus_target_cm"] = numbers(std::array<double, 3>{(tcp.x - target_truth[0]) * 100, (tcp.y - target_truth[1]) * 100, (tcp.z - target_truth[2]) * 100}.data(), 3);
          steps << line.dump() << "\n";
        }
        execute(run);
        ++recorded;
        if (act[7] > 0.5) {
          reason = "vla_done";
          phase = Phase::Done;
        }
        continue;
      }

      // ---- 조교 행동 (진실값, 닫힌 루프) ----
      Action a;
      a.gripper = grip_goal;
      if (!pick_only && chosen_standoff < 0.0 && reach_ready) {
        bool found = false;
        // 경계에 걸친 자리는 서는 위치가 조금만 틀려도 IK 가 안 풀린다 → 앞뒤 ±2 cm · 좌우 ±2 cm 를 다 풀 수 있는 자리를 먼저 찾고, 없으면 중앙만 풀리는 자리
        for (int pass = 0; pass < 2 && !found; ++pass) {
          for (const double offset : {0.0, -0.02, 0.02, -0.04, 0.04, -0.06, 0.06, -0.08, 0.08, -0.10}) {
            const double s = teacher.standoff_pick + offset;
            const double z = grasp_height(item);
            bool ok = true;
            for (const double dx : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
              for (const double dy : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
                ok = ok && graspable(s + dx, dy, z, item.lying, reach);
              }
            }
            if (ok) {
              chosen_standoff = s;
              found = true;
              break;
            }
          }
        }
        if (!found) {
          reason = "unreachable";
          phase = Phase::Done;
        }
      }
      const double standoff = chosen_standoff > 0.0 ? chosen_standoff : teacher.standoff_pick;
      const double tx = item_local[0], ty = item_local[1];
      if (!reach_ready) {
        if (!pick_only)
          if (const auto q = expert.ik(teacher.reach_x, 0.0, teacher.reach_z, teacher.reach_pitch, q4)) reach = *q;
        reach_ready = true;
      }
      double align_metric = -1.0;  // 누운 물품 정렬 진행도 (stuck 판정용)
      std::array<double, 4> move_target{commanded[0], commanded[1], commanded[2], commanded[3]};
      if (pick_only && phase != Phase::Done) {
        // 미션 MoveIt 집기 (skill_pick_depth 의 스크립트 집기): 위 (z + pre_grasp_m) 로 열고 arm_fast → 내리기 arm_sweep → 관절 그대로 닫기 arm_fast ·
        //   0.5 s → 쥔 채 위로 arm_sweep × 0.5. 들고 가는 자세는 미션 몫 (VLA 는 쥐면 멈춘다) — 든 자리에서 끝
        if (!move) {
          if (phase == Phase::Pregrasp) grasp_at = mission_grasp(item, tx, ty);
          if (phase == Phase::Close) {
            move = Move{q4, {q4}};
          } else {
            const double speed = phase == Phase::Pregrasp ? pick.arm_fast : phase == Phase::Descend ? pick.arm_sweep : pick.arm_sweep * 0.5;
            move = plan_move(grasp_at[0], grasp_at[1], grasp_at[2] + (phase == Phase::Descend ? 0.0 : pick.pre_grasp_m), grasp_at[3], speed, q4);
          }
          move_i = 0;
          if (!move) {
            reason = "ik";
            fail_phase = phase_names[static_cast<int>(phase)];
            phase = Phase::Done;
          }
        }
        if (move) {
          goal = move->goal;
          move_target = move->path[std::min(move_i, move->path.size() - 1)];
          ++move_i;
          if (phase == Phase::Pregrasp) grip_goal = pick.grip_open;
          if (phase == Phase::Close) grip_goal = pick.grip_closed;  // 들기는 목표 없음 (-1) = 닫힘 그대로
          a.gripper = grip_goal;
          if (phase == Phase::Close) {
            if (!close_seen) close_tcp = {tcp.x, tcp.y, tcp.z, target_truth[0], target_truth[1], target_truth[2]}, close_seen = true;
            if (move_i >= move->path.size() + 2 * kGoalWait) {  // 닫는 궤적 (제자리) 이 끝나고 + 0.5 s 기다림 (손가락이 꽉 문 뒤 든다)
              held_after_close = robot->holding();
              phase = Phase::Lift;
              move.reset();
            }
          } else if (move_i >= move->path.size() + kGoalWait) {
            if (phase == Phase::Lift) {
              lifted = goal;
              success = robot->holding();
              reason = success ? "ok" : held_after_close ? "lost_on_lift" : "missed";
              phase = Phase::Done;
            } else {
              phase = phase == Phase::Pregrasp ? Phase::Descend : Phase::Close;
            }
            move.reset();
          }
        }
      }
      if (!pick_only) switch (phase) {
        case Phase::Reach:
          goal = reach;
          a.v = a.w = 0.0;
          if (reached(status.position, reach, grip_goal, teacher.ready_tol)) phase = pick_only ? Phase::Pregrasp : Phase::Approach;  // pick-only: 몸은 서 있다
          break;
        case Phase::Approach: {
          goal = reach;
          if (item.lying) {
            // 누운 물품: 긴 축과 나란한 방향으로 서서 (손가락이 닫히는 방향 = 지름) 팔을 뻗는다.
            // 축 방향 두 쪽 중 가까운 쪽 standoff 지점 G 로 가서 제자리에서 축 방향으로 돈다.
            const double axis = item.pose.theta - std::atan2(base.s, base.c);
            double e = 0.0, gx = 0.0, gy = 0.0, gd = 1e9;
            // 축 방향 두 쪽 중 한 쪽을 처음에 정해 끝까지 쓴다 (매 스텝 가까운 쪽을 다시 고르면 두 쪽 사이를 오가며 못 모인다)
            for (int side = 0; side < 2; ++side) {
              if (align_side >= 0 && align_side != side) continue;
              const double ang = side == 0 ? axis : axis + kPi;
              const double x = item_local[0] - standoff * std::cos(ang), y = item_local[1] - standoff * std::sin(ang);
              const double wx = base.x + base.c * x - base.s * y, wy = base.y + base.s * x + base.c * y;  // 월드 좌표
              // 벽·상자에 막힌 쪽은 처음 고를 때만 거른다 (다가가는 중에 매 스텝 다시 재면 지나가는 길목에서 잠깐 걸려 포기했다 — 진짜 막힘은 stuck 이 잡는다)
              if (align_side < 0 && (!spot_ok(wx, wy, 0.2) || !path_ok(base.x, base.y, wx, wy, 0.14))) continue;
              if (std::hypot(x, y) < gd) {
                gd = std::hypot(x, y);
                gx = x;
                gy = y;
                e = wrap(ang);
                pending_side = side;
              }
            }
            if (align_side < 0 && gd < 1e8) align_side = pending_side;
            if (gd > 1e8) {  // 두 쪽 모두 막혔다
              reason = "blocked";
              fail_phase = "approach";
              phase = Phase::Done;
              break;
            }
            const int mode = gd > teacher.align_tol_pos ? 0 : 1;  // 0 = G 로 가는 중, 1 = G 에서 제자리로 도는 중
            align_metric = mode == 0 ? gd : std::abs(e);
            if (mode != align_mode) {
              align_mode = mode;
              progress_reset = true;  // 진행도의 기준이 바뀌었다
            }
            // 물체를 밀지 않게: G 가 물체 너머에 있으면 물체 둘레 (반지름 0.38 m) 를 돌아 G 쪽으로 간 다음 들어간다
            const double phi_r = std::atan2(-item_local[1], -item_local[0]);  // 물체에서 본 로봇 방향
            const double phi_g = std::atan2(gy - item_local[1], gx - item_local[0]);  // 물체에서 본 G 방향
            const double dphi = wrap(phi_g - phi_r);
            double wx = gx, wy = gy;
            if (std::abs(dphi) > 0.35) {
              const double phi = phi_r + clampd(dphi, -0.6, 0.6);
              wx = item_local[0] + 0.38 * std::cos(phi);
              wy = item_local[1] + 0.38 * std::sin(phi);
            }
            if (mode == 0) align_metric = gd + 0.3 * std::abs(dphi);
            const double to_g = std::atan2(wy, wx);
            if (gd > teacher.align_tol_pos) {
              a.w = clampd(teacher.base_w_gain * to_g, -teacher.base_max_w, teacher.base_max_w);
              a.v = std::abs(to_g) < teacher.base_align_angle ? clampd(teacher.base_v_gain * std::hypot(wx, wy), 0.02, teacher.base_max_v) : 0.0;
            } else {
              a.w = clampd(teacher.base_w_gain * e, -teacher.base_max_w, teacher.base_max_w);
              a.v = 0.0;
            }
            if (gd <= teacher.align_tol_pos && std::abs(e) < teacher.align_tol_yaw &&
                reached(status.position, reach, grip_goal, teacher.ready_tol)) {
              a.v = a.w = 0.0;
              phase = Phase::Pregrasp;
            }
            break;
          }
          const double bearing = std::atan2(ty, tx + teacher.shoulder_offset);  // 팔 어깨 기준
          a.w = clampd(teacher.base_w_gain * bearing, -teacher.base_max_w, teacher.base_max_w);
          a.v = std::abs(bearing) < teacher.base_align_angle
                    ? clampd(teacher.base_v_gain * (tx - standoff), teacher.base_min_v, teacher.base_max_v)
                    : 0.0;
          if (std::abs(tx - standoff) < teacher.approach_tol_x && std::abs(ty) < teacher.approach_tol_y &&
              reached(status.position, reach, grip_goal, teacher.ready_tol)) {
            a.v = a.w = 0.0;
            phase = Phase::Pregrasp;
          }
          break;
        }
        case Phase::Pregrasp:
        case Phase::Descend:
        case Phase::Lift: {
          const double dz = phase == Phase::Pregrasp ? teacher.pregrasp_dz
                                                        : phase == Phase::Descend ? (item.lying ? teacher.descend_dz_lying : teacher.descend_dz)
                                                                                  : teacher.lift_dz;
          const double pitch = pitch_of(phase == Phase::Pregrasp ? 0 : phase == Phase::Descend ? 1 : 2, item.lying);
          if (phase != Phase::Lift) grasp = {grip_local[0], grip_local[1], grasp_height(item)};
          const auto q = phase == Phase::Descend ? descend_ik(grasp[0], grasp[1], grasp[2], q4)
                         : phase == Phase::Lift  ? lift_ik(grasp[0], grasp[1], grasp[2], q4)
                                                 : expert.ik(grasp[0], grasp[1], grasp[2] + dz, pitch, q4);
          if (!q) {
            reason = "ik";
            fail_phase = phase_names[static_cast<int>(phase)];
            phase = Phase::Done;
            break;
          }
          goal = *q;
          if (reached(status.position, goal, grip_goal)) {
            if (phase == Phase::Lift) lifted = goal;
            phase = phase == Phase::Pregrasp ? Phase::Descend : phase == Phase::Descend ? Phase::Close : Phase::Shake;
          }
          break;
        }
        case Phase::Shake: {
          // 들어 올린 자리에서 joint1 을 좌우로 → 놓쳤으면 여기서 떨어진다
          goal = lifted;
          goal[0] += (shake % 2 == 0 ? 1.0 : -1.0) * teacher.shake_amp;
          if (reached(status.position, goal, grip_goal)) {
            ++shake;
            last_progress = 1e9;  // 목표가 반대쪽으로 바뀐다 → 진행을 다시 잰다
            stuck = 0;
          }
          if (shake >= 2 * teacher.shake_count) {
            goal = lifted;
            if (!robot->holding()) {
              reason = "lost_on_shake";
              phase = Phase::Done;
            } else {
              phase = Phase::Carry;
            }
          }
          break;
        }
        case Phase::Close:
          if (!close_seen) close_tcp = {tcp.x, tcp.y, tcp.z, target_truth[0], target_truth[1], target_truth[2]}, close_seen = true;
          // 실기 그리퍼처럼 판정: 물체를 누르면 전류가 한도 (~0.6 A) 에 붙고, 빈손으로 끝까지 닫히면 위치 0
          grip_goal = pick.grip_closed;
          a.gripper = grip_goal;
          if (status.current[4] > 0.5 && robot->holding()) {
            phase = Phase::Lift;
          } else if (status.position[4] < 0.001) {
            reason = "missed";
            phase = Phase::Done;
          }
          break;
        case Phase::Carry:
          // 앞으로 뻗은 자세로 끝낸다 (접고 회수통으로 가는 것은 미션 코드 몫)
          goal = pick_only ? lifted : reach;  // pick-only: 든 자리에서 끝 (접고 가는 것은 미션 몫)
          if (reached(status.position, goal, grip_goal)) {
            success = robot->holding();
            reason = success ? "ok" : "lost";
            phase = Phase::Done;
          }
          break;
        case Phase::Done: break;
      }
      // 진행이 없으면 (충돌로 막힘 등) 실패. 단계가 바뀌면 다시 잰다.
      if (phase != last_phase) {
        last_phase = phase;
        last_progress = 1e9;
        stuck = 0;
      }
      double progress = phase == Phase::Approach ? (align_metric >= 0 ? align_metric : std::abs(tx - standoff) + std::abs(ty)) : 0.0;
      for (std::size_t i = 0; i < 4; ++i) progress += std::abs(status.position[i] - goal[i]);
      progress += std::abs(status.position[4] - grip_goal) * 10;
      if (progress_reset) {
        progress_reset = false;
        last_progress = 1e9;
        stuck = 0;
      } else {
        stuck = progress < last_progress - kStuckProgress ? 0 : stuck + 1;
        last_progress = std::min(last_progress, progress);
      }
      if (stuck > kStuckSteps && phase != Phase::Done) {
        reason = "stuck";
        fail_phase = phase_names[static_cast<int>(phase)];
        if (std::getenv("VLA_DEBUG")) std::fprintf(stderr, "[stuck] %s phase=%s progress=%.3f last=%.3f k=%d\n", name, fail_phase.c_str(), progress, last_progress, k);
        if (std::getenv("VLA_DEBUG")) std::fprintf(stderr, "   pos=%.3f,%.3f,%.3f,%.3f,%.4f goal=%.3f,%.3f,%.3f,%.3f grip_goal=%.4f current=%.2f holding=%d blocked=%s\n", status.position[0], status.position[1], status.position[2], status.position[3], status.position[4], goal[0], goal[1], goal[2], goal[3], grip_goal, status.current[4], robot->holding() ? 1 : 0, robot->arm_blocked_by().c_str());
        phase = Phase::Done;
      }
      if (phase == Phase::Done) a.v = a.w = 0.0;
      // 지난 명령에서 한 걸음 (재 위치에서 걸으면 중력 처짐 ~0.035 rad 가 걸음보다 클 때 팔이 목표 반대로 계속 흘러내렸다 — stuck 의 대부분)
      a.joints = {commanded[0], commanded[1], commanded[2], commanded[3]};
      if (pick_only) a.joints = move_target;  // MoveIt 궤적 그대로
      else step_toward(a.joints, goal, joint_step);

      // ---- 기록 (state = 로봇이 실기에서도 아는 값, truth = 시뮬만 아는 값 — 학습 입력에 쓰지 않는다) ----
      const double ee[5] = {tcp.x, tcp.y, tcp.z, chain->pitch_down(q4), chain->tool_yaw(q4)};
      const double robot_pose[3] = {robot->pose.x, robot->pose.y, robot->pose.theta};
      srf::Json line = srf::Json::object();
      line["step"] = k;
      line["time"] = world.time();
      line["phase"] = phase_names[static_cast<int>(phase)];
      line["rgb"] = rgb_name;
      line[pick_only ? "depth_aligned" : "depth"] = depth_name;
      srf::Json& state = line["state"];
      state["odom"]["v"] = odom_v;
      state["odom"]["w"] = odom_w;
      state["wheels"]["left"] = wheel_l;
      state["wheels"]["right"] = wheel_r;
      state["arm"]["position"] = numbers(status.position.data(), 5);
      state["arm"]["velocity"] = numbers(status.velocity.data(), 5);
      state["arm"]["current"] = numbers(status.current.data(), 5);
      state["ee"] = numbers(ee, 5);
      state["scan_front_min"] = front;
      srf::Json& truth = line["truth"];
      truth["target_xyz"] = numbers(target_truth.data(), 3);
      truth["holding"] = robot->holding();
      truth["blocked"] = robot->arm_blocked_by();
      truth["robot"] = numbers(robot_pose, 3);
      srf::Json& action = line["action"];
      action["v"] = a.v;
      action["w"] = a.w;
      action["joints"] = numbers(a.joints.data(), 4);
      action["gripper"] = a.gripper;
      action["done"] = phase == Phase::Done;
      steps << line.dump() << "\n";
      ++recorded;

      if (view && view_info != nullptr) {
        view_info->setText(QString("episode %1  step %2/%3  phase %4\n"
                                   "v=%5  w=%6  grip=%7  holding=%8")
                               .arg(QString(name))
                               .arg(k)
                               .arg(max_steps)
                               .arg(phase_names[static_cast<int>(phase)])
                               .arg(a.v, 0, 'f', 3)
                               .arg(a.w, 0, 'f', 3)
                               .arg(a.gripper, 0, 'f', 4)
                               .arg(robot->holding() ? "yes" : "no"));
        application.processEvents();
      }

      // ---- 실행 (DART: 잡음 섞은 행동을 실행, 라벨은 위의 깨끗한 행동) ----
      Action run = a;
      if (dart && u(rng) < 0.3 * kActionPeriod / 0.25) {  // 가끔 틀어지게 (0.25 s 에 30 % 꼴. 매 스텝이면 목표에 끝내 못 닿는다)
        const double dv = gauss(rng) * 0.01, dw = gauss(rng) * 0.06;
        if (!pick_only) run.v += dv, run.w += dw;  // pick-only: 바퀴는 늘 0
        for (auto& j : run.joints) j += gauss(rng) * 0.03;
      }
      execute(run);
    }
    if (pick_only && success && vla_url.empty()) {  // 쥠 시험 (기록 안 함 — 시범은 든 자리에서 끝): 든 자리에서 joint1 을 ±shake_amp 로 흔들어 놓치면 실패
      for (int s = 0; s < 2 * teacher.shake_count; ++s) {
        std::array<double, 4> g = lifted;
        g[0] += (s % 2 == 0 ? 1.0 : -1.0) * teacher.shake_amp;
        for (int t = 0; t < kStuckSteps && !reached(opencr.arm_status().position, g, -1.0); ++t) {
          Action shake_step{};
          shake_step.joints = {commanded[0], commanded[1], commanded[2], commanded[3]};
          step_toward(shake_step.joints, g, 0.35 * pick.arm_sweep * 0.5 * kActionPeriod);
          shake_step.gripper = pick.grip_closed;
          execute(shake_step);
        }
      }
      if (!robot->holding()) success = false, reason = "lost_on_shake";
    }
    if (!vla_url.empty()) {  // VLA: 끝났을 때 쥐고 있고 물체가 바닥에서 떠 있으면 성공
      success = robot->holding() && item.z > 0.03;
      if (success) reason = "ok";
      else if (reason == "vla_done" || reason == "timeout") reason = robot->holding() ? "vla_not_lifted" : (reason == "vla_done" ? "vla_done_empty" : "vla_timeout_empty");
      std::fprintf(stderr, "[vla] %s %s %s → %s (요청 %d 번 · 평균 %.0f ms · 행동 %d 칸)\n", name, srf_recycling_ws::sim::category_name(item.category), item.lying ? "누움" : "섬",
                   reason.c_str(), vla_requests, vla_requests ? vla_ms / vla_requests : 0.0, recorded);
      std::fprintf(stderr, "[vla]    닫기 명령 %d 칸 · 그리퍼 가장 닫힘 %.1f mm · 손가락 닿음 %s · 손끝-물체 가장 가까이 %.1f cm", vla_close_cmds, vla_min_grip * 1000, vla_touched ? "예" : "아니오",
                   vla_min_dist * 100);
      if (vla_close_off) std::fprintf(stderr, " · 처음 닫을 때 손끝-물체 앞뒤 %+.1f 좌우 %+.1f 높이 %+.1f cm", (*vla_close_off)[0] * 100, (*vla_close_off)[1] * 100, (*vla_close_off)[2] * 100);
      std::fprintf(stderr, "\n");
      summary_extra["close_cmds"] = vla_close_cmds;
      summary_extra["min_grip_mm"] = vla_min_grip * 1000;
      summary_extra["touched"] = vla_touched;
      summary_extra["min_dist_cm"] = vla_min_dist * 100;
      if (vla_close_off) summary_extra["close_off_cm"] = numbers(std::array<double, 3>{(*vla_close_off)[0] * 100, (*vla_close_off)[1] * 100, (*vla_close_off)[2] * 100}.data(), 3);
    }
    if (eval_only && success && vla_url.empty()) {  // 놓기 (사용자 2026-12-14: 열린 그리퍼에 종이팩이 붙어 따라다녔다): 미션처럼 쥔 채로 오래 들고 다닌 뒤 (--carry-s 초, joint1 을 천천히 좌우)
      //   그리퍼를 열고 1.5 s — 안 떨어지면 실패
      for (int t = 0; t < static_cast<int>(carry_s / kActionPeriod); ++t) {
        Action hold{};
        hold.joints = {lifted[0] + 0.3 * std::sin(t * kActionPeriod * 0.8), lifted[1], lifted[2], lifted[3]};
        hold.gripper = pick.grip_closed;
        execute(hold);
      }
      Action open{};
      open.joints = {commanded[0], commanded[1], commanded[2], commanded[3]};
      open.gripper = pick.grip_open;
      for (int t = 0; t < static_cast<int>(1.5 / kActionPeriod); ++t) execute(open);
      if (robot->holding() || item.z > 0.03) success = false, reason = "stuck_on_release";
    }
    opencr.write(srf::msgs::Twist{});
    ++written;
    successes += success ? 1 : 0;
    srf::Json summary = srf::Json::object();
    summary["episode"] = name;
    summary["instruction"] = instruction;
    summary["category"] = srf_recycling_ws::sim::category_name(item.category);
    summary["variant"] = item.variant;
    summary["lying"] = item.lying;
    summary["success"] = success;
    summary["reason"] = reason;
    summary["dart"] = dart;
    summary["hz"] = 1.0 / kActionPeriod;
    if (!fail_phase.empty()) summary["fail_phase"] = fail_phase;
    summary["steps"] = recorded;
    if (close_seen) summary["close_tcp_item"] = numbers(close_tcp.data(), 6);
    if (pick_only) summary["pick"] = episode_meta;
    if (!vla_url.empty()) summary["vla"] = summary_extra;
    index << summary.dump() << "\n";
    index.flush();
    return success;
  };
  int physics_errors = 0;
  for (int e = 0; written < episodes; ++e) try {
    // ---- 장면 ----
    robot->release_all();
    if (pick_only) {  // 팔을 먼저 접어 둔다 — 지난 회차의 뻗은 팔이 새 자리로 옮긴 뒤 접히며 대상을 쳐 넘어뜨렸다
      set_arm_now({teacher.ready[0], teacher.ready[1], teacher.ready[2], teacher.ready[3], pick.grip_open});
      for (int t = 0; t < 150; ++t) world.step(kDt);
    }
    srf_recycling_ws::sim::SceneConfig scene;
    scene.scene = u(rng) < 0.6 ? srf_recycling_ws::sim::Scene::Normal : srf_recycling_ws::sim::Scene::Multi;
    const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
    scene.target = kinds[std::uniform_int_distribution<std::size_t>(0, 2)(rng)];
    scene.items = 2 + static_cast<int>(u(rng) * 4);
    scene.seed = seed * 7919U + static_cast<std::uint32_t>(e);
    world.randomize(scene);

    const RecyclableItem* target = nullptr;
    for (const auto* item : world.items()) {
      if (item->category == *scene.target && (!target || u(rng) < 0.5)) target = item;
    }
    if (target == nullptr) continue;

    // 로봇이 설 수 있는 자리: 벽·기둥에서 몸 반지름 이상, 박스·수거함·물품 위가 아니다
    const auto free_spot = [&](const srf::msgs::Pose2D& p) {
      if (!spot_ok(p.x, p.y, 0.22)) return false;
      for (const auto& bin : world.layout().bins)
        if (std::hypot(bin.x - p.x, bin.y - p.y) < 0.35) return false;
      for (const auto* item : world.items())
        if ((!pick_only || item != target) && std::hypot(item->pose.x - p.x, item->pose.y - p.y) < 0.2) return false;
      return true;
    };
    // 지시문은 종류만 말한다 ("pick up the can") → 같은 종류가 여럿이면 가장 가까운 것이 대상이어야 화면만 보고 고를 수 있다
    const auto target_is_nearest = [&](const srf::msgs::Pose2D& p) {
      const double d = std::hypot(target->pose.x - p.x, target->pose.y - p.y);
      for (const auto* item : world.items())
        if (item != target && item->category == target->category && std::hypot(item->pose.x - p.x, item->pose.y - p.y) < d + 0.1)
          return false;
      return true;
    };
    bool placed = false;
    if (pick_only) {
      // ---- 일부 회차는 대상을 벽 · 상자 · 수거함 옆 (바깥면 사이 0.3~5 cm) 으로 옮긴다 ----
      if (u(rng) < teacher.pick_wall_ratio) {
        bool moved = false;
        for (int attempt = 0; attempt < 400 && !moved; ++attempt) {
          const double x = u(rng) * world.layout().hall_x, y = u(rng) * world.layout().hall_y;
          if (const double g = item_gap(*target, x, y).first; g < 0.003 || g > 0.05) continue;
          bool clear = true;
          for (const auto* item : world.items())
            if (item != target && std::hypot(item->pose.x - x, item->pose.y - y) < 0.15) clear = false;
          if (clear) moved = world.move_item(target->id, x, y);
        }
        if (!moved) continue;
        for (int t = 0; t < 50; ++t) world.step(kDt);  // 놓인 자리에 가라앉게
      }
      // ---- 로봇: 대상이 팔이 닿는 자리 (IK) 에 오게. 어깨 기준 거리 · 좌우 각 · (누운 것) 긴 축 - 방사 방향 각을 고르게 뽑고 안 닿으면 다시 ----
      const double bmax = teacher.pick_bearing_max * kPi / 180.0, amax = teacher.pick_lying_axis_max * kPi / 180.0;
      const auto at = [&](double x, double y) { return mission_grasp(*target, x, y); };
      for (int attempt = 0; attempt < 400 && !placed; ++attempt) {
        const double r = teacher.pick_r_min + u(rng) * (teacher.pick_r_max - teacher.pick_r_min);
        const double b = (2 * u(rng) - 1) * bmax;
        const double tx = r * std::cos(b) - teacher.shoulder_offset, ty = r * std::sin(b);
        const double axis = target->lying ? (2 * u(rng) - 1) * amax : 0.0;  // 긴 축은 양쪽이 같아 ±90° 면 다다
        const double heading = target->lying ? target->pose.theta - b - axis : (2 * u(rng) - 1) * kPi;
        // 물체가 몸 속이면 안 된다 (누운 것은 긴 축 위 다섯 점). 몸 원통 가운데는 base_link 와 몸 메시 가운데 (−0.064) 사이 — 둘 다 본다
        bool in_body = false;
        const double al = target->pose.theta - heading, half = target->lying ? target->length / 2 : 0.0;
        for (int i = -2; i <= 2; ++i)
          for (const double cx : {0.0, -0.064})
            in_body = in_body || std::hypot(tx + std::cos(al) * half * i / 2 - cx, ty + std::sin(al) * half * i / 2) <
                                     WafflePiArm::kBodyRadius + target->diameter / 2 + 0.01;
        if (in_body) continue;
        const double c = std::cos(heading), s = std::sin(heading);
        const srf::msgs::Pose2D p{target->pose.x - (c * tx - s * ty), target->pose.y - (s * tx + c * ty), wrap(heading)};
        if (!free_spot(p) || !target_is_nearest(p) || !mission_reaches(at(tx, ty))) continue;
        placed = true;
        teleport(p);
        const auto gap = item_gap(*target, target->pose.x, target->pose.y);
        const auto r3 = [](double v) { return std::round(v * 1000) / 1000; };
        episode_meta = srf::Json::object();
        episode_meta["r"] = r3(r);
        episode_meta["bearing_deg"] = std::round(b * 180 / kPi);
        episode_meta["lying"] = target->lying;  // 시작 때 (summary 의 lying 은 끝날 때 — 조교가 넘어뜨리면 바뀐다)
        if (target->lying) episode_meta["axis_deg"] = std::round(std::abs(axis) * 180 / kPi);  // 긴 축과 방사 방향 사이 0~90
        episode_meta["xyz"] = numbers(at(tx, ty).data(), 3);
        episode_meta["gap"] = r3(gap.first);
        episode_meta["near"] = gap.second;
        // 면이 어느 쪽인가: 방사 방향 (어깨 → 물체) 과 물체 → 면 사이 0~180° (0 = 물체 너머, 90 = 옆 — 손가락이 닫히는 쪽)
        episode_meta["wall_deg"] = std::round(std::abs(wrap(wall_dir(target->pose.x, target->pose.y) - (heading + std::atan2(ty, tx + teacher.shoulder_offset)))) * 180 / kPi);
      }
      // 손목 카메라 장착 오차 (렌더만): ±cam_jitter_m · ±cam_jitter_deg
      const double jm = teacher.cam_jitter_m, ja = teacher.cam_jitter_deg * kPi / 180.0;
      camera.set_mount_offset(render::Pose::rpy({jm * (2 * u(rng) - 1), jm * (2 * u(rng) - 1), jm * (2 * u(rng) - 1)},
                                                {ja * (2 * u(rng) - 1), ja * (2 * u(rng) - 1), ja * (2 * u(rng) - 1)}));
    }
    // ---- 로봇: 대상에서 0.45~0.85 m, 방향 ±35° 틀어진 곳 (탐색 · lock on 이 넘겨주는 자리 흉내) ----
    for (int attempt = 0; attempt < 100 && !placed && !pick_only; ++attempt) {
      const double az = u(rng) * 2 * kPi, d = 0.45 + u(rng) * 0.4;
      srf::msgs::Pose2D p{target->pose.x - d * std::cos(az), target->pose.y - d * std::sin(az),
                          wrap(az + (u(rng) - 0.5) * 2 * 0.6)};
      placed = free_spot(p) && target_is_nearest(p) && path_ok(p.x, p.y, target->pose.x, target->pose.y, 0.14);
      if (placed) teleport(p);
    }
    if (!placed) continue;
    // 미션이 lock on 을 넘겨줄 때 팔은 둘러보는 자세 (look_pose = teacher.ready). 접은 자세에서 바로 뻗으면 손가락이 몸에 걸린다
    set_arm_now({teacher.ready[0], teacher.ready[1], teacher.ready[2], teacher.ready[3], pick.grip_open});
    for (int t = 0; t < 150; ++t) world.step(kDt);  // 지난 회차 자세에서 팔이 시작 자세로 가고 카메라 첫 프레임이 나올 때까지

    run_episode(*target, std::string("pick up the ") + category_word(target->category, rng), u(rng) < dart_ratio);
    if (written % 10 == 0) {
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      std::printf("[vla_demos] %d회 (성공 %d) %.1f s/회\n", written, successes, secs / written);
      std::fflush(stdout);
    }
  } catch (const std::runtime_error& error) {  // MuJoCo 가 가끔 던진다 (FactorizeHessian: rank-deficient) → 이 회차는 버리고 다음 장면 (randomize 가 새로 놓는다)
    std::fprintf(stderr, "[vla_demos] 물리 오류 — 회차 버림: %s\n", error.what());
    if (++physics_errors > 50) throw;
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  std::printf("[vla_demos] %d회 (성공 %d) → %s  %.1f s/회\n", written, successes, out_dir.c_str(), secs / std::max(1, written));
  return 0;
}
