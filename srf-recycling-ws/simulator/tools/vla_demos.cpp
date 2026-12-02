// VLA 시범 데이터 생성기 (헤드리스): 시뮬레이터 "조교"가 진실값으로 바퀴·팔·그리퍼·부저를 움직이고,
// 4 Hz 마다 로봇이 실제로 받는 관측(RGB·깊이·모터 상태·odom·라이다)과 조교의 행동을 기록한다.
//
//   srf_recycling_ws_vla_demos --out DIR --episodes 200 --seed 1
//
// - 명령은 실기와 같은 OpenCrDevice(SimulatorOpenCr)로 내리고, 영상은 SimulatorRealSense 로 받는다
//   → 엔진 vla 노드 가 실기에서 받는 값과 같은 형식.
// - 회차: pick (작업 매트에서 대상에 다가가 집어 듦) → 성공하면 이어서 place (해당 바구니 앞으로 옮겨진 뒤
//   다가가 바구니 위에서 놓음). 바구니 앞까지의 이동은 Nav 몫이라 순간이동으로 대신한다.
// - DART: 일부 회차는 실행 행동에 잡음을 넣고 라벨은 조교의 깨끗한 행동 → 틀어졌을 때 되돌아오는 법을 배운다.
// - press: 호출 버튼 패널 앞(Nav 대신 순간이동)에서 다가가 그리퍼를 닫고 버튼을 위에서 눌렀다 뗀다
//   (리필 supply · 비우기 empty). 성공 = 월드가 그 버튼이 눌렸다고 셌다.
// - 출력: DIR/episodes/NNNNNN_pick/{rgb/KKK.jpg, depth/KKK.png, steps.jsonl}, DIR/episodes.jsonl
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
#include "hardwares/realsense/simulator_realsense.hpp"
#include "robot/arm_collision.hpp"
#include "robot/waffle_pi_arm.hpp"
#include "srf/manipulation/arm_chain.hpp"
#include "srf/urdf.hpp"
#include "srf/util/args.hpp"
#include "srf/util/json.hpp"
#include "world/agents.hpp"
#include "world/recycling_world.hpp"

namespace {

using srf_recycling_ws::sim::Category;
using srf_recycling_ws::sim::RecyclableItem;
using srf_recycling_ws::sim::RecyclingWorld;
using srf_recycling_ws::sim::WafflePiArm;

constexpr double kPi = 3.14159265358979323846;
constexpr double kDt = 0.01;          // 시뮬레이션 스텝
constexpr int kTicksPerAction = 25;   // 4 Hz (vla 노드 주기)
constexpr double kActionPeriod = kDt * kTicksPerAction;
constexpr double kGripOpen = 0.019;
constexpr double kGripClose = -0.005;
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
  double arm_speed = 0.0;  // 이 스텝에서 요구한 최대 관절 속도 (rad/s)
  int buzzer = 0;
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

bool reached(const std::array<double, 5>& q, const std::array<double, 4>& goal, double grip, double tol = 0.03) {
  for (std::size_t i = 0; i < 4; ++i)
    if (std::abs(q[i] - goal[i]) > tol) return false;
  return std::abs(q[4] - grip) < 0.002;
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
  double grip_open = kGripOpen;
  double grip_close = kGripClose;
  double standoff_pick = 0.20;
  double standoff_press = 0.24;
  double standoff_place = 0.30;
  double base_max_v = 0.08;
  double base_min_v = -0.06;
  double base_max_w = 0.50;
  double base_v_gain = 1.0;
  double base_w_gain = 2.0;
  double base_align_angle = 0.30;
  double shoulder_offset = 0.08;
  double grasp_min_z_lying = 0.0;  // 누운 물품 (지름이 작아 더 낮게 내려간다)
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
  double descend_pitch = 45.0;
  double lift_dz = 0.12;
  double lift_pitch = 20.0;
  double place_drop_dx = -0.06;
  double place_over_dz = 0.08;
  double place_over_pitch = 45.0;
  double press_above_dz = 0.05;
  double press_dz = -0.003;
  double press_release_dz = 0.06;
  double press_pitch = 45.0;
  // pick 은 먼저 팔을 앞으로 뻗는다: 팔 어깨가 카메라보다 뒤에 있어 접은 채로는 화면 속 물체에 손이 닿지 않는다
  double reach_x = 0.22;      // 뻗은 손끝 (base_link, m)
  double reach_z = 0.16;
  double reach_pitch = 30.0;
  // 들어 올린 뒤 흔들어 본다 (joint1 ±shake_amp 를 shake_count 번) → 그래도 쥐고 있으면 집기 성공
  double shake_amp = 0.18;
  int shake_count = 1;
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
  t.grip_open = num("grip_open", t.grip_open);
  t.grip_close = num("grip_close", t.grip_close);
  t.standoff_pick = num("standoff_pick", t.standoff_pick);
  t.standoff_press = num("standoff_press", t.standoff_press);
  t.standoff_place = num("standoff_place", t.standoff_place);
  t.base_max_v = num("base_max_v", t.base_max_v);
  t.base_min_v = num("base_min_v", t.base_min_v);
  t.base_max_w = num("base_max_w", t.base_max_w);
  t.base_v_gain = num("base_v_gain", t.base_v_gain);
  t.base_w_gain = num("base_w_gain", t.base_w_gain);
  t.base_align_angle = num("base_align_angle", t.base_align_angle);
  t.shoulder_offset = num("shoulder_offset", t.shoulder_offset);
  t.grasp_min_z_lying = num("grasp_min_z_lying", t.grasp_min_z_lying);
  t.grasp_min_z = num("grasp_min_z", t.grasp_min_z);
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
  t.descend_pitch = num("descend_pitch", t.descend_pitch);
  t.lift_dz = num("lift_dz", t.lift_dz);
  t.lift_pitch = num("lift_pitch", t.lift_pitch);
  t.place_drop_dx = num("place_drop_dx", t.place_drop_dx);
  t.place_over_dz = num("place_over_dz", t.place_over_dz);
  t.place_over_pitch = num("place_over_pitch", t.place_over_pitch);
  t.press_above_dz = num("press_above_dz", t.press_above_dz);
  t.press_dz = num("press_dz", t.press_dz);
  t.press_release_dz = num("press_release_dz", t.press_release_dz);
  t.press_pitch = num("press_pitch", t.press_pitch);
  t.reach_x = num("reach_x", t.reach_x);
  t.reach_z = num("reach_z", t.reach_z);
  t.reach_pitch = num("reach_pitch", t.reach_pitch);
  t.shake_amp = num("shake_amp", t.shake_amp);
  t.shake_count = static_cast<int>(num("shake_count", t.shake_count));
  if (const auto& pose = j["ready_pose"]; pose.is_array() && pose.as_array().size() == 4) {
    for (int i = 0; i < 4; ++i) t.ready[i] = pose.as_array()[i].as_double(t.ready[i]);
  }
  std::cout << "[vla_demos] teacher=" << path << " (pick standoff=" << t.standoff_pick
            << " m, joint step=" << t.joint_step_min << "~" << t.joint_step_max << " rad)\n";
  return t;
}

}  // namespace

int main(int argc, char** argv) {
  bool view = false;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--view") view = true;
  }
  if (!view) qputenv("QT_QPA_PLATFORM", "offscreen");
  QApplication application(argc, argv);

  std::string out_dir = "vla_demos";
  int episodes = 20;
  std::uint32_t seed = 1;
  std::uint32_t width = 424, height = 240;
  double dart_ratio = 0.5;
  double press_ratio = 0.2;  // 버튼 누르기 회차 비율
  int max_steps = 140;  // 35초
  std::string teacher_path = "ml/vla/teacher.json";
  const srf::Args args(argc, argv, {"--view"});
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_vla_demos --out DIR [--episodes 20] [--seed 1] [--camera 424x240]\n"
                 "       [--dart 0.5 (잡음 넣는 회차 비율)] [--press 0.2 (버튼 누르기 회차 비율)] [--max-steps 140]\n"
                 "       [--teacher ml/vla/teacher.json (조교 파라미터)] [--view (카메라 창으로 보기)]\n";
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
    press_ratio = args.get("--press", press_ratio);
    max_steps = args.get("--max-steps", max_steps);
    teacher_path = args.get("--teacher", teacher_path);
    view = args.flag("--view");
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

  RecyclingWorld world;
  auto* robot = static_cast<WafflePiArm*>(world.add(
      std::make_unique<WafflePiArm>(true, seed, SRF_RECYCLING_WS_URDF_PATH, SRF_RECYCLING_WS_SRDF_PATH),
      world.layout().robot_start));
  robot->set_manual_arm(false);
  srf_recycling_ws::sim::SimulatorOpenCr opencr(*robot, true, seed);
  srf_recycling_ws::sim::SimulatorRealSense camera(*robot, SRF_RECYCLING_WS_URDF_PATH, true, seed, width, height);
  camera.start();

  std::filesystem::create_directories(std::filesystem::path(out_dir) / "episodes");
  std::ofstream index(std::filesystem::path(out_dir) / "episodes.jsonl");
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::normal_distribution<double> gauss(0.0, 1.0);
  const auto started = std::chrono::steady_clock::now();
  int written = 0, successes = 0;
  std::array<double, 5> commanded{};  // 마지막으로 보낸 팔 목표 (컨트롤러 보간 시작점)

  // 행동 하나를 0.25초 동안 실행한다: 바퀴 twist 는 그대로, 팔은 궤적 컨트롤러처럼 목표까지 선형 보간.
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
      const auto tip = robot->tcp_world();  // 호출 버튼 누르기 (시뮬레이터와 같게)
      world.touch(tip[0], tip[1], tip[2]);
      world.update();
    }
    commanded = to;
  };

  const auto set_arm_now = [&](const std::array<double, 5>& q) {
    commanded = q;
    opencr.write_arm(q);
    world.step(kDt);
  };

  const auto nearest_person = [&]() {
    double best = 1e9;
    for (const auto& object : world.objects()) {
      if (dynamic_cast<const srf_recycling_ws::sim::Worker*>(object.get()) != nullptr) {
        best = std::min(best, std::hypot(object->pose.x - robot->pose.x, object->pose.y - robot->pose.y));
      }
    }
    return best;
  };

  // 월드 점 (x,y) 가 벽·기둥·장애물 상자에서 margin 이상 떨어져 있나 (로봇 몸이 들어가는 자리)
  const auto spot_ok = [&](double x, double y, double margin) {
    if (world.layout().wall_clearance(x, y) < margin) return false;
    for (const auto& o : world.obstacles()) {
      const double dx = std::max(std::abs(x - o.x) - o.half_x(), 0.0), dy = std::max(std::abs(y - o.y) - o.half_y(), 0.0);
      if (std::hypot(dx, dy) < margin) return false;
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

  // 한 회차 실행 + 기록. kind: "pick" | "place" | "press" (button 필요). 반환: 성공 여부
  const auto run_episode = [&](const std::string& kind, const RecyclableItem& item, const std::string& instruction,
                               bool dart, const srf_recycling_ws::sim::CallButtonSpec* button = nullptr) -> bool {
    char name[64];
    std::snprintf(name, sizeof(name), "%06d_%s", written + 1, kind.c_str());
    const auto dir = std::filesystem::path(out_dir) / "episodes" / name;
    std::filesystem::create_directories(dir / "rgb");
    std::filesystem::create_directories(dir / "depth");
    std::ofstream steps(dir / "steps.jsonl");
    const auto* bin = [&]() -> const srf_recycling_ws::sim::BinSpec* {
      for (const auto& b : world.layout().bins)
        if (b.category == item.category) return &b;
      return nullptr;
    }();

    enum class Phase { Reach, Approach, Pregrasp, Descend, Close, Lift, Shake, Carry, OverBin, Open, Retreat, AbovePress, Press,
                       Release, Done };
    // pick: 팔 뻗기 → (뻗은 채) 다가가기 → 위 → 내리기 → 쥐기 → 들기 → 흔들기 → 들고 다니는 자세
    Phase phase = kind == "pick" ? Phase::Reach : Phase::Approach;
    const char* phase_names[] = {"reach", "approach", "pregrasp", "descend", "close", "lift", "shake", "carry", "over_bin",
                                 "open", "retreat", "above_press", "press", "release", "done"};
    std::array<double, 4> goal = teacher.ready;
    std::array<double, 4> reach = teacher.ready;  // 앞으로 뻗은 자세 (첫 관측에서 IK)
    bool reach_ready = false;
    std::array<double, 4> lifted{};  // 들어 올린 자세 (흔들기의 가운데)
    int shake = 0;                   // 흔든 횟수 (한쪽 끝에 닿을 때마다 1)
    // 회차마다 관절 최대 변화량을 다르게 → arm_speed 라벨이 다양해진다.
    const double joint_step = teacher.joint_step_min + u(rng) * (teacher.joint_step_max - teacher.joint_step_min);
    double grip_goal = kind == "pick" ? teacher.grip_open : teacher.grip_close;  // press 도 닫고 (손가락 끝을 모아) 누른다
    const bool press = kind == "press" && button != nullptr;
    const int presses_before = press ? world.button_presses(button->action) : 0;
    const double button_z = world.button_top() - kBaseLinkZ;
    std::string reason = "timeout";
    std::string fail_phase;  // stuck·ik 로 끝났을 때 어느 phase 에서였나 (teacher 점검용)
    bool success = false;
    // 팔이 닿는 자리를 찾아 선다: 기본 standoff 에서 IK 가 안 풀리면 앞뒤로 2 cm 씩 옮겨 가며 풀리는 자리를 고른다
    // ("안 닿으면 조금 이동해서 접근한다" — 로봇이 서는 거리가 시범마다 달라진다)
    double chosen_standoff = -1.0;
    int align_mode = -1;
    int align_side = -1, pending_side = -1;  // 누운 물체 정렬: 0 = 축 방향, 1 = 반대 방향 (한 번 정하면 유지)
    bool progress_reset = false;  // 단계가 바뀐 스텝: 이번 스텝 진행도는 옛 목표 기준이라 버린다
    int over_stage = 0, retreat_stage = 0;  // 바구니 위로 갈 때·접을 때 몸(라이다)에 그리퍼가 닿지 않게 먼저 높이 든 자세를 거친다
    int stuck = 0, settle = 0;
    double last_progress = 1e9;
    Phase last_phase = phase;
    std::array<double, 3> grasp{};  // 닫기 시작할 때의 물체 위치 (들어 올리면 물체가 손과 같이 움직인다)
    double person_was = nearest_person();
    // 대상 위치 추정 잡음 (VLM bbox + 깊이 + TF 오차를 흉내, 회차마다 고정 편향 + 스텝 잡음)
    const double bias_x = gauss(rng) * 0.008, bias_y = gauss(rng) * 0.008;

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
      // place 는 바구니, press 는 버튼 (엔진 vla 노드도 마커 위치를 bin_xyz·target_xyz 로 같이 준다)
      const auto bin_local = press ? base.local(button->x, button->y)
                                   : bin ? base.local(bin->x, bin->y) : std::array<double, 2>{0, 0};
      std::array<double, 3> target_truth{}, target_seen{};
      if (kind == "pick") {
        target_truth = {item_local[0], item_local[1], item_center};
      } else if (press) {
        target_truth = {bin_local[0], bin_local[1], button_z};
      } else {
        target_truth = {bin_local[0], bin_local[1], (bin ? bin->height : 0.1) - kBaseLinkZ};
      }
      target_seen = {target_truth[0] + bias_x + gauss(rng) * 0.004, target_truth[1] + bias_y + gauss(rng) * 0.004,
                     target_truth[2] + gauss(rng) * 0.004};
      const double person = nearest_person();

      char rgb_name[32], depth_name[32];
      std::snprintf(rgb_name, sizeof(rgb_name), "rgb/%03d.jpg", k);
      std::snprintf(depth_name, sizeof(depth_name), "depth/%03d.png", k);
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
      if (const auto depth = camera.snapshot_depth()) {
        QImage(depth->data.data(), static_cast<int>(depth->width), static_cast<int>(depth->height),
               static_cast<int>(depth->step), QImage::Format_Grayscale16)
            .save(QString::fromStdString((dir / depth_name).string()), "PNG");
      }

      // ---- 조교 행동 (진실값, 닫힌 루프) ----
      Action a;
      a.gripper = grip_goal;
      a.buzzer = (k == 0 || (person < 1.5 && person_was >= 1.5)) ? 1 : 0;  // 시작 알림 · 사람이 다가오면
      person_was = person;
      // 대상을 이 거리 앞에 둔다. 버튼은 받침대(앞면이 버튼 5 cm 앞)에 몸이 닿지 않으면서 팔이 닿는 0.24 m
      if (chosen_standoff < 0.0 && ((kind == "pick" && reach_ready) || kind == "place")) {
        chosen_standoff = kind == "pick" ? teacher.standoff_pick : teacher.standoff_place;
        bool found = false;
        // 경계에 걸친 자리는 서는 위치가 조금만 틀려도 IK 가 안 풀린다 → 앞뒤 ±2 cm · 좌우 ±2 cm 를 다 풀 수 있는 자리를 먼저 찾고, 없으면 중앙만 풀리는 자리
        for (int pass = 0; pass < 2 && !found; ++pass) {
         for (const double offset : {0.0, -0.02, 0.02, -0.04, 0.04, -0.06, 0.06, -0.08, 0.08, -0.10}) {
          const double s = (kind == "pick" ? teacher.standoff_pick : teacher.standoff_place) + offset;
          bool ok = false;
          if (kind == "pick") {
            const double z = std::max(item_center, item.lying ? teacher.grasp_min_z_lying : teacher.grasp_min_z);
            ok = true;
            for (const double dx : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
              for (const double dy : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
                ok = ok && expert.ik(s + dx, dy, z + teacher.pregrasp_dz, teacher.pregrasp_pitch, reach).has_value() &&
                     expert.ik(s + dx, dy, z + teacher.descend_dz, teacher.descend_pitch, reach).has_value() &&
                     expert.ik(s + dx, dy, z + teacher.lift_dz, teacher.lift_pitch, reach).has_value();
              }
            }
          } else {
            const double top = (bin ? bin->height : 0.1) + teacher.place_over_dz - kBaseLinkZ;
            ok = expert.ik(s + teacher.place_drop_dx, 0.0, top, teacher.place_over_pitch, teacher.ready).has_value();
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
      const double standoff = (kind == "pick" || kind == "place") && chosen_standoff > 0.0
                                  ? chosen_standoff
                                  : press ? teacher.standoff_press : teacher.standoff_place;
      const double tx = kind == "pick" ? item_local[0] : bin_local[0];
      const double ty = kind == "pick" ? item_local[1] : bin_local[1];
      if (kind == "pick" && !reach_ready) {
        if (const auto q = expert.ik(teacher.reach_x, 0.0, teacher.reach_z, teacher.reach_pitch, q4)) reach = *q;
        reach_ready = true;
      }
      const std::array<double, 4>& carry_pose = kind == "pick" ? reach : teacher.ready;
      double align_metric = -1.0;  // 누운 물품 정렬 진행도 (stuck 판정용)
      switch (phase) {
        case Phase::Reach:
          goal = reach;
          a.v = a.w = 0.0;
          if (reached(status.position, reach, grip_goal, teacher.ready_tol)) phase = Phase::Approach;
          break;
        case Phase::Approach: {
          goal = carry_pose;
          if (kind == "pick" && item.lying) {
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
              if (!spot_ok(wx, wy, 0.2) || !path_ok(base.x, base.y, wx, wy, 0.14)) continue;  // 벽·상자에 막힌 쪽은 쓰지 않는다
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
            if (std::getenv("VLA_DEBUG2")) std::fprintf(stderr, "[align] k=%d gd=%.3f e=%.3f G=(%.3f,%.3f) item=(%.3f,%.3f) axis=%.2f\n", k, gd, e, gx, gy, item_local[0], item_local[1], axis);
            const double to_g = std::atan2(gy, gx);
            if (gd > teacher.align_tol_pos) {
              a.w = clampd(teacher.base_w_gain * to_g, -teacher.base_max_w, teacher.base_max_w);
              a.v = std::abs(to_g) < teacher.base_align_angle ? clampd(teacher.base_v_gain * gd, 0.02, teacher.base_max_v) : 0.0;
            } else {
              a.w = clampd(teacher.base_w_gain * e, -teacher.base_max_w, teacher.base_max_w);
              a.v = 0.0;
            }
            if (gd <= teacher.align_tol_pos && std::abs(e) < teacher.align_tol_yaw && reached(status.position, carry_pose, grip_goal, teacher.ready_tol)) {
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
              reached(status.position, carry_pose, grip_goal, teacher.ready_tol)) {
            a.v = a.w = 0.0;
            phase = kind == "pick" ? Phase::Pregrasp : press ? Phase::AbovePress : Phase::OverBin;
          }
          break;
        }
        case Phase::Pregrasp:
        case Phase::Descend:
        case Phase::Lift: {
          const double dz = phase == Phase::Pregrasp ? teacher.pregrasp_dz
                                                        : phase == Phase::Descend ? teacher.descend_dz : teacher.lift_dz;
          const double pitch = phase == Phase::Pregrasp ? teacher.pregrasp_pitch
                                                         : phase == Phase::Descend ? teacher.descend_pitch : teacher.lift_pitch;
          if (phase != Phase::Lift) grasp = {item_local[0], item_local[1], std::max(item_center, item.lying ? teacher.grasp_min_z_lying : teacher.grasp_min_z)};
          const auto q = expert.ik(grasp[0], grasp[1], grasp[2] + dz, pitch, q4);
          if (!q) {
            reason = "ik";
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
          grip_goal = teacher.grip_close;
          a.gripper = grip_goal;
          if (robot->holding() && std::abs(status.position[4] - teacher.grip_close) < 0.002) phase = Phase::Lift;
          else if (std::abs(status.position[4] - teacher.grip_close) < 0.002) {
            reason = "missed";
            phase = Phase::Done;
          }
          break;
        case Phase::Carry:
          // pick 은 앞으로 뻗은 자세로 끝낸다 (접는 길에 팔이 카메라에 걸린다. 이동 전에 접는 것은 coordinator 가 MoveIt 으로)
          goal = carry_pose;
          if (reached(status.position, carry_pose, grip_goal)) {
            success = robot->holding();
            reason = success ? "ok" : "lost";
            phase = Phase::Done;
          }
          break;
        case Phase::OverBin: {
          const double drop_x = bin_local[0] + teacher.place_drop_dx, drop_y = bin_local[1];  // 바구니 안쪽 가까운 절반
          const double lift = over_stage == 0 ? 0.10 : 0.0;  // 먼저 10 cm 높은 자세로 뻗고, 닿으면 내린다
          const auto q = expert.ik(drop_x, drop_y, (bin ? bin->height : 0.1) + teacher.place_over_dz - kBaseLinkZ + lift,
                                    teacher.place_over_pitch, q4);
          if (!q && over_stage == 0) {  // 높이 든 자세가 안 닿으면 그 단계는 건너뛴다
            over_stage = 1;
            last_progress = 1e9;
            stuck = 0;
            progress_reset = true;
            break;
          }
          if (!q) {
            reason = "ik";
            fail_phase = "over_bin";
            phase = Phase::Done;
            break;
          }
          goal = *q;
          if (reached(status.position, goal, grip_goal, over_stage == 0 ? 0.08 : 0.03)) {
            if (over_stage == 0) {
              over_stage = 1;
              last_progress = 1e9;  // 목표가 바뀌었으니 진행 판정을 새로 시작한다
              stuck = 0;
              progress_reset = true;
            } else {
              phase = Phase::Open;
            }
          }
          break;
        }
        case Phase::Open:
          grip_goal = teacher.grip_open;
          a.gripper = grip_goal;
          if (!robot->holding() && std::abs(status.position[4] - teacher.grip_open) < 0.002) phase = Phase::Retreat;
          break;
        case Phase::Retreat:
          if (!press && retreat_stage == 0) {  // 접기 전에 바구니 위로 다시 높이 든다 (그리퍼가 라이다·몸에 닿지 않게)
            if (const auto q = expert.ik(bin_local[0] + teacher.place_drop_dx, bin_local[1],
                                         (bin ? bin->height : 0.1) + teacher.place_over_dz - kBaseLinkZ + 0.10, teacher.place_over_pitch, q4)) {
              goal = *q;
              if (reached(status.position, goal, grip_goal, 0.08)) {
                retreat_stage = 1;
                last_progress = 1e9;
                stuck = 0;
                progress_reset = true;
              }
              break;
            }
            retreat_stage = 1;
          }
          if (press) goal = teacher.ready;  // place 는 접지 않는다 (바구니 위로 든 자세 유지)
          if (press && reached(status.position, teacher.ready, grip_goal)) {
            success = world.button_presses(button->action) > presses_before;
            reason = success ? "ok" : "not_pressed";
            phase = Phase::Done;
          } else if (!press && retreat_stage == 1 && ++settle > 2) {  // 접기는 coordinator 가 MoveIt 으로 한다 — 바구니 위로 든 자세에서 판정한다
            const auto* in = world.bin_containing(item);
            success = in != nullptr && in->category == item.category && !item.dropped;
            reason = success ? "ok" : in == nullptr ? "missed_bin" : "wrong_bin";
            phase = Phase::Done;
          }
          break;
        case Phase::AbovePress:
        case Phase::Press:
        case Phase::Release: {
          // 버튼 위 5 cm → 윗면 3 mm 아래까지 (눌림) → 다시 6 cm 위. 45° 로 (수직이면 팔이 안 닿는다)
          const double dz = phase == Phase::AbovePress ? teacher.press_above_dz
                                                         : phase == Phase::Press ? teacher.press_dz : teacher.press_release_dz;
          const auto q = expert.ik(bin_local[0], bin_local[1], button_z + dz, teacher.press_pitch, q4);
          if (!q) {
            reason = "ik";
            phase = Phase::Done;
            break;
          }
          goal = *q;
          if (phase == Phase::Press && world.button_presses(button->action) > presses_before) {
            phase = Phase::Release;  // 눌렸다
          } else if (reached(status.position, goal, grip_goal)) {
            if (phase == Phase::AbovePress) {
              phase = Phase::Press;
            } else if (phase == Phase::Press) {
              reason = "not_pressed";  // 끝까지 내려갔는데 안 눌렸다
              phase = Phase::Done;
            } else {
              phase = Phase::Retreat;
            }
          }
          break;
        }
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
        stuck = progress < last_progress - 0.005 ? 0 : stuck + 1;
        last_progress = std::min(last_progress, progress);
      }
      if (stuck > 16 && phase != Phase::Done) {
        reason = "stuck";
        fail_phase = phase_names[static_cast<int>(phase)];
        if (std::getenv("VLA_DEBUG")) std::fprintf(stderr, "[stuck] %s phase=%s progress=%.3f last=%.3f stage=%d/%d k=%d\n", name, fail_phase.c_str(), progress, last_progress, over_stage, retreat_stage, k);
        if (std::getenv("VLA_DEBUG")) std::fprintf(stderr, "   pos=%.3f,%.3f,%.3f,%.3f,%.4f goal=%.3f,%.3f,%.3f,%.3f grip_goal=%.4f settle=%d holding=%d\n", status.position[0], status.position[1], status.position[2], status.position[3], status.position[4], goal[0], goal[1], goal[2], goal[3], grip_goal, settle, robot->holding() ? 1 : 0);
        phase = Phase::Done;
      }
      if (phase == Phase::Done) a.v = a.w = 0.0;
      a.joints = q4;
      step_toward(a.joints, goal, joint_step);
      double joint_delta = 0.0;
      for (std::size_t i = 0; i < 4; ++i) {
        joint_delta = std::max(joint_delta, std::abs(a.joints[i] - q4[i]));
      }
      a.arm_speed = joint_delta / kActionPeriod;

      // ---- 기록 ----
      const double ee[5] = {tcp.x, tcp.y, tcp.z, chain->pitch_down(q4), chain->tool_yaw(q4)};
      const double action_joints[4] = {a.joints[0], a.joints[1], a.joints[2], a.joints[3]};
      const double robot_pose[3] = {robot->pose.x, robot->pose.y, robot->pose.theta};
      const double bin_xyz[3] = {bin_local[0], bin_local[1], press ? button_z : (bin ? bin->height : 0.1) - kBaseLinkZ};
      srf::Json line = srf::Json::object();
      line["step"] = k;
      line["time"] = world.time();
      line["phase"] = phase_names[static_cast<int>(phase)];
      line["rgb"] = rgb_name;
      line["depth"] = depth_name;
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
      state["target_xyz"] = numbers(target_seen.data(), 3);
      state["bin_xyz"] = numbers(bin_xyz, 3);
      srf::Json& truth = line["truth"];
      truth["target_xyz"] = numbers(target_truth.data(), 3);
      truth["holding"] = robot->holding();
      truth["blocked"] = robot->arm_blocked_by();
      truth["person_min"] = std::min(person, 99.0);
      truth["robot"] = numbers(robot_pose, 3);
      srf::Json& action = line["action"];
      action["v"] = a.v;
      action["w"] = a.w;
      action["joints"] = numbers(action_joints, 4);
      action["gripper"] = a.gripper;
      action["buzzer"] = a.buzzer;
      action["arm_speed"] = a.arm_speed;
      steps << line.dump() << "\n";

      if (view && view_info != nullptr) {
        view_info->setText(QString("episode %1  step %2/%3  phase %4\n"
                                   "v=%5  w=%6  grip=%7  arm_speed=%8  holding=%9")
                               .arg(QString(name))
                               .arg(k)
                               .arg(max_steps)
                               .arg(phase_names[static_cast<int>(phase)])
                               .arg(a.v, 0, 'f', 3)
                               .arg(a.w, 0, 'f', 3)
                               .arg(a.gripper, 0, 'f', 4)
                               .arg(a.arm_speed, 0, 'f', 2)
                               .arg(robot->holding() ? "yes" : "no"));
        application.processEvents();
      }

      // ---- 실행 (DART: 잡음 섞은 행동을 실행, 라벨은 위의 깨끗한 행동) ----
      Action run = a;
      if (dart && u(rng) < 0.3) {  // 가끔 틀어지게 (매 스텝이면 목표에 끝내 못 닿는다)
        run.v += gauss(rng) * 0.01;
        run.w += gauss(rng) * 0.06;
        for (auto& j : run.joints) j += gauss(rng) * 0.03;
      }
      execute(run);
    }
    opencr.write(srf::msgs::Twist{});
    ++written;
    successes += success ? 1 : 0;
    srf::Json summary = srf::Json::object();
    summary["episode"] = name;
    summary["kind"] = kind;
    summary["instruction"] = instruction;
    summary["category"] = srf_recycling_ws::sim::category_name(item.category);
    summary["variant"] = item.variant;
    summary["lying"] = item.lying;
    summary["success"] = success;
    summary["reason"] = reason;
    summary["dart"] = dart;
    if (!fail_phase.empty()) summary["fail_phase"] = fail_phase;
    if (press) summary["button"] = button->name;
    index << summary.dump() << "\n";
    index.flush();
    return success;
  };

  for (int e = 0; written < episodes; ++e) {
    // ---- 장면 ----
    robot->release_all();
    srf_recycling_ws::sim::SceneConfig scene;
    scene.scene = u(rng) < 0.6 ? srf_recycling_ws::sim::Scene::Normal : srf_recycling_ws::sim::Scene::Multi;
    const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
    scene.target = kinds[std::uniform_int_distribution<std::size_t>(0, 2)(rng)];
    scene.items = 2 + static_cast<int>(u(rng) * 4);
    scene.distractors = static_cast<int>(u(rng) * 3);
    scene.people = static_cast<int>(u(rng) * 4);
    scene.forklifts = u(rng) < 0.5 ? 1 : 0;
    scene.auto_supply = scene.auto_empty = false;
    scene.seed = seed * 7919U + static_cast<std::uint32_t>(e);
    world.randomize(scene);

    const RecyclableItem* target = nullptr;
    for (const auto* item : world.items()) {
      if (item->category == *scene.target && (!target || u(rng) < 0.5)) target = item;
    }
    if (target == nullptr) continue;

    // 로봇이 설 수 있는 자리: 벽·기둥에서 몸 반지름 이상, 장애물 상자·수거함·물품 위가 아니다
    const auto free_spot = [&](const srf::msgs::Pose2D& p, bool near_bin_ok) {
      if (!spot_ok(p.x, p.y, 0.22)) return false;
      if (!near_bin_ok)
        for (const auto& bin : world.layout().bins)
          if (std::hypot(bin.x - p.x, bin.y - p.y) < 0.35) return false;
      for (const auto* item : world.items())
        if (std::hypot(item->pose.x - p.x, item->pose.y - p.y) < 0.2) return false;
      return true;
    };
    // ---- 로봇: 대상에서 0.45~0.85 m, 방향 ±35° 틀어진 곳 (Nav 가 데려다 놓은 자리 흉내) ----
    bool placed = false;
    for (int attempt = 0; attempt < 100 && !placed; ++attempt) {
      const double az = u(rng) * 2 * kPi, d = 0.45 + u(rng) * 0.4;
      srf::msgs::Pose2D p{target->pose.x - d * std::cos(az), target->pose.y - d * std::sin(az),
                          wrap(az + (u(rng) - 0.5) * 2 * 0.6)};
      placed = free_spot(p, false) && path_ok(p.x, p.y, target->pose.x, target->pose.y, 0.14);
      if (placed) robot->pose = p;
    }
    if (!placed) continue;
    const auto& r = u(rng) < 0.5 ? WafflePiArm::kStow
                                 : std::array<double, 5>{teacher.ready[0], teacher.ready[1], teacher.ready[2],
                                                         teacher.ready[3], teacher.grip_open};
    set_arm_now(r);
    for (int t = 0; t < 30; ++t) world.step(kDt);  // 카메라 첫 프레임

    // ---- press: 호출 버튼 패널 앞 (Nav 가 call_panel_approach 로 데려다 놓은 자리 흉내) ----
    if (!world.layout().call_buttons.empty() && u(rng) < press_ratio) {  // 미로에는 호출 버튼이 없다
      const auto& buttons = world.layout().call_buttons;
      const auto& b = buttons[std::uniform_int_distribution<std::size_t>(0, buttons.size() - 1)(rng)];
      const auto& panel = world.layout().call_panel;
      const double d = 0.45 + u(rng) * 0.3, side = (u(rng) - 0.5) * 0.2;
      robot->pose = {panel.x + side, panel.y - d, wrap(kPi / 2 + (u(rng) - 0.5) * 2 * 0.4)};
      set_arm_now(u(rng) < 0.5 ? WafflePiArm::kStow
                                : std::array<double, 5>{teacher.ready[0], teacher.ready[1], teacher.ready[2],
                                                        teacher.ready[3], teacher.grip_close});
      for (int t = 0; t < 30; ++t) world.step(kDt);
      run_episode("press", *target, b.action == "supply" ? "press the supply button" : "press the empty bins button",
                  u(rng) < dart_ratio, &b);
      continue;
    }
    const std::string word = category_word(target->category, rng);
    if (!run_episode("pick", *target, "pick up the " + word, u(rng) < dart_ratio) || written >= episodes) continue;

    // ---- place: 해당 바구니 앞으로 (Nav 대신 순간이동) ----
    const auto* bin = [&]() -> const srf_recycling_ws::sim::BinSpec* {
      for (const auto& b : world.layout().bins)
        if (b.category == target->category) return &b;
      return nullptr;
    }();
    bool bin_placed = false;
    for (int attempt = 0; attempt < 100 && !bin_placed; ++attempt) {
      const double d = 0.5 + u(rng) * 0.3, heading = (u(rng) - 0.5) * 2 * 0.5;
      const srf::msgs::Pose2D p{bin->x - d * std::cos(heading), bin->y - d * std::sin(heading) + (u(rng) - 0.5) * 0.2,
                                wrap(heading + (u(rng) - 0.5) * 0.6)};
      bin_placed = free_spot(p, true);
      if (bin_placed) robot->pose = p;
    }
    if (!bin_placed) continue;
    // 실제 흐름처럼: pick 뒤 coordinator 가 MoveIt 으로 팔을 접고(stow, 그리퍼는 쥔 채) Nav 로 바구니 앞에 온다
    set_arm_now({WafflePiArm::kStow[0], WafflePiArm::kStow[1], WafflePiArm::kStow[2], WafflePiArm::kStow[3], teacher.grip_close});
    for (int t = 0; t < 30; ++t) world.step(kDt);
    run_episode("place", *target, std::string("put the ") + word + " in the " +
                                      srf_recycling_ws::sim::category_name(target->category) + " bin",
                u(rng) < dart_ratio);
    if (written % 10 == 0) {
      const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      std::printf("[vla_demos] %d회 (성공 %d) %.1f s/회\n", written, successes, secs / written);
      std::fflush(stdout);
    }
  }
  const double secs = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  std::printf("[vla_demos] %d회 (성공 %d) → %s  %.1f s/회\n", written, successes, out_dir.c_str(), secs / std::max(1, written));
  return 0;
}
