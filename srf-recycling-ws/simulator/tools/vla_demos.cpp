// VLA 시범 데이터 생성기 (헤드리스): 시뮬레이터 "진실값 선생"이 물체의 진짜 위치로 바퀴·팔·그리퍼를 움직이고,
// 10 Hz 마다 로봇이 실기에서도 받는 관측(RealSense color 640x360 · depth 424x240 · Pi 카메라 400x300 · 모터 상태 · odom · 라이다)과
// 선생의 행동을 기록한다. 학습할 VLA 는 영상과 모터 상태만 보고 선생처럼 움직이는 법을 배운다 (진실값은 truth 에만, 입력이 아니다).
//
//   srf_recycling_ws_vla_demos --out DIR --episodes 200 --seed 1
//
// - 명령은 실기와 같은 OpenCrDevice(SimulatorOpenCr)로 내리고, 영상은 SimulatorRealSense 로 받는다.
// - 회차 = lock on ~ 집기: 대상에서 0.45~0.85 m 떨어진 자리 (탐색이 넘겨준 자리 흉내) → 다가가 집어 들고 흔들어 본다.
//   넣으러 가기·탐색은 미션 코드 몫이라 여기 없다.
// - DART: 일부 회차는 실행 행동에 잡음을 넣고 라벨은 선생의 깨끗한 행동 → 틀어졌을 때 되돌아오는 법을 배운다.
// - 출력 (형식은 ml/vla/README.md): DIR/episodes/NNNNNN/{rgb/KKKK.jpg, depth/KKKK.png, pi/KKKK.jpg, steps.jsonl}, DIR/episodes.jsonl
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
constexpr int kTicksPerAction = 10;   // 10 Hz (VLA 행동 주기)
constexpr double kActionPeriod = kDt * kTicksPerAction;
const int kStuckSteps = static_cast<int>(4.0 / kActionPeriod);  // 4 초 동안 진행이 없으면 실패
constexpr double kStuckProgress = 0.02 * kActionPeriod;           // 진행으로 치는 최소 변화 (스텝당)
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
  double grip_open = kGripOpen;
  double grip_close = kGripClose;
  double standoff_pick = 0.20;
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
  t.descend_dz_lying = num("descend_dz_lying", t.descend_dz_lying);
  t.descend_pitch = num("descend_pitch", t.descend_pitch);
  t.lift_dz = num("lift_dz", t.lift_dz);
  t.lift_pitch = num("lift_pitch", t.lift_pitch);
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
  std::uint32_t width = 640, height = 360;  // 실기 D435 color (depth 는 SimulatorRealSense 가 424x240 으로 따로 그린다)
  double dart_ratio = 0.5;
  int max_steps = static_cast<int>(35.0 / kActionPeriod);  // 35초
  std::string teacher_path = "ml/vla/teacher.json";
  const srf::Args args(argc, argv, {"--view"});
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_vla_demos --out DIR [--episodes 20] [--seed 1] [--camera 640x360]\n"
                 "       [--dart 0.5 (잡음 넣는 회차 비율)] [--max-steps 350]\n"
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
      world.update();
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

  // 한 회차 실행 + 기록: lock on 을 넘겨받은 자리에서 대상에 다가가 집어 들고 흔들어 본다. 반환: 성공 여부
  const auto run_episode = [&](const RecyclableItem& item, const std::string& instruction, bool dart) -> bool {
    char name[64];
    std::snprintf(name, sizeof(name), "%06d", written + 1);
    const auto dir = std::filesystem::path(out_dir) / "episodes" / name;
    for (const char* sub : {"rgb", "depth", "pi"}) std::filesystem::create_directories(dir / sub);
    std::ofstream steps(dir / "steps.jsonl");

    enum class Phase { Reach, Approach, Pregrasp, Descend, Close, Lift, Shake, Carry, Done };
    // 팔 뻗기 → (뻗은 채) 다가가기 → 위 → 내리기 → 쥐기 → 들기 → 흔들기 → 뻗은 자세
    Phase phase = Phase::Reach;
    const char* phase_names[] = {"reach", "approach", "pregrasp", "descend", "close", "lift", "shake", "carry", "done"};
    std::array<double, 4> goal = teacher.ready;
    std::array<double, 4> reach = teacher.ready;  // 앞으로 뻗은 자세 (첫 관측에서 IK)
    bool reach_ready = false;
    std::array<double, 4> lifted{};  // 들어 올린 자세 (흔들기의 가운데)
    int shake = 0;                   // 흔든 횟수 (한쪽 끝에 닿을 때마다 1)
    // 회차마다 관절 최대 변화량을 다르게 (teacher.json 은 0.25 s 당 값 → 이 주기로 환산)
    const double joint_step =
        (teacher.joint_step_min + u(rng) * (teacher.joint_step_max - teacher.joint_step_min)) * kActionPeriod / 0.25;
    double grip_goal = teacher.grip_open;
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
    // 쥐는 자세: 원하는 높이부터 1 cm 씩 올려 가며 팔이 닿는 가장 낮은 높이 (손가락이 바닥에 닿는 자세는 IK 가 거른다)
    const auto descend_ik = [&](double x, double y, double z, const std::array<double, 4>& seed) {
      std::optional<std::array<double, 4>> q;
      for (int up = 0; up <= 4 && !q; ++up) q = expert.ik(x, y, z + (item.lying ? teacher.descend_dz_lying : teacher.descend_dz) + 0.01 * up, teacher.descend_pitch, seed);
      return q;
    };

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

      char rgb_name[32], depth_name[32], pi_name[32];
      std::snprintf(rgb_name, sizeof(rgb_name), "rgb/%04d.jpg", k);
      std::snprintf(depth_name, sizeof(depth_name), "depth/%04d.png", k);
      std::snprintf(pi_name, sizeof(pi_name), "pi/%04d.jpg", k);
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
      if (const auto pi = camera.snapshot_pi_jpeg()) {  // 시뮬레이터가 이미 JPEG 로 인코딩해 둔 것 그대로
        std::ofstream(dir / pi_name, std::ios::binary).write(reinterpret_cast<const char*>(pi->data()),
                                                              static_cast<std::streamsize>(pi->size()));
      }

      // ---- 조교 행동 (진실값, 닫힌 루프) ----
      Action a;
      a.gripper = grip_goal;
      if (chosen_standoff < 0.0 && reach_ready) {
        bool found = false;
        // 경계에 걸친 자리는 서는 위치가 조금만 틀려도 IK 가 안 풀린다 → 앞뒤 ±2 cm · 좌우 ±2 cm 를 다 풀 수 있는 자리를 먼저 찾고, 없으면 중앙만 풀리는 자리
        for (int pass = 0; pass < 2 && !found; ++pass) {
          for (const double offset : {0.0, -0.02, 0.02, -0.04, 0.04, -0.06, 0.06, -0.08, 0.08, -0.10}) {
            const double s = teacher.standoff_pick + offset;
            const double z = std::max(item_center, item.lying ? teacher.grasp_min_z_lying : teacher.grasp_min_z);
            bool ok = true;
            for (const double dx : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
              for (const double dy : (pass == 0 ? std::vector<double>{-0.02, 0.0, 0.02} : std::vector<double>{0.0})) {
                ok = ok && expert.ik(s + dx, dy, z + teacher.pregrasp_dz, teacher.pregrasp_pitch, reach).has_value() &&
                     descend_ik(s + dx, dy, z, reach).has_value() &&
                     expert.ik(s + dx, dy, z + teacher.lift_dz, teacher.lift_pitch, reach).has_value();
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
        if (const auto q = expert.ik(teacher.reach_x, 0.0, teacher.reach_z, teacher.reach_pitch, q4)) reach = *q;
        reach_ready = true;
      }
      double align_metric = -1.0;  // 누운 물품 정렬 진행도 (stuck 판정용)
      switch (phase) {
        case Phase::Reach:
          goal = reach;
          a.v = a.w = 0.0;
          if (reached(status.position, reach, grip_goal, teacher.ready_tol)) phase = Phase::Approach;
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
          const double pitch = phase == Phase::Pregrasp ? teacher.pregrasp_pitch
                                                         : phase == Phase::Descend ? teacher.descend_pitch : teacher.lift_pitch;
          if (phase != Phase::Lift) grasp = {item_local[0], item_local[1], std::max(item_center, item.lying ? teacher.grasp_min_z_lying : teacher.grasp_min_z)};
          const auto q = phase == Phase::Descend ? descend_ik(grasp[0], grasp[1], grasp[2], q4) : expert.ik(grasp[0], grasp[1], grasp[2] + dz, pitch, q4);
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
          // 실기 그리퍼처럼 판정: 물체를 누르면 전류가 한도 (~0.6 A) 에 붙고, 빈손으로 끝까지 닫히면 위치 0
          grip_goal = teacher.grip_close;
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
          goal = reach;
          if (reached(status.position, reach, grip_goal)) {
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
        if (std::getenv("VLA_DEBUG")) std::fprintf(stderr, "   pos=%.3f,%.3f,%.3f,%.3f,%.4f goal=%.3f,%.3f,%.3f,%.3f grip_goal=%.4f current=%.2f holding=%d\n", status.position[0], status.position[1], status.position[2], status.position[3], status.position[4], goal[0], goal[1], goal[2], goal[3], grip_goal, status.current[4], robot->holding() ? 1 : 0);
        phase = Phase::Done;
      }
      if (phase == Phase::Done) a.v = a.w = 0.0;
      a.joints = q4;
      step_toward(a.joints, goal, joint_step);

      // ---- 기록 (state = 로봇이 실기에서도 아는 값, truth = 시뮬만 아는 값 — 학습 입력에 쓰지 않는다) ----
      const double ee[5] = {tcp.x, tcp.y, tcp.z, chain->pitch_down(q4), chain->tool_yaw(q4)};
      const double robot_pose[3] = {robot->pose.x, robot->pose.y, robot->pose.theta};
      srf::Json line = srf::Json::object();
      line["step"] = k;
      line["time"] = world.time();
      line["phase"] = phase_names[static_cast<int>(phase)];
      line["rgb"] = rgb_name;
      line["depth"] = depth_name;
      line["pi"] = pi_name;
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
    summary["instruction"] = instruction;
    summary["category"] = srf_recycling_ws::sim::category_name(item.category);
    summary["variant"] = item.variant;
    summary["lying"] = item.lying;
    summary["success"] = success;
    summary["reason"] = reason;
    summary["dart"] = dart;
    summary["hz"] = 1.0 / kActionPeriod;
    if (!fail_phase.empty()) summary["fail_phase"] = fail_phase;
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
        if (std::hypot(item->pose.x - p.x, item->pose.y - p.y) < 0.2) return false;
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
    // ---- 로봇: 대상에서 0.45~0.85 m, 방향 ±35° 틀어진 곳 (탐색 · lock on 이 넘겨주는 자리 흉내) ----
    bool placed = false;
    for (int attempt = 0; attempt < 100 && !placed; ++attempt) {
      const double az = u(rng) * 2 * kPi, d = 0.45 + u(rng) * 0.4;
      srf::msgs::Pose2D p{target->pose.x - d * std::cos(az), target->pose.y - d * std::sin(az),
                          wrap(az + (u(rng) - 0.5) * 2 * 0.6)};
      placed = free_spot(p) && target_is_nearest(p) && path_ok(p.x, p.y, target->pose.x, target->pose.y, 0.14);
      if (placed) teleport(p);
    }
    if (!placed) continue;
    // 미션이 lock on 을 넘겨줄 때 팔은 둘러보는 자세 (look_pose = teacher.ready). 접은 자세에서 바로 뻗으면 손가락이 몸에 걸린다
    set_arm_now({teacher.ready[0], teacher.ready[1], teacher.ready[2], teacher.ready[3], teacher.grip_open});
    for (int t = 0; t < 150; ++t) world.step(kDt);  // 지난 회차 자세에서 팔이 시작 자세로 가고 카메라 첫 프레임이 나올 때까지

    run_episode(*target, std::string("pick up the ") + category_word(target->category, rng), u(rng) < dart_ratio);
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
