// 시뮬레이터 로봇 (3D 물리, MuJoCo): 주행 · 팔 · 쥐기 · 박스. 정답은 손으로 짠 규칙이 아니라 접촉·마찰로 나온 진실값이다.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "robot/waffle_pi_arm.hpp"
#include "world/recycling_world.hpp"

#include "test_framework.hpp"

using srf_recycling_ws::sim::Category;
using srf_recycling_ws::sim::RecyclableItem;
using srf_recycling_ws::sim::RecyclingWorld;
using srf_recycling_ws::sim::SceneConfig;
using srf_recycling_ws::sim::Scene;
using srf_recycling_ws::sim::WafflePiArm;

namespace {

constexpr double kStart = 0.55;  // 출발 칸 (트랙 안 빈 곳)

// 물품·박스 없는 트랙에 로봇 하나 (출발 칸, +x 를 본다)
struct Scene1 {
  RecyclingWorld world;
  WafflePiArm* robot = nullptr;
  explicit Scene1(int obstacles = 0) {
    SceneConfig config{Scene::Normal, std::nullopt, 0, 7};
    config.obstacles = obstacles;
    world.randomize(config);
    for (const auto* item : world.items()) world.remove_item(item->id);
    robot = static_cast<WafflePiArm*>(world.add(std::make_unique<WafflePiArm>(false, 1, SRF_RECYCLING_WS_URDF_PATH),
                                                srf::msgs::Pose2D{kStart, kStart, 0.0}));
    robot->set_manual_arm(false);
    arm(WafflePiArm::kStow);
    run(1.0);
  }
  void run(double seconds) {
    for (int i = 0; i < static_cast<int>(seconds / 0.01); ++i) world.step(0.01);
  }
  void arm(const std::array<double, 5>& q) { robot->set_controller_arm_target(q); }
};

// OpenMANIPULATOR-X 기하 (URDF): 로봇 기준 점 (x, y, z) 에 그리퍼 끝(end_effector)을 둔다.
//   손목을 아래로 숙인 각(pitch)은 크게부터 해 보고 관절 기계 범위 안인 첫 해 (recycler 가 MoveIt 에 여러 pitch 를 주는 것과 같다)
std::array<double, 5> reach(double x, double y, double z, double grip) {
  const double q1 = std::atan2(y, x + 0.080);  // joint1 축: base_footprint 에서 x -0.080
  const double X = std::hypot(y, x + 0.080), Z = z - 0.1775;  // joint2 기준
  // 평면 2링크 + 손목: 높이각 α = e0 - q2 (link2, 길이 a), β = -(q2 + q3) (link3, b), 손끝 -pitch (link4+끝, c)
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  constexpr double kPi = 3.14159265358979323846;
  for (double pitch = 1.5; pitch > 0.0; pitch -= 0.05) {
    const double wx = X - c * std::cos(pitch), wz = Z + c * std::sin(pitch);
    const double cosine = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b);
    if (std::abs(cosine) > 1.0) continue;
    const double gamma = std::acos(cosine);  // α - β (팔꿈치 위)
    const double alpha = std::atan2(wz, wx) + std::atan2(b * std::sin(gamma), a + b * std::cos(gamma));
    const double q2 = e0 - alpha, q3 = gamma - e0, q4 = pitch - q2 - q3;
    if (q2 < -kPi * 0.57 || q2 > kPi * 0.5 || q3 < -kPi * 0.3 || q3 > kPi * 0.44 || q4 < -kPi * 0.57 || q4 > kPi * 0.65) continue;
    return {q1, q2, q3, q4, grip};
  }
  return {q1, 0.0, 0.0, 0.0, grip};  // 닿지 않는다
}

constexpr double kOpen = 0.019, kClosed = -0.010;

// 물품 하나를 로봇 앞 (x, y) 에 놓고 그 높이 grasp_z 를 쥐어 25 cm 든다 → 들렸나 (진실값: 물품 높이)
//   물품은 팔이 그 자세에서 실제로 손끝(end_effector)을 둔 자리에 놓는다 (먼저 빈 손으로 가서 잰다)
//   along: 물품 가운데에서 축(아래면 → 윗면) 을 따라 이만큼 떨어진 곳을 쥔다 (누운 페트의 뚜껑 등)
bool pick(Scene1& s, Category category, bool lying, double yaw_to_arm, double x, double y, double grasp_z, double along = 0.0) {
  s.arm(reach(x, y, grasp_z, kOpen));
  s.run(2.0);
  const auto tip = s.robot->tcp_world();
  s.arm(reach(x, y, grasp_z + 0.12, kOpen));  // 물품을 놓을 때 손가락과 겹치지 않게
  s.run(2.0);
  const double arm_yaw = std::atan2(y, x + 0.080), axis = arm_yaw + yaw_to_arm;
  const int id = s.world.add_item(category, tip[0] - along * std::cos(axis), tip[1] - along * std::sin(axis));
  RecyclableItem* item = nullptr;
  for (auto& object : s.world.objects()) {
    if (auto* candidate = dynamic_cast<RecyclableItem*>(object.get()); candidate != nullptr && candidate->id == id) item = candidate;
  }
  if (item == nullptr) return false;
  s.world.rotate_item(id, axis);
  if (lying) s.world.tip_item(id, true);
  s.run(1.0);
  s.arm(reach(x, y, grasp_z, kOpen));
  s.run(2.0);
  s.arm(reach(x, y, grasp_z, kClosed));
  s.run(1.5);
  s.arm(reach(x, y, grasp_z + 0.25, kClosed));
  s.run(2.5);
  const bool up = item->z > 0.08;
  if (std::getenv("SIM_DEBUG")) {
    const auto t = s.robot->tcp_world();
    std::fprintf(stderr, "DEBUG %s fill %.2f 쥠 %d 들린 높이 %.3f 손끝 (%.3f,%.3f,%.3f) 물품 (%.3f,%.3f) 그리퍼 %.4f\n", item->variant.c_str(), item->fill, s.robot->holding(), item->z,
                 t[0], t[1], t[2], item->pose.x, item->pose.y, s.robot->arm_status().position[4]);
  }
  s.world.remove_item(id);
  s.arm(WafflePiArm::kStow);
  s.run(2.0);
  return up;
}

}  // namespace

SRF_TEST(sim_robot_drives_with_wheel_motors) {
  Scene1 s;
  const double x0 = s.robot->pose.x;
  srf::msgs::Twist forward;
  forward.linear.x = 0.1;
  s.robot->set_command(forward);
  s.run(3.0);
  s.robot->set_command({});
  s.run(0.5);
  // 0.1 m/s × 3 s ≈ 0.30 m (가속·멈춤 몇 cm), 곧게, 넘어지지 않는다
  CHECK(s.robot->pose.x - x0 > 0.25 && s.robot->pose.x - x0 < 0.34);
  CHECK(std::abs(s.robot->pose.y - kStart) < 0.02);
  CHECK(std::abs(s.robot->orientation[1]) < 0.05 && std::abs(s.robot->orientation[2]) < 0.05);  // 롤·피치 거의 0
  // 엔코더: 바퀴가 실제로 돈 만큼 (0.30 m / 0.033 m ≈ 9 rad)
  CHECK(s.robot->left_position() > 7.0 && s.robot->right_position() > 7.0);
}

SRF_TEST(sim_robot_arm_reaches_joint_targets) {
  Scene1 s;
  s.arm(WafflePiArm::kHome);
  s.run(2.0);
  const auto status = s.robot->arm_status();
  for (std::size_t i = 0; i < 4; ++i) CHECK_NEAR(WafflePiArm::kHome[i], status.position[i], 0.03);
}

// 누운 캔: 팔 방향과 나란하면 들리고, 직각이면 (손가락 사이 폭 13 cm > 7 cm) 못 든다
SRF_TEST(sim_robot_grasps_lying_can_only_when_aligned) {
  Scene1 s;
  // 중심 높이(2.6 cm) 보다 조금 위를 쥔다 — 아래를 쥐면 닫히는 손가락이 캔을 밀어 올려 놓친다 (실물도 그렇다)
  CHECK(pick(s, Category::Can, true, 0.0, 0.22, 0.0, 0.035));
  CHECK(!pick(s, Category::Can, true, 1.5708, 0.22, 0.0, 0.035));
}

// 서 있는 캔: 윗부분(윗면 4 cm 아래)을 쥐어 든다
SRF_TEST(sim_robot_grasps_standing_can_near_top) {
  Scene1 s;
  CHECK(pick(s, Category::Can, false, 0.0, 0.22, 0.0, 0.133 - 0.04));
}

// 누운 페트 (가득 차면 240 g). 손가락 사이를 지나는 선이 몸통(지름 5.3 cm)을 가로지르는 길이는 2r / sin(축과 이루는 각):
//   - 몸통: 팔과 45° 어긋나도 닫히는 손가락이 병을 돌려 맞추며 쥔다. 70° 면 15 cm 라 그리퍼(7 cm)에 안 들어간다
//   - 빨간 뚜껑(지름 23 mm): 20° 쯤까지 쥐어 든다 (병은 뚜껑에 매달린다). 45° 면 내려가던 손가락이 어깨에 걸려 병을 밀어낸다
//   → 뚜껑이 몸통보다 넓은 각도에서 쥐어지지는 않는다
SRF_TEST(sim_robot_grasps_lying_pet_body_and_cap) {
  Scene1 s;
  constexpr double kCap = 0.085 - 0.007;  // 가운데 → 뚜껑 가운데
  CHECK(pick(s, Category::Pet, true, 0.785, 0.22, 0.0, 0.035));      // 몸통, 45°
  CHECK(!pick(s, Category::Pet, true, 1.22, 0.22, 0.0, 0.035));      // 몸통, 70°
  CHECK(pick(s, Category::Pet, true, 0.35, 0.22, 0.0, 0.03, kCap));   // 뚜껑, 20°
  CHECK(!pick(s, Category::Pet, true, 0.785, 0.22, 0.0, 0.03, kCap));  // 뚜껑, 45°
}

// 박스: 로봇 몸이 밀고 지나가면 박스가 밀리고, 감점은 새로 닿을 때 한 번만
SRF_TEST(sim_robot_pushes_box_and_counts_one_collision) {
  Scene1 s;
  CHECK(s.world.add_obstacle(kStart + 0.40, kStart, 1.5708));  // 넓은 면이 로봇을 본다
  s.run(0.5);
  const double box_x = s.world.obstacles().back().x;
  srf::msgs::Twist forward;
  forward.linear.x = 0.1;
  s.robot->set_command(forward);
  s.run(4.0);
  s.robot->set_command({});
  s.run(0.5);
  CHECK(s.world.obstacles().back().x > box_x + 0.05);
  CHECK_EQ(1, s.world.obstacle_collisions());
}

