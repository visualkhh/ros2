// mission 정책 파일: schema default = 코드 기본값, default.yaml 은 경고 없이 읽힌다, extends · 덮어쓰기 · 순환 · 잘못된 값
#include "nodes/mission/grasp.hpp"
#include "nodes/mission/mission_policy.hpp"
#include "test_framework.hpp"

#include <filesystem>
#include <fstream>

namespace {
std::string temp_policy_dir() {
  const auto dir = std::filesystem::temp_directory_path() / "srf_mission_policy_test";
  std::filesystem::remove_all(dir);
  std::filesystem::create_directories(dir);
  std::filesystem::copy_file(std::filesystem::path(SRF_RECYCLING_WS_POLICY_DIR) / "schema.yaml", dir / "schema.yaml");
  return dir.string();
}
void put(const std::string& dir, const std::string& name, const std::string& text) { std::ofstream(std::filesystem::path(dir) / (name + ".yaml")) << text; }
}  // namespace

SRF_TEST(mission_policy_schema_matches_code) {
  const auto [p, problems] = srf_recycling_ws::policy_from_schema(SRF_RECYCLING_WS_POLICY_DIR);
  for (const auto& e : problems) std::printf("  %s\n", e.c_str());
  CHECK(problems.empty());
}

SRF_TEST(mission_policy_default_file_clean) {
  const auto r = srf_recycling_ws::load_mission_policy(SRF_RECYCLING_WS_POLICY_DIR, "default");
  for (const auto& w : r.warnings) std::printf("  %s\n", w.c_str());
  CHECK(r.warnings.empty());
  CHECK(r.changed.empty());  // default.yaml 값 = 코드 기본값
  CHECK_EQ(std::string("default"), r.policy.name);
}

SRF_TEST(mission_policy_extends_and_errors) {
  using namespace srf_recycling_ws;
  const auto dir = temp_policy_dir();
  put(dir, "base", "name: base\nlockon:\n  track_px: 150\n  deadline_s: 20\npick:\n  align:\n    enabled: false\n");
  put(dir, "child", "extends: base\nname: child\nlockon:\n  track_px: 180\n  gat_m: 1\n  max_vx: 99\n  aim_gripper: 1\nhead:\n  tilt_table: [[0.3, 1.0], [0.6, 0.7]]\n");
  const auto r = load_mission_policy(dir, "child");
  CHECK_EQ(2u, r.chain.size());
  CHECK_EQ(std::string("base"), r.chain[0]);
  CHECK_EQ(std::string("child"), r.policy.name);
  CHECK_NEAR(180.0, r.policy.lockon.track_px, 1e-9);    // 자식이 덮는다
  CHECK_NEAR(20.0, r.policy.lockon.deadline_s, 1e-9);   // 부모 값은 남는다
  CHECK(!r.policy.pick.align.enabled);                  // 깊은 키도
  CHECK_NEAR(0.10, r.policy.lockon.max_vx, 1e-9);       // 범위 밖 → 기본값
  CHECK(r.policy.lockon.aim_gripper);                   // 형이 틀림 → 기본값
  CHECK_EQ(2u, r.policy.head.tilt_table.size());
  CHECK_EQ(3u, r.warnings.size());                      // gat_m (오타) · max_vx · aim_gripper
  put(dir, "a", "extends: b\n");
  put(dir, "b", "extends: a\n");
  bool threw = false;
  try {
    (void)load_mission_policy(dir, "a");
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
  threw = false;
  try {
    (void)load_mission_policy(dir, "../etc/passwd");
  } catch (const std::exception&) {
    threw = true;
  }
  CHECK(threw);
}

// 미션 MoveIt 집기 계산 (grasp.hpp — 미션 · VLA 조교가 같이 쓴다): 쥘 높이 · 손목 각 차례
SRF_TEST(mission_grasp_height_and_wrist_order) {
  using namespace srf_recycling_ws;
  const MissionPolicy::Pick k;  // standing_grip_below 0.04 · standing_max_z 0.12 · lie_z 0.008 ~ 0.03
  CHECK_NEAR(0.08, grip_height(k, 0.12, true), 1e-9);    // 윗면 4 cm 아래
  CHECK_NEAR(0.03, grip_height(k, 0.06, true), 1e-9);    // 낮은 것은 가운데보다 낮게는 안
  CHECK_NEAR(0.12, grip_height(k, 0.20, true), 1e-9);    // standing_max_z 위로는 안
  CHECK_NEAR(0.0198, grip_height(k, 0.066, false), 1e-9);  // 누운 것: 높이의 30 %
  CHECK_NEAR(0.008, grip_height(k, 0.02, false), 1e-9);
  CHECK_NEAR(0.03, grip_height(k, 0.20, false), 1e-9);
  const srf::msgs::Point tcp{0.25, 0.0, 0.01};
  const auto order = wrist_order(tcp, 60.0, -0.01);
  CHECK(!order.empty() && order.size() <= 4);
  for (std::size_t i = 0; i < order.size(); ++i) {
    CHECK(arm_reaches(tcp, order[i] * 3.14159265358979323846 / 180.0, -0.01));
    if (i > 0) CHECK(std::abs(order[i] - 60.0) >= std::abs(order[i - 1] - 60.0));
  }
  const auto far = wrist_order({2.0, 0.0, 0.0}, 88.0, -0.01);  // 안 닿으면 60° 한 번 (그래도 MoveIt 에)
  CHECK_EQ(1u, far.size());
  CHECK_NEAR(60.0, far[0], 1e-9);
}
