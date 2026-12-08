// mission 정책 파일: schema default = 코드 기본값, default.yaml 은 경고 없이 읽힌다, extends · 덮어쓰기 · 순환 · 잘못된 값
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
  const auto rt = srf_recycling_ws::load_mission_policy(SRF_RECYCLING_WS_POLICY_DIR, "retarget");
  CHECK(rt.policy.lockon.retarget);
  CHECK_EQ(1u, rt.changed.size());
}

SRF_TEST(mission_policy_extends_and_errors) {
  using namespace srf_recycling_ws;
  const auto dir = temp_policy_dir();
  put(dir, "base", "name: base\nlockon:\n  gate_m: 0.3\n  deadline_s: 20\npick:\n  align:\n    enabled: false\n");
  put(dir, "child", "extends: base\nname: child\nlockon:\n  gate_m: 0.35\n  gat_m: 1\n  max_vx: 99\n  retarget: 1\nhead:\n  tilt_table: [[0.3, 1.0], [0.6, 0.7]]\n");
  const auto r = load_mission_policy(dir, "child");
  CHECK_EQ(2u, r.chain.size());
  CHECK_EQ(std::string("base"), r.chain[0]);
  CHECK_EQ(std::string("child"), r.policy.name);
  CHECK_NEAR(0.35, r.policy.lockon.gate_m, 1e-9);       // 자식이 덮는다
  CHECK_NEAR(20.0, r.policy.lockon.deadline_s, 1e-9);   // 부모 값은 남는다
  CHECK(!r.policy.pick.align.enabled);                  // 깊은 키도
  CHECK_NEAR(0.10, r.policy.lockon.max_vx, 1e-9);       // 범위 밖 → 기본값
  CHECK(!r.policy.lockon.retarget);                     // 형이 틀림 → 기본값
  CHECK_EQ(2u, r.policy.head.tilt_table.size());
  CHECK_EQ(3u, r.warnings.size());                      // gat_m (오타) · max_vx · retarget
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
