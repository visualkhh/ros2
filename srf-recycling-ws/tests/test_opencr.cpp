// OpenCR: 자이로 바이어스 (서 있는 동안만 따라간다)
#include "hardwares/opencr/opencr_protocol.hpp"
#include "test_framework.hpp"

SRF_TEST(stale_arm_command_dropped_after_torque_change) {
  srf_recycling_ws::StaleArmCommand s;
  CHECK_NEAR(-2.07, s.filter({0.0, -2.07, 1.5, 0.6, 0.01})[1], 1e-12);  // 처음: 그대로
  s.mark(1);                                                           // joint2 토크를 바꿨다
  const auto held = s.filter({0.0, -2.07, 1.5, 0.6, 0.01});            // 컨트롤러가 옛 명령을 다시 쓴다
  CHECK(std::isnan(held[1]));                                          // joint2 는 안 보낸다 (지금 자세 유지)
  CHECK_NEAR(1.5, held[2], 1e-12);                                     // 다른 관절은 그대로
  CHECK_NEAR(-1.9, s.filter({0.0, -1.9, 1.5, 0.6, 0.01})[1], 1e-12);  // 새 명령은 통과
  CHECK_NEAR(-2.07, s.filter({0.0, -2.07, 1.5, 0.6, 0.01})[1], 1e-12);  // 그 뒤로는 옛 값도 새 명령
}

SRF_TEST(gyro_bias_tracks_only_when_still) {
  srf_recycling_ws::GyroBias b;
  for (int i = 0; i < 200; ++i) b.update({0.0, 0.0, 0.26}, false);  // 도는 중: 안 따라간다
  CHECK_NEAR(0.0, b.bias[2], 1e-12);
  for (int i = 0; i < 9; ++i) b.update({0.0, 0.0, 0.26}, true);  // 0.5 s 안: 아직
  CHECK_NEAR(0.0, b.bias[2], 1e-12);
  for (int i = 0; i < 200; ++i) b.update({0.0, 0.0, 0.26}, true);  // 10 s 서 있음
  CHECK_NEAR(0.26, b.bias[2], 1e-3);
  b.update({0.0, 0.0, 1.0}, false);  // 다시 움직이면 그대로 둔다
  CHECK_NEAR(0.26, b.bias[2], 1e-3);
}
