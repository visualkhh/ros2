// OpenCR: 자이로 바이어스 (서 있는 동안만 따라간다)
#include "hardwares/opencr/opencr_protocol.hpp"
#include "test_framework.hpp"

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
