// scan_object_filter: recycler 가 기억한 물체 (박스·캔·페트·종이) 둘레의 라이다 점만 지운다 (inf). 나머지 (벽·기억에 없는 것) 는 그대로.
#include <cmath>
#include <limits>

#include "nodes/scan_object_filter/scan_object_filter.hpp"

#include "test_framework.hpp"

using srf_recycling_ws::ScanObjectFilter;

namespace {
// 앞 (x+) 으로 90 칸, 1° 간격 (-45°..44°), 모두 range 1.0 m 인 스캔
srf::msgs::LaserScan ring() {
  srf::msgs::LaserScan scan;
  scan.angle_min = -45.0 * 3.14159265358979 / 180.0;
  scan.angle_increment = 1.0 * 3.14159265358979 / 180.0;
  scan.range_min = 0.05;
  scan.range_max = 3.5;
  scan.ranges.assign(90, 1.0F);
  return scan;
}
}  // namespace

SRF_TEST(scan_object_filter_clears_only_points_near_targets) {
  const auto scan = ring();
  srf::msgs::Transform identity;
  identity.rotation.w = 1.0;
  // 정면 1 m 에 대상 하나: 그 점 (각도 0°, 인덱스 45) 근처만 지워진다 (반지름 0.1 m → ±5.7° 정도)
  const auto out = ScanObjectFilter::filtered(scan, identity, {{1.0, 0.0, 0.1}});
  CHECK(std::isinf(out.ranges[45]));
  CHECK(std::isinf(out.ranges[43]) && std::isinf(out.ranges[47]));  // ±2°: 대상 반경 안
  CHECK_NEAR(1.0, out.ranges[10], 1e-6);                             // 멀리 떨어진 점은 그대로 (벽·기억에 없는 것)
  CHECK_NEAR(1.0, out.ranges[80], 1e-6);
}

SRF_TEST(scan_object_filter_leaves_scan_alone_without_targets_and_keeps_invalid_points) {
  auto scan = ring();
  scan.ranges[3] = std::numeric_limits<float>::infinity();  // 이미 안 맺힌 점
  scan.ranges[4] = 9.0F;                                    // range_max 밖
  srf::msgs::Transform identity;
  identity.rotation.w = 1.0;
  const auto none = ScanObjectFilter::filtered(scan, identity, {});
  CHECK(none.ranges == scan.ranges);
  const auto some = ScanObjectFilter::filtered(scan, identity, {{1.0, 0.0, 0.18}});
  CHECK(std::isinf(some.ranges[3]));
  CHECK_NEAR(9.0, some.ranges[4], 1e-6);  // 범위 밖 값은 건드리지 않는다
}

SRF_TEST(scan_object_filter_uses_map_from_scan_transform) {
  const auto scan = ring();
  // 스캔 프레임이 map 에서 x 로 5 m 떨어져 있다: 대상은 map (6, 0) = 스캔 앞 1 m
  srf::msgs::Transform shifted;
  shifted.translation.x = 5.0;
  shifted.rotation.w = 1.0;
  const auto out = ScanObjectFilter::filtered(scan, shifted, {{6.0, 0.0, 0.1}});
  CHECK(std::isinf(out.ranges[45]));
  const auto miss = ScanObjectFilter::filtered(scan, shifted, {{1.0, 0.0, 0.1}});  // 변환을 안 쓰면 이 자리에 맞는다
  CHECK_NEAR(1.0, miss.ranges[45], 1e-6);
}
