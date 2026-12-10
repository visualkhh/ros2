#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace srf_recycling_ws::sim {

// OpenMANIPULATOR-X 기하 (URDF 링크 길이): 로봇(base_footprint) 기준 점 (x, y, z) 에 그리퍼 끝을 손목 pitch(아래로, rad) 로 두는
// 관절 1~4. 기계 범위 밖이면 nullopt. 시험·데이터 생성처럼 MoveIt 없이 팔을 어딘가로 보낼 때 쓴다 (손끝은 URDF 와 몇 cm 다를 수 있다).
inline std::optional<std::array<double, 4>> arm_ik(double x, double y, double z, double pitch) {
  constexpr double kPi = 3.14159265358979323846;
  // joint1 축: base_footprint 에서 x -0.080. joint1 = 0 이 몸 뒤 (URDF joint1 origin yaw π, 2026-12-09)
  const double q1 = std::atan2(-y, -(x + 0.080));
  const double X = std::hypot(y, x + 0.080), Z = z - 0.1775;  // joint2 기준
  // 평면 2링크 + 손목: 높이각 α = e0 - q2 (link2, 길이 a), β = -(q2 + q3) (link3, b), 손끝 -pitch (link4+끝, c)
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  const double wx = X - c * std::cos(pitch), wz = Z + c * std::sin(pitch);
  const double cosine = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b);
  if (std::abs(cosine) > 1.0) return std::nullopt;
  const double gamma = std::acos(cosine);  // α - β (팔꿈치 위)
  const double alpha = std::atan2(wz, wx) + std::atan2(b * std::sin(gamma), a + b * std::cos(gamma));
  const double q2 = e0 - alpha, q3 = gamma - e0, q4 = pitch - q2 - q3;
  if (q2 < -kPi * 0.57 || q2 > kPi * 0.5 || q3 < -kPi * 0.3 || q3 > kPi * 0.44 || q4 < -kPi * 0.57 || q4 > kPi * 0.65) return std::nullopt;
  return std::array<double, 4>{q1, q2, q3, q4};
}

}  // namespace srf_recycling_ws::sim
