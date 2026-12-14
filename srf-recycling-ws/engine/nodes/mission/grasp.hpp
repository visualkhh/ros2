#pragma once

// 미션 MoveIt 집기의 계산 — mission_manager (arm_to · skill_pick_depth · 3D lockon 마커 접근 · 다시 놓기) 와
//   VLA 조교 (simulator/tools/vla_demos.cpp --pick-only, 2026-12-14) 가 같은 것을 쓴다
#include <algorithm>
#include <cmath>
#include <vector>

#include "nodes/mission/mission_policy.hpp"
#include "srf/msgs.hpp"

namespace srf_recycling_ws {

constexpr double kArmYawX = 0.08;  // joint1 축이 base_link 뒤 0.08 m

// 손끝 (base_link) 을 그 pitch (rad, 아래로 +) 로 둘 수 있나 — OpenMANIPULATOR-X 기하 (v1 arm_reaches, simulator/robot/arm_ik.hpp 와 같다)
inline bool arm_reaches(const srf::msgs::Point& tcp, double pitch, double footprint_z) {
  constexpr double kPi = 3.14159265358979323846;
  const double X = std::hypot(tcp.y, tcp.x + 0.080), Z = tcp.z - footprint_z - 0.1775;
  const double a = std::hypot(0.024, 0.128), e0 = std::atan2(0.128, 0.024), b = 0.124, c = 0.126;
  const double wx = X - c * std::cos(pitch), wz = Z + c * std::sin(pitch);
  const double cosine = (wx * wx + wz * wz - a * a - b * b) / (2 * a * b);
  if (std::abs(cosine) > 1.0) return false;
  const double gamma = std::acos(cosine);
  const double alpha = std::atan2(wz, wx) + std::atan2(b * std::sin(gamma), a + b * std::cos(gamma));
  const double q2 = e0 - alpha, q3 = gamma - e0, q4 = pitch - q2 - q3;
  return q2 >= -kPi * 0.57 && q2 <= kPi * 0.5 && q3 >= -kPi * 0.3 && q3 <= kPi * 0.44 && q4 >= -kPi * 0.57 && q4 <= kPi * 0.65;
}

// 쥘 손끝 높이 (바닥 위, m): 선 것은 윗면 standing_grip_below_m 아래 (가운데보다 낮게는 안, standing_max_z_m 위로는 안), 누운 것은 높이의 30 %
inline double grip_height(const MissionPolicy::Pick& k, double top, bool standing) {
  return standing ? std::min(k.standing_max_z_m, std::max(top / 2.0, top - k.standing_grip_below_m)) : std::clamp(top * 0.3, k.lie_z_min_m, k.lie_z_max_m);
}

// arm_to 가 MoveIt 에 줄 손목 각 (deg) 차례: -60 ~ 90° 5° 간격 중 기구학으로 닿는 것을 prefer 에 가까운 차례로 4 개까지 (MoveIt 계획이 느리다).
//   하나도 없으면 60° 한 번 (모델 차이 — 그래도 MoveIt 에)
inline std::vector<double> wrist_order(const srf::msgs::Point& tcp, double prefer, double footprint_z) {
  std::vector<double> order;
  for (double pitch = -60.0; pitch <= 90.0; pitch += 5.0)
    if (arm_reaches(tcp, pitch * 3.14159265358979323846 / 180.0, footprint_z)) order.push_back(pitch);
  std::stable_sort(order.begin(), order.end(), [&](double a, double b) { return std::abs(a - prefer) < std::abs(b - prefer); });
  if (order.size() > 4) order.resize(4);
  if (order.empty()) order = {60.0};
  return order;
}

}  // namespace srf_recycling_ws
