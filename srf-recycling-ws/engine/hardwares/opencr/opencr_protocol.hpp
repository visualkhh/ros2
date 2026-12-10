#pragma once

#include <array>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"

#include "opencr_device.hpp"

namespace srf_recycling_ws {

// "S,1,2,3" -> ("S", [1,2,3]). 숫자가 아닌 값이 있으면 nullopt (nan/inf는 숫자).
std::optional<std::pair<std::string, std::vector<double>>> split_line(const std::string& line);

std::optional<BoardStatus> parse_status(const std::vector<double>& values);
std::optional<srf::msgs::Imu> parse_imu(const std::vector<double>& values);
std::optional<std::pair<int, int>> parse_errors(const std::vector<double>& values);
std::optional<bool> arm_connected(const std::vector<double>& values);

// 자이로 바이어스: 펌웨어는 부팅 때 한 번만 잰다 — 그때 움직였으면 (전원이 나갔다 켜짐 등) 가만히 있어도 yaw 가 계속 돈다
//   (실기 2026-12-09: map↔odom 이 서 있는데 15°/s 로 돌았다). 바퀴가 0.5 s 넘게 서 있는 동안 1 s 시간상수로 따라가 뺀다
struct GyroBias {
  std::array<double, 3> bias{};
  int still = 0;
  void update(const std::array<double, 3>& gyro, bool wheels_still) {
    if (!wheels_still) {
      still = 0;
      return;
    }
    if (++still < 10) return;  // I 줄 20 Hz — 0.5 s 서 있은 뒤부터 (멈추는 순간의 흔들림은 빼고)
    for (std::size_t i = 0; i < 3; ++i) bias[i] += 0.05 * (gyro[i] - bias[i]);
  }
};

// C,<left rad/s>,<right rad/s>
std::string format_command(double left, double right);
std::string error_text(int code);

}  // namespace srf_recycling_ws
