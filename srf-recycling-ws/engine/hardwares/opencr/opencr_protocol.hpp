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

// 토크를 켜고 끌 때 컨트롤러가 붙들고 있던 옛 팔 명령 (수납 자세 등) 은 버린다 — 토크를 켜면 지금 자세에서 걸려야지 옛 자세로 가면 안 된다 (사용자 2026-12-10).
//   컨트롤러는 마지막 명령을 50 ms 마다 다시 쓴다. mark(i): 그 관절의 마지막 입력을 옛 것으로. filter: 옛 것과 같은 값은 NaN (안 보냄), 달라지면 (새 명령) 그때부터 통과
struct StaleArmCommand {
  static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
  std::array<double, 5> last{kNaN, kNaN, kNaN, kNaN, kNaN};
  std::array<double, 5> stale{kNaN, kNaN, kNaN, kNaN, kNaN};
  void mark(std::size_t i) { stale[i] = last[i]; }
  std::array<double, 5> filter(std::array<double, 5> position) {
    for (std::size_t i = 0; i < position.size(); ++i) {
      if (!std::isfinite(position[i])) continue;
      last[i] = position[i];
      if (!std::isfinite(stale[i])) continue;
      if (std::abs(position[i] - stale[i]) <= (i == 4 ? 0.0005 : 0.001)) position[i] = kNaN;
      else stale[i] = kNaN;
    }
    return position;
  }
};

// C,<left rad/s>,<right rad/s>
std::string format_command(double left, double right);
std::string error_text(int code);

}  // namespace srf_recycling_ws
