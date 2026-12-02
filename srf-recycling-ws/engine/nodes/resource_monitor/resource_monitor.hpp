#pragma once

#include <chrono>
#include <cstdint>
#include <string>
#include <vector>

#include "srf/node.hpp"
#include "srf/time/timer.hpp"

namespace srf_recycling_ws {

// /proc/stat 의 cpu 줄 하나 (jiffies)
struct CpuTimes {
  std::uint64_t busy = 0;
  std::uint64_t total = 0;
};

struct MemInfo {
  double total_mb = 0;
  double available_mb = 0;
  double swap_total_mb = 0;
  double swap_free_mb = 0;
};

// "cpu  user nice system idle iowait irq softirq steal ..." 줄과 "cpuN ..." 줄들을 읽는다. [0] = 전체, [1..] = 코어.
[[nodiscard]] std::vector<CpuTimes> parse_proc_stat(const std::string& text);
// 두 시점 사이의 사용률 % (total 이 늘지 않았으면 0)
[[nodiscard]] double cpu_percent(const CpuTimes& before, const CpuTimes& after);
[[nodiscard]] MemInfo parse_meminfo(const std::string& text);

// 이 장비(그리고 이 프로세스)의 CPU · RAM · swap · 온도 · load · (NVIDIA 가 있으면) GPU 를 주기적으로 diagnostics 로 낸다.
// 장비 하나에 상태 하나("Resources"). 센서·로봇 상태가 같은 diagnostics 토픽에 내는 것과 같은 방식이라 viz 는 그대로 보여 준다.
class ResourceMonitor final : public srf::Node {
 public:
  ResourceMonitor(srf::Context& context, std::string topic = "diagnostics", double period = 1.0);

 private:
  void sample();

  std::string topic_;
  std::string hostname_;
  srf::Timer timer_;
  std::vector<CpuTimes> last_cpu_;
  std::chrono::steady_clock::time_point last_time_{};
  std::uint64_t last_process_ticks_ = 0;
  std::uint64_t samples_ = 0;
  bool gpu_available_ = true;  // shortcut: nvidia-smi 가 한 번 실패하면 다시 시도하지 않는다 (GPU 를 나중에 꽂는 경우는 재시작)
  std::vector<std::pair<std::string, std::string>> gpu_values_;
};

}  // namespace srf_recycling_ws
