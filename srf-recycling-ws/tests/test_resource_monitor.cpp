// 장비 자원 모니터: /proc 텍스트 읽기 (실제 장비 없이)
#include "nodes/resource_monitor/resource_monitor.hpp"
#include "test_framework.hpp"

SRF_TEST(resource_monitor_cpu_percent_from_proc_stat) {
  using namespace srf_recycling_ws;
  // user nice system idle iowait irq softirq steal
  const auto before = parse_proc_stat("cpu  100 0 100 700 100 0 0 0 0 0\ncpu0 50 0 50 350 50 0 0 0 0 0\ncpu1 50 0 50 350 50 0 0 0 0 0\nintr 1\n");
  const auto after = parse_proc_stat("cpu  200 0 200 750 150 0 0 0 0 0\ncpu0 100 0 100 375 75 0 0 0 0 0\ncpu1 100 0 100 375 75 0 0 0 0 0\nintr 2\n");
  CHECK_EQ(static_cast<std::size_t>(3), before.size());  // 전체 + 코어 2
  // 전체: total +300, idle(+iowait) +100 → busy 200 → 66.7 %
  CHECK_NEAR(66.67, cpu_percent(before[0], after[0]), 0.01);
  CHECK_NEAR(0.0, cpu_percent(after[0], after[0]), 1e-9);  // 시간이 안 흘렀으면 0
}

SRF_TEST(resource_monitor_parses_meminfo) {
  const auto mem = srf_recycling_ws::parse_meminfo("MemTotal:  4096000 kB\nMemFree: 100 kB\nMemAvailable:  1024000 kB\nSwapTotal: 2048000 kB\nSwapFree: 2048000 kB\n");
  CHECK_NEAR(4000.0, mem.total_mb, 1e-6);
  CHECK_NEAR(1000.0, mem.available_mb, 1e-6);
  CHECK_NEAR(2000.0, mem.swap_total_mb, 1e-6);
  CHECK_NEAR(2000.0, mem.swap_free_mb, 1e-6);
}
