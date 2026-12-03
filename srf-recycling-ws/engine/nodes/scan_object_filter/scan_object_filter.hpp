#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf_recycling_ws {

// 분리수거 대상 (캔·페트·종이) 은 라이다에 맺혀도 장애물이 아니다: 치우러 가는 물체다. 그대로 두면 로컬 costmap 의 장애물과
// 충돌 감시의 정지 구역이 되어 로봇이 대상 앞에서 서 버린다 ("앞 경로가 벽에 닿는다", 정체 25 s).
// 이 노드는 scan 을 받아 object_marker 가 추적하는 대상 물체 (kind=dynamic, category=can|pet|paper) 근처의 점만 지워 (inf) 새 토픽으로 낸다.
// 상자 (obstacle)·벽·사람은 그대로 남아 계속 장애물이다. 로컬 costmap 과 충돌 감시가 이 토픽을 구독한다.
//   shortcut: 대상 위치는 Pi 바닥 투영이라 수 cm~20 cm 틀린다 → 반지름을 넉넉히 (0.18 m). 대상 바로 옆의 상자 점도 일부 지워질 수 있다. 위치가 더 정확해지면 줄인다.
//   map TF 가 없으면 (SLAM 시작 직후) 필터하지 않고 그대로 낸다 (안전한 쪽: 전부 장애물).
// topic:   scan (구독) · map_markers (구독) · scan_localcostmap (발행)
// param:   scan_in ("scan"), scan_out ("scan_localcostmap"), markers_topic ("map_markers"), map_frame ("map"), clear_radius (m, 0.18)
class ScanObjectFilter final : public srf::Node {
 public:
  explicit ScanObjectFilter(srf::Context& context, std::map<std::string, srf::ParamValue> parameters = {});

  // 테스트·재사용: 스캔의 점 (map 좌표) 이 대상 반경 안이면 그 인덱스를 inf 로. 대상 위치 목록은 map 좌표.
  static srf::msgs::LaserScan filtered(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& map_from_scan,
                                       const std::vector<std::pair<double, double>>& targets, double radius);

 private:
  void on_markers(const srf::msgs::MapMarkers& markers);
  void on_scan(const srf::msgs::LaserScan& scan);

  srf::Parameter<std::string> scan_out_;
  srf::Parameter<std::string> map_frame_;
  srf::Parameter<double> clear_radius_;
  std::mutex mutex_;
  std::vector<std::pair<double, double>> targets_;  // map 좌표
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
};

}  // namespace srf_recycling_ws
