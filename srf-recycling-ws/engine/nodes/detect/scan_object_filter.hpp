#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf_recycling_ws {

// 미는 물체 (박스) 와 치우러 가는 물체 (캔·페트·종이) 는 라이다에 맺혀도 Nav2 에게는 장애물이 아니다.
// 그대로 두면 로컬 costmap 이 그것을 돌아가는 길을 내고 (가고 싶은 길이 아니다), 대상 앞에서는 서 버린다.
// 이 노드는 scan 을 받아 object_detector 가 올린 물체 (srf map_marker 의 휘발성 마커 — map_markers 토픽, kind=dynamic · owner=object_detector) 둘레의 점만 지워 (inf) 새 토픽으로 낸다.
//   → Nav2 로컬 costmap 은 물체가 없을 때의 길을 내고, mission 은 원본 scan 으로 가는 길의 박스를 보고 팔로 민다.
//   벽·사람·기억에 없는 것·회수통 (category=bin) 은 그대로 장애물. 충돌 감시는 원본 scan 을 본다 (안전).
//   map TF 가 없으면 (SLAM 시작 직후) 지우지 않고 그대로 낸다 (안전한 쪽: 전부 장애물).
// topic:   scan (구독) · map_markers (구독) · scan_localcostmap (발행)
// param:   scan_in ("scan"), scan_out ("scan_localcostmap"), markers_topic ("map_markers"), owner ("object_detector"), map_frame ("map"),
//          clear_radius (m, 0.15 — 마커에 radius 속성이 없을 때),
//          body_frame ("base_link"), body_min_x · body_max_x · body_half_width (몸 네모 안 점도 지운다 — 상판 위 물체)
class ScanObjectFilter final : public srf::Node {
 public:
  struct Target {
    double x = 0.0, y = 0.0;  // map
    double radius = 0.15;
  };

  explicit ScanObjectFilter(srf::Context& context, std::map<std::string, srf::ParamValue> parameters = {});

  // 시험·재사용: 스캔 점 (map 좌표) 이 어느 물체 반경 안이면 그 인덱스를 inf 로
  static srf::msgs::LaserScan filtered(const srf::msgs::LaserScan& scan, const srf::msgs::Transform& map_from_scan,
                                       const std::vector<Target>& targets);

 private:
  void on_markers(const srf::msgs::MapMarkers& markers);
  void on_scan(const srf::msgs::LaserScan& scan);

  srf::Parameter<std::string> scan_out_;
  srf::Parameter<std::string> map_frame_;
  srf::Parameter<double> clear_radius_;
  srf::Parameter<std::string> owner_;  // 이 owner 의 dynamic 마커만 지운다 (object_detector 가 올린 것)
  srf::Parameter<std::string> body_frame_;  // 몸 네모 안 점을 지운다 (Nav2 footprint_clearing 처럼) — 몸 네모 (body_frame 좌표, 실제 몸 + 1 cm)
  srf::Parameter<double> body_min_x_;
  srf::Parameter<double> body_max_x_;
  srf::Parameter<double> body_half_width_;
  std::mutex mutex_;
  std::vector<Target> targets_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
};

}  // namespace srf_recycling_ws
