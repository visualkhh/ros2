#pragma once

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// VLM 이 본 물체 → 지도 마커 (kind=observed, source=vlm). 탐사(SLAM)든 지도에서 위치 추정(localization)이든 항상 돈다.
//   vlm/objects (vlm 노드가 5 s 마다, 탐사 중에는 더 자주 낸다) 를 받아:
//     · 같은 자리(merge_radius 안, 종류가 달라도)면 같은 물체 → 위치는 이동 평균, 종류는 많이 본 쪽 (VLM 이 캔/기타/불명을 오가도 마커는 하나)
//     · 새 자리면 새 마커 seen_<종류>_<번호>
//     · 카메라가 마커 자리를 보고 있는데 (화면 안 · 0.3~1.6 m) max_missed 번 연속 안 잡히면 마커를 지운다 (치워졌다)
//   지도를 불러오면 그 안의 observed 마커를 이어받는다 (다시 봤을 때 없으면 지울 수 있게). 사람이 지운 마커는 추적도 그만둔다.
// topic:   vlm/objects (구독), map_markers (구독) · service map_marker/upsert · map_marker/remove (호출)
// param:   merge_radius (m, 0.15), max_missed (3)
class ObjectMarkers final : public srf::Node {
 public:
  explicit ObjectMarkers(srf::Context& context, std::map<std::string, srf::ParamValue> parameters = {});
  ~ObjectMarkers() override;

  ObjectMarkers(const ObjectMarkers&) = delete;
  ObjectMarkers& operator=(const ObjectMarkers&) = delete;

 private:
  struct Track {
    std::string name, label;
    std::map<std::string, int> votes;  // 종류 → 본 횟수
    double x = 0.0, y = 0.0, z = 0.0;
    int count = 0;
    int missed = 0;
    double created = 0.0;
  };

  void on_objects(const srf::Json& message);
  void on_markers(const srf::msgs::MapMarkers& markers);
  static std::string top_category(const Track& track);
  [[nodiscard]] srf::msgs::MapMarker marker_of(const Track& track) const;

  srf::Parameter<double> merge_radius_;
  srf::Parameter<double> max_missed_;
  std::mutex mutex_;
  std::vector<Track> tracks_;
  int next_ = 1;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::String> objects_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
};

}  // namespace srf_recycling_ws
