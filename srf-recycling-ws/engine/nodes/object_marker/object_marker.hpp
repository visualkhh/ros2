#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// VLM 이 본 물체 → 지도 마커 (kind=dynamic, owner=object_marker). 탐사(SLAM)든 지도에서 위치 추정(localization)이든 항상 돈다.
//   service object_marker/observe (vlm 노드가 5 s 마다, 탐사 중에는 더 자주 async 로 부른다; vlm/objects 와 같은 JSON) 를 받아:
//     · 같은 자리(merge_radius 안, 종류가 달라도)면 같은 물체 → 위치는 이동 평균, 종류는 많이 본 쪽 (VLM 이 캔/기타/불명을 오가도 마커는 하나)
//     · 새 자리면 새 마커 seen_<종류>_<번호>
//     · 마커 자리를 깊이 카메라로 직접 본다 (2 Hz, 화면 안 · 0.3~1.6 m): 거기 바닥 위로 솟은 덩어리가 있으면 위치를 그 덩어리로 갱신,
//       max_depth_missed 번 연속 없으면 마커를 지운다 (치워졌다). 깊이가 아직 안 들어오면 VLM 이 max_missed 번 못 잡을 때 지운다.
//   vlm/objects 의 fixtures (바구니 bin_can·bin_pet·bin_paper, 매트 work_mat) 도 같은 이름의 마커 + <이름>_approach 접근 자세로 유지한다
//     (kind drop/pick, owner=object_marker, dynamic=true). 자리가 바뀌면 따라가고 (깊이로 4번 못 보면 삭제), 지도에 원래 있던 같은 이름 마커는 건드리지 않는다.
//     매트는 평평해서 깊이로 못 확인한다 → 삭제하지 않는다.
//   지도를 불러오면 그 안의 내 (owner=object_marker) dynamic 마커를 이어받는다 (다시 봤을 때 없으면 지울 수 있게). 사람이 지운 마커는 추적도 그만둔다.
// service: object_marker/observe (String JSON → Bool)
// topic:   map_markers (구독) · service map_marker/upsert · map_marker/remove (호출)
// param:   merge_radius (m, 0.15), max_missed (3), max_depth_missed (4)
class ObjectMarkers final : public srf::Node {
 public:
  struct Camera {  // 깊이 카메라 (vlm 노드와 같은 값)
    std::string frame = "camera_color_optical_frame";
    std::string depth_topic = "camera/depth/image_rect_raw";
    double depth_hfov_deg = 87.0;
    double depth_vfov_deg = 58.0;
    // "보여야 하는 자리를 봤는데 없다"를 판단하는 카메라 (VLM 이 보는 카메라). 기본은 D435 color.
    std::string view_frame = "camera_color_optical_frame";
    double view_slope_x = 0.55, view_slope_y = 0.27;  // tan(수평·수직 반화각)
    double view_near = 0.3, view_far = 1.6;           // 믿고 "없다"고 셀 수 있는 거리 (m)
    bool vision_removal_always = false;               // true 면 depth 가 있어도 영상으로 센다 (Pi 카메라 VLM)
  };
  explicit ObjectMarkers(srf::Context& context) : ObjectMarkers(context, Camera{}) {}
  ObjectMarkers(srf::Context& context, Camera camera, std::map<std::string, srf::ParamValue> parameters = {});
  ~ObjectMarkers() override;

  ObjectMarkers(const ObjectMarkers&) = delete;
  ObjectMarkers& operator=(const ObjectMarkers&) = delete;

 private:
  struct Track {
    std::string name, label;
    std::map<std::string, int> votes;  // 종류 → 본 횟수
    double x = 0.0, y = 0.0, z = 0.0;
    int count = 0;
    int missed = 0;        // VLM 이 시야 안에서 못 잡은 연속 횟수 (깊이가 없을 때만 쓴다)
    int depth_missed = 0;  // 깊이로 그 자리를 봤는데 솟은 덩어리가 없던 연속 횟수
    double created = 0.0;
    std::string fixture;  // 바구니·매트 (이름이 정해진 고정 시설)면 "bin"/"mat", 물체면 빈 문자열
    double ax = 0.0, ay = 0.0, ayaw = 0.0;  // 시설 앞 접근 자세 (map)
  };

  void on_objects(const srf::Json& message);
  void on_markers(const srf::msgs::MapMarkers& markers);
  void on_depth(const srf::msgs::Image& depth);
  static std::string top_category(const Track& track);
  // 실제 물체 크기 (m, x·y·z) — 3D 뷰·카메라 박스용. 라벨(제품)이 있으면 그 치수, 없으면 종류의 대표 치수
  static srf::msgs::Vector3 size_of(const Track& track);
  [[nodiscard]] srf::msgs::MapMarker marker_of(const Track& track) const;
  [[nodiscard]] static srf::msgs::MapMarker approach_of(const Track& track);
  void add_markers(srf::msgs::MapMarkers& out, const Track& track) const;  // 마커 + (시설이면) 접근 자세
  static void add_removed(std::vector<std::string>& out, const Track& track);
  // map_marker 서비스 호출은 동기(blocking)라 구독 콜백에서 부르지 않고 전용 스레드가 순서대로 보낸다 (upsert → remove 순서 유지)
  void upsert_later(srf::msgs::MapMarkers changed);
  void remove_later(std::string name);
  void enqueue(std::function<void()> job);

  srf::Parameter<double> merge_radius_;
  Camera camera_;
  srf::Parameter<double> max_missed_;
  srf::Parameter<double> max_depth_missed_;
  bool depth_seen_ = false;  // 깊이가 들어오면 삭제는 깊이가 맡는다 (VLM 은 놓치는 일이 많다)
  std::mutex mutex_;
  std::vector<Track> tracks_;
  int next_ = 1;
  std::set<std::string> foreign_;  // 내가 안 만든 같은 이름의 시설 마커 (지도에 원래 있던 것) — 건드리지 않는다
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  std::mutex jobs_mutex_;
  std::condition_variable jobs_cv_;
  std::deque<std::function<void()>> jobs_;
  bool stopping_ = false;
  std::thread worker_;  // 마지막 멤버: 위 상태가 다 만들어진 뒤에 시작한다
};

}  // namespace srf_recycling_ws
