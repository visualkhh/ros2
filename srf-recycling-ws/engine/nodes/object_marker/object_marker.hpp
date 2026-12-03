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
//     · 같은 자리(merge_radius 안, 종류가 달라도)면 같은 물체 → 위치는 이번 관찰로 덮어쓰고 (camera/fov 가 없으면 이동 평균), 종류는 많이 본 쪽 (VLM 이 캔/기타/불명을 오가도 마커는 하나)
//     · 새 자리면 새 마커 seen_<종류>_<번호>
//     · 깊이는 쓰지 않는다. 마커를 만들고 갱신하고 지우는 것은 VLM 이 본 카메라(Pi)의 검출뿐이다 (아래 화각 콘 동기화).
//   vlm/objects 의 fixtures (바구니 bin_can·bin_pet·bin_paper, 매트 work_mat) 도 같은 이름의 마커 + <이름>_approach 접근 자세로 유지한다
//     (kind drop/pick, owner=object_marker, dynamic=true). 자리가 바뀌면 따라가고, 지도에 원래 있던 같은 이름 마커는 건드리지 않는다.
//     시설은 고정이라 사라졌다고 지우지 않는다 (자리가 바뀌면 같은 이름 마커가 따라간다).
//   지도를 불러오면 그 안의 내 (owner=object_marker) dynamic 마커를 이어받는다. 옛날에 본 것이라 오늘은 달라져 있을 수 있으니, 그 공간이 화각 콘에
//   들어오면 아래 동기화가 바로잡는다. 사람이 지운 마커는 추적도 그만둔다.
//   지도(map)의 빈 칸이 아닌 곳 (벽 안·벽 밖·미지) 에서 검출된 것은 마커로 만들지 않는다 (Pi 바닥 투영이 벽 너머로 튈 때). 지도가 아직 없으면 검사하지 않는다.
//   화각 콘 동기화: VLM 이 보는 카메라의 화각·거리를 latched 토픽 camera/fov 에서 받으면 (viz 가 그리는 콘과 같은 값), 콘 안의 마커는
//   이번 관찰이 정답이다 — 이번에 검출된 것은 위치를 갱신하고 (이름은 유지) 검출되지 않은 것은 바로 지운다. 콘 밖은 건드리지 않는다.
//   camera/fov 가 아직 없으면 위의 view_* 상수와 max_missed 번 연속 못 본 뒤 삭제로 대신한다.
// service: object_marker/observe (String JSON → Bool) · object_marker/clear (내가 만든 마커를 전부 지운다: 탐사로 새 지도를 만들기 직전에 coordinator 가 부른다)
// topic:   camera/fov · map_markers (구독) · service map_marker/upsert · map_marker/remove (호출)
// param:   merge_radius (m, 0.15), max_missed (3: camera/fov 가 없을 때만 쓴다)
class ObjectMarkers final : public srf::Node {
 public:
  struct Camera {
    // "보여야 하는 자리를 봤는데 없다"를 판단하는 카메라 (VLM 이 보는 카메라). 기본은 D435 color.
    // view_slope_*·view_near/far 는 camera/fov 토픽이 아직 없을 때만 쓰는 대비값이다 (토픽이 오면 그 화각·거리를 쓴다).
    std::string view_frame = "camera_color_optical_frame";
    double view_slope_x = 0.55, view_slope_y = 0.27;  // tan(수평·수직 반화각)
    double view_near = 0.3, view_far = 1.6;           // 믿고 "없다"고 셀 수 있는 거리 (m)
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
    int missed = 0;  // VLM 이 시야(콘) 안에서 못 잡은 연속 횟수
    double created = 0.0;
    std::string fixture;  // 바구니·매트 (이름이 정해진 고정 시설)면 "bin"/"mat", 물체면 빈 문자열
    double ax = 0.0, ay = 0.0, ayaw = 0.0;  // 시설 앞 접근 자세 (map)
  };

  struct Fov {  // camera/fov 에서 받은, view_frame 카메라의 화각 콘
    bool valid = false;
    double slope_x = 0.0, slope_y = 0.0, range_m = 0.0;  // tan(반화각), 거리
  };
  void on_objects(const srf::Json& message);
  [[nodiscard]] bool free_at(double x, double y) const;  // 지도의 빈 칸인가 (지도가 아직 없으면 true). mutex_ 를 쥔 채 부른다
  void on_markers(const srf::msgs::MapMarkers& markers);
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
  std::mutex mutex_;
  std::vector<Track> tracks_;
  int next_ = 1;
  std::set<std::string> foreign_;  // 내가 안 만든 같은 이름의 시설 마커 (지도에 원래 있던 것) — 건드리지 않는다
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::String> fov_subscription_;
  srf::Subscription<srf::msgs::OccupancyGrid> map_subscription_;
  srf::msgs::OccupancyGrid map_;  // mutex_ 로 보호
  bool map_seen_ = false;
  Fov fov_;  // mutex_ 로 보호
  std::mutex jobs_mutex_;
  std::condition_variable jobs_cv_;
  std::deque<std::function<void()>> jobs_;
  bool stopping_ = false;
  std::thread worker_;  // 마지막 멤버: 위 상태가 다 만들어진 뒤에 시작한다
};

}  // namespace srf_recycling_ws
