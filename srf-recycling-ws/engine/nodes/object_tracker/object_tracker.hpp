#pragma once

#include <array>
#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "../recycler/perception.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// 물체 추적기 (검출기와 미션 사이의 층).
//   새 영상(찍은 시각이 붙은 color + depth)마다 검출기 서버에 묻고, 검출 하나하나를 그 영상 시각의 TF 로 역투영해
//   odom 좌표 3D 위치·실제 크기(m)로 추적한다 (같은 종류·가까운 자리면 같은 물체).
//   검출 사이에는 로봇·팔이 움직인 만큼 지금 카메라 자세로 다시 투영해 화면 상자를 예측한다.
//   화면 안에 있어야 할 물체가 연달아 안 보이면 (집어 갔다 · 치웠다) 목록에서 뺀다.
// topic: objects/tracked (String JSON, 15 Hz) —
//   {"stamp","frame_stamp"(마지막으로 검출한 영상 시각),"width","height",
//    "tracks":[{"id","category","label","odom":[x,y,z],"base":[x,y,z](지금 base_link),"size":[w,h](m),
//               "bbox":[..](지금 카메라 자세로 예측, 화면 밖이면 null),"detected":bool(마지막 영상에서 검출됨),
//               "detected_bbox":[..](그 검출 상자),"age"(마지막으로 본 뒤 s),"hits"}],
//    "tags":[{"id","bbox","center"}](마지막 영상의 AprilTag),"gripper":[u,v](그리퍼 끝이 화면에 비친 자리)}
class ObjectTracker final : public srf::Node {
 public:
  struct Options {
    std::string detect_url = "http://127.0.0.1:8768/detect";
    double detect_timeout = 5.0;
    std::string color_topic = "camera/color/image_raw";
    std::string depth_topic = "camera/depth/image_rect_raw";
    std::string camera_frame = "camera_color_optical_frame";
    std::string fixed_frame = "odom";
    recycler::CameraModel camera;
    double publish_period = 1.0 / 15.0;
  };

  ObjectTracker(srf::Context& context, Options options);
  ~ObjectTracker();

 private:
  struct Track {
    int id = 0;
    std::string category, label;
    srf::msgs::Vector3 odom;       // 고정 좌표 위치 (물품 중심 · 회수통 앞면 · 장애물 앞면)
    std::array<double, 2> size{};  // 실제 가로·세로 (m), 검출 상자에서
    double last_seen = 0.0;
    int hits = 0;
    int misses = 0;                // 화면 안에 있어야 하는데 연달아 못 본 횟수
    bool detected = false;         // 마지막 처리한 영상에서 검출됨
    std::array<double, 4> detected_bbox{};
  };

  void worker();                   // 새 영상 → 검출 → 추적 갱신
  void process(const srf::msgs::Image& color, const srf::msgs::Image& depth);
  void publish_tracks();           // 지금 자세로 예측해 objects/tracked
  std::optional<srf::msgs::Transform> camera_in_fixed(std::optional<double> stamp) const;  // fixed ← camera
  static double gate(const std::string& category);

  Options options_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::Image> color_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  srf::Timer publish_timer_;

  mutable std::mutex mutex_;
  std::condition_variable cv_;
  srf::msgs::Image color_, depth_;
  double processed_stamp_ = -1.0;  // 마지막으로 검출한 color 영상 시각
  bool depth_seen_ = false;
  std::vector<Track> tracks_;
  std::vector<recycler::Tag> tags_;
  int next_id_ = 1;
  std::uint32_t width_ = 0, height_ = 0;
  std::string last_error_;

  std::atomic<bool> stop_{false};
  std::thread worker_;
};

}  // namespace srf_recycling_ws
