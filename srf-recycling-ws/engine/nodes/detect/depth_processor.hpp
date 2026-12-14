#pragma once

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "detect_ignore.hpp"
#include "gripper_mask.hpp"
#include "perception.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

// 손목 RealSense 깊이 가공 노드 (사용자 2026-12-14 — 깊이 후처리를 한곳에서, 단일 책임): 원본 깊이를 한 번 가공해 앱이 받을 것을 낸다.
//   입력  camera/depth/image_rect_raw (원본, 깊이 카메라 자리 · 화각) · camera/color/image_raw (크기 · 시각) · TF
//   처리  거르기 (그리퍼 마스크 · 로봇 몸 영역 · 범위 밖) → 걸러진 깊이로 바닥 평면 맞춤 (floor_fit) → 컬러에 맞춰 정렬 (detector::process_depth)
//   출력  camera/depth/image_rect_raw/process (Image 16UC1 mm, 컬러 크기 · 컬러 화각, frame_id = camera_color_optical_frame_fitted)
//         camera/depth/image_rect_raw/process/pose (String JSON): {"stamp", "frame", "floor_fit": on, "fitted", "angle_deg", "dz_cm", "base_from_camera": {t, q}}
//         TF base_link → camera_color_optical_frame_fitted (그 장의 고친 컬러 카메라 자세 — 바닥 맞춤을 끄면 camera_color_optical_frame 과 같다)
//   서비스 depth_processor/set_floor_fit (SetBool) — 설정 파일 (*_realsense_ignore.json depth.floor_fit) 값을 덮는다 (viz RealSense 패널)
//   받는 쪽 (검출기 · 미션 · VLA) 은 가공 깊이와 그 frame_id 의 TF 로 3D 를 잰다 — 같은 장을 모두 같은 자세로
namespace srf_recycling_ws {

class DepthProcessor final : public srf::Node {
 public:
  struct Options {
    std::string color_topic = "camera/color/image_raw";
    std::string depth_topic = "camera/depth/image_rect_raw";
    std::string color_frame = "camera_color_optical_frame";
    std::string depth_frame = "camera_depth_optical_frame";
    std::string ignore_path;        // *_realsense_ignore.json (depth: gripper_mask · body · floor_fit)
    std::string gripper_mask_path;  // 그리퍼 무시 영역 (depth 영상 좌표)
    detector::CameraModel camera;   // 원본 화각
  };
  static constexpr const char* kTopic = "camera/depth/image_rect_raw/process";
  static constexpr const char* kPoseTopic = "camera/depth/image_rect_raw/process/pose";
  static constexpr const char* kFrame = "camera_color_optical_frame_fitted";

  DepthProcessor(srf::Context& context, Options options);
  ~DepthProcessor() override;
  DepthProcessor(const DepthProcessor&) = delete;
  DepthProcessor& operator=(const DepthProcessor&) = delete;

 private:
  void loop();
  Options options_;
  detector::DetectIgnore ignore_;
  detector::GripperMask gripper_mask_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::unique_ptr<srf::TransformBroadcaster> tf_broadcaster_;
  srf::Subscription<srf::msgs::Image> color_subscription_, depth_subscription_;
  std::mutex mutex_;
  std::condition_variable cv_;
  std::optional<srf::msgs::Image> color_, depth_;  // 마지막 것 (mutex_)
  std::atomic<int> floor_fit_override_{-1};       // -1 = 설정 파일대로, 0 끔, 1 켬
  std::atomic<bool> closing_{false};
  double logged_ = -1e9;
  std::thread worker_;
};

}  // namespace srf_recycling_ws
