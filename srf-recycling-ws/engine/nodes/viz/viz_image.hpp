#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "srf/node.hpp"

namespace srf_recycling_ws {

// viz (PC) 로 보낼 카메라 영상만 줄여서 따로 낸다. 원본 토픽 (검출 · VLA · bag 이 쓴다) 은 그대로.
//   <color>/compressed  color JPEG — 이미 JPEG 이면 바이트 그대로, rgb8 이면 인코딩
//   <depth>/compressed  depth 를 1/2 로 줄여 0.2 m(파랑) ~ 3.0 m(빨강) 로 칠한 JPEG (camera.js 범례와 같은 색)
//   파라미터 viz_image.fps (기본 10, 0 = 끔) · viz_image.jpeg_quality (기본 70)
// 원본 (color JPEG + depth 640x360 16UC1, 30 fps) 을 Wi-Fi 로 viz 에 다 보내면 링크가 포화된다.
// viz 는 Camera 탭을 볼 때만 이 토픽을 구독한다 (게이트웨이 topic/lease) — 아무도 안 보면 로봇은 인코딩만 하고 보내지 않는다.
class VizImage final : public srf::Node {
 public:
  VizImage(srf::Context& context, const std::string& color_topic, const std::string& depth_topic);

 private:
  void on_image(const srf::msgs::Image& message, int index);

  srf::Parameter<double> fps_;
  srf::Parameter<std::int64_t> quality_;
  std::array<std::string, 2> out_topics_;
  std::array<double, 2> last_{-1e9, -1e9};  // 마지막으로 낸 벽시계 (초) — 시뮬 배속과 무관하게 대역만 본다
  double encode_ms_ = 0.0;                   // 인코딩 시간 합 (로그: Pi 실측)
  int encoded_ = 0;
  double last_log_ = 0.0;
  srf::Subscription<srf::msgs::Image> color_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
};

}  // namespace srf_recycling_ws
