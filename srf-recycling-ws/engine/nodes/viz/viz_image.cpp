#include "viz_image.hpp"

#include <chrono>

#include "hardwares/realsense/frame_encode.hpp"
#include "srf/qos.hpp"

namespace srf_recycling_ws {

namespace {

double wall_seconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

}  // namespace

VizImage::VizImage(srf::Context& context, const std::string& color_topic, const std::string& depth_topic)
    : Node(context, "viz_image"),
      fps_(declare_parameter<double>("fps", 10.0, [](const double& v) { return v >= 0.0 && v <= 60.0; })),
      quality_(declare_parameter<std::int64_t>("jpeg_quality", 70, [](const std::int64_t& v) { return v >= 1 && v <= 100; })),
      out_topics_{color_topic + "/compressed", depth_topic + "/compressed"} {
  color_subscription_ = subscribe<srf::msgs::Image>(color_topic, [this](const srf::msgs::Image& m) { on_image(m, 0); }, srf::QOS_SENSOR_DATA);
  depth_subscription_ = subscribe<srf::msgs::Image>(depth_topic, [this](const srf::msgs::Image& m) { on_image(m, 1); }, srf::QOS_SENSOR_DATA);
}

void VizImage::on_image(const srf::msgs::Image& message, int index) {
  const double fps = fps_.value();
  const double now = wall_seconds();
  // 원본 (30 fps) 이 문턱 근처에서 흔들리면 프레임을 하나 더 건너뛴다 (10 fps 가 7.5 fps) → 3/4 주기 (realsense_sensor 와 같은 까닭)
  if (fps <= 0.0 || now - last_[index] < 0.75 / fps) return;
  const int quality = static_cast<int>(quality_.value());
  const auto start = std::chrono::steady_clock::now();
  srf::msgs::Image out;
  out.header = message.header;
  out.encoding = "jpeg";
  out.step = 0;
  if (index == 0 && message.encoding == "jpeg") {
    out.width = message.width;
    out.height = message.height;
    out.data = message.data;
  } else if (index == 0 && message.encoding == "rgb8") {
    out.width = message.width;
    out.height = message.height;
    out.data = encode_jpeg_rgb(message.data.data(), static_cast<int>(message.width), static_cast<int>(message.height),
                               static_cast<int>(message.step != 0 ? message.step : message.width * 3), quality);
  } else if (index == 1 && message.encoding == "16UC1") {
    constexpr int kFactor = 2;  // 640x360 → 320x180: viz 표시에는 넉넉하고 Pi 인코딩이 1/4
    out.width = message.width / kFactor;
    out.height = message.height / kFactor;
    out.data = encode_depth_jpeg(message.data.data(), static_cast<int>(message.width), static_cast<int>(message.height),
                                 static_cast<int>(message.step != 0 ? message.step : message.width * 2), kFactor, quality);
  }
  if (out.data.empty()) return;
  last_[index] = now;
  encode_ms_ += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  ++encoded_;
  publish<srf::msgs::Image>(out_topics_[static_cast<std::size_t>(index)], std::move(out), srf::QOS_SENSOR_DATA);
  if (now - last_log_ >= 60.0) {
    if (last_log_ > 0.0) logger().info("viz_image: %d 장 · 평균 %.2f ms (color 는 JPEG 그대로, depth 칠하기 + JPEG)", encoded_, encode_ms_ / encoded_);
    last_log_ = now;
    encode_ms_ = 0.0;
    encoded_ = 0;
  }
}

}  // namespace srf_recycling_ws
