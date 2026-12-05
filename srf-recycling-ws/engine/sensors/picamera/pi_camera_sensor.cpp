#include "pi_camera_sensor.hpp"

#include <cstdio>
#include <utility>

#include "hardwares/picamera/pi_camera.hpp"
#include "srf/msgs.hpp"
#include "srf/qos.hpp"

namespace srf_recycling_ws {

PiCameraSensor::PiCameraSensor(srf::Context& context, PiCamera& device, std::string topic, std::string frame,
                               std::string diagnostics_topic)
    : srf::sensor::Sensor(context), device_(device), topic_(std::move(topic)), frame_(std::move(frame)),
      diagnostics_topic_(std::move(diagnostics_topic)) {}

bool PiCameraSensor::is_connected() const { return device_.is_connected(); }

bool PiCameraSensor::read(double time, double period) {
  (void)period;
  if (auto frame = device_.take()) {
    srf::msgs::Image message;
    message.header = srf::msgs::Header{frame->stamp > 0.0 ? frame->stamp : now(), frame_};  // 찍은 시각
    message.width = static_cast<std::uint32_t>(device_.width());
    message.height = static_cast<std::uint32_t>(device_.height());
    message.encoding = "jpeg";
    message.data = std::move(frame->jpeg);
    context().topics().publish<srf::msgs::Image>(topic_, std::move(message), srf::QOS_SENSOR_DATA);
    ++published_;
  }
  if (last_rate_time_ < 0.0) last_rate_time_ = time;
  if (time - last_rate_time_ >= 1.0) {
    fps_ = static_cast<double>(published_ - rate_published_) / (time - last_rate_time_);
    rate_published_ = published_;
    last_rate_time_ = time;
  }
  if (time - last_diagnostics_ >= 1.0) {
    last_diagnostics_ = time;
    const PiCameraStats stats = device_.stats();
    srf::msgs::DiagnosticStatus status;
    status.name = "Pi Camera";
    status.level = stats.running ? 0 : stats.frames > 0 ? 1 : 2;  // 0 정상 · 1 끊김 · 2 아직 한 장도 없다
    status.message = stats.running ? "streaming" : stats.frames > 0 ? "no frames" : "waiting";
    char text[32];
    status.values = {{"frames", std::to_string(stats.frames)}, {"topic", topic_}};
    std::snprintf(text, sizeof(text), "%.1f", fps_);
    status.values.emplace_back("fps", text);
    std::snprintf(text, sizeof(text), "%.2f", stats.age);
    status.values.emplace_back("age", text);
    srf::msgs::DiagnosticArray array;
    array.header = srf::msgs::Header{now(), frame_};
    array.status.push_back(std::move(status));
    context().topics().publish<srf::msgs::DiagnosticArray>(diagnostics_topic_, std::move(array), srf::QOS_DEFAULT);
  }
  return device_.is_connected();
}

}  // namespace srf_recycling_ws
