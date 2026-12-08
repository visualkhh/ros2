#include "realsense_sensor.hpp"

#include <cstdio>
#include <cstring>
#include <utility>
#include <vector>

#include "hardwares/realsense/realsense_camera.hpp"
#include "srf/msgs.hpp"
#include "srf/qos.hpp"

namespace srf_recycling_ws {

namespace {

std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

}  // namespace

RealSenseSensor::RealSenseSensor(srf::Context& context, RealSenseCamera& device,
                                 std::string color_topic, std::string depth_topic,
                                 std::string color_frame, std::string depth_frame,
                                 std::string diagnostics_topic, double depth_period)
    : srf::sensor::Sensor(context), device_(device), color_topic_(std::move(color_topic)),
      depth_topic_(std::move(depth_topic)), color_frame_(std::move(color_frame)),
      depth_frame_(std::move(depth_frame)), diagnostics_topic_(std::move(diagnostics_topic)),
      depth_period_(depth_period > 0.0 ? depth_period : 0.2) {}

bool RealSenseSensor::is_connected() const { return device_.is_connected(); }

bool RealSenseSensor::read(double time, double period) {
  (void)period;
  const double stamp = now();

  if (auto frame = device_.take_color()) {
    srf::msgs::Image message;
    message.header = srf::msgs::Header{frame->stamp > 0.0 ? frame->stamp : stamp, color_frame_};  // 찍은 시각
    message.width = frame->width;
    message.height = frame->height;
    message.encoding = std::move(frame->encoding);
    message.step = frame->step;
    message.data = std::move(frame->data);
    if (!color_topic_.empty()) {
      context().topics().publish<srf::msgs::Image>(color_topic_, std::move(message),
                                                     srf::QOS_SENSOR_DATA);
    }
    ++color_published_;
  }

  // 확인 주기는 스트림보다 빠르다 (새 프레임만 꺼낸다). 문턱을 주기 그대로 두면 확인 시각이 흔들려 프레임을 건너뛴다 (15 Hz 가 9 Hz) → 3/4 주기
  if (time - last_depth_ >= 0.75 * depth_period_) {
    if (auto frame = device_.take_depth()) {
      srf::msgs::Image message;
      message.header = srf::msgs::Header{frame->stamp > 0.0 ? frame->stamp : stamp, depth_frame_};  // 찍은 시각
      message.width = frame->width;
      message.height = frame->height;
      message.encoding = std::move(frame->encoding);
      message.step = frame->step;
      message.data = std::move(frame->data);
      if (!depth_topic_.empty()) {
        // viz 용 (_viz): 3 장에 한 장 (10 Hz) · 가로세로 반 — 원본 16UC1 424x240 30 Hz 는 49 Mbps 라 WiFi (실측 ~30 Mbps) 를 혼자 다 먹어
        //   viz 의 color 까지 10 fps 로 떨어졌다 (실기 2026-12-08). 검출기 · 미션은 로봇 안에서 원본을 그대로 쓴다
        if (depth_published_ % 3 == 0 && message.encoding == "16UC1" && message.width >= 2 && message.height >= 2) {
          srf::msgs::Image half;
          half.header = message.header;
          half.encoding = message.encoding;
          half.width = message.width / 2;
          half.height = message.height / 2;
          half.step = half.width * 2;
          half.data.resize(static_cast<std::size_t>(half.step) * half.height);
          for (std::uint32_t y = 0; y < half.height; ++y)
            for (std::uint32_t x = 0; x < half.width; ++x)
              std::memcpy(&half.data[static_cast<std::size_t>(y) * half.step + x * 2], &message.data[static_cast<std::size_t>(2 * y) * message.step + 4 * x], 2);
          context().topics().publish<srf::msgs::Image>(depth_topic_ + "_viz", std::move(half), srf::QOS_SENSOR_DATA);
        }
        context().topics().publish<srf::msgs::Image>(depth_topic_, std::move(message),
                                                       srf::QOS_SENSOR_DATA);
      }
      ++depth_published_;
      last_depth_ = time;  // 꺼낸 프레임 기준 — 프레임이 없던 확인은 문턱을 미루지 않는다
    }
  }

  update_rates(time);
  if (time - last_diagnostics_ >= 1.0) {
    publish_diagnostics(time);
    last_diagnostics_ = time;
  }
  return device_.is_connected();
}

void RealSenseSensor::update_rates(double time) {
  if (last_rate_time_ < 0.0) {
    last_rate_time_ = time;
    rate_color_ = color_published_;
    rate_depth_ = depth_published_;
    return;
  }
  const double elapsed = time - last_rate_time_;
  if (elapsed < 1.0) {
    return;
  }
  color_rate_ = static_cast<double>(color_published_ - rate_color_) / elapsed;
  depth_rate_ = static_cast<double>(depth_published_ - rate_depth_) / elapsed;
  rate_color_ = color_published_;
  rate_depth_ = depth_published_;
  last_rate_time_ = time;
}

void RealSenseSensor::publish_diagnostics(double time) {
  const RealSenseStats stats = device_.stats();
  if (stats.serial.empty() && !stats.running) {
    return;  // 카메라가 아예 없는 구성이면 diagnostics를 만들지 않는다.
  }
  srf::msgs::DiagnosticStatus status;
  status.name = "RealSense D435";
  status.hardware_id = stats.serial;
  const bool fresh = stats.color_age <= 2.0 || stats.depth_age <= 2.0;
  if (!stats.running) {
    status.level = 2;
    status.message = "disconnected";
  } else if (!fresh) {
    status.level = 1;
    status.message = "no frames";
  } else {
    status.level = 0;
    status.message = "streaming";
  }
  status.values = {
      {"serial", stats.serial.empty() ? "-" : stats.serial},
      {"firmware", stats.firmware.empty() ? "-" : stats.firmware},
      {"frames", std::to_string(stats.frames)},
      {"color_frames", std::to_string(stats.color_frames)},
      {"depth_frames", std::to_string(stats.depth_frames)},
      {"color_fps", fixed(color_rate_, 1)},
      {"depth_fps", fixed(depth_rate_, 1)},
      {"color_age", fixed(stats.color_age, 2)},
      {"depth_age", fixed(stats.depth_age, 2)},
      {"color_topic", color_topic_},
      {"depth_topic", depth_topic_},
  };
  srf::msgs::DiagnosticArray array;
  array.header = srf::msgs::Header{now(), color_frame_};
  array.status.push_back(std::move(status));
  if (!diagnostics_topic_.empty()) {
    context().topics().publish<srf::msgs::DiagnosticArray>(
        diagnostics_topic_, std::move(array), srf::QOS_DEFAULT);
  }
  (void)time;
}

}  // namespace srf_recycling_ws
