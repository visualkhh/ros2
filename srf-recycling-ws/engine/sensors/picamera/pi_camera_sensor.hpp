#pragma once

#include <cstdint>
#include <string>

#include "srf/context.hpp"
#include "srf/sensor/sensor.hpp"

namespace srf_recycling_ws {

class PiCamera;

// Pi 카메라의 Sensor 논리 레이어: 최신 JPEG 를 Image(encoding=jpeg) 로 발행하고, 1초마다 diagnostics 에 상태를 남긴다.
class PiCameraSensor final : public srf::sensor::Sensor {
 public:
  PiCameraSensor(srf::Context& context, PiCamera& device, std::string topic = "pi_camera/image_raw",
                 std::string frame = "pi_camera_optical_frame", std::string diagnostics_topic = "diagnostics");

  [[nodiscard]] bool is_connected() const override;
  bool read(double time, double period) override;

  [[nodiscard]] std::uint64_t published() const { return published_; }

 private:
  PiCamera& device_;
  std::string topic_;
  std::string frame_;
  std::string diagnostics_topic_;
  double last_diagnostics_ = -1.0;
  double last_rate_time_ = -1.0;
  std::uint64_t published_ = 0;
  std::uint64_t rate_published_ = 0;
  double fps_ = 0.0;
};

}  // namespace srf_recycling_ws
