#pragma once

#include <memory>
#include <string>

#include "realsense_camera.hpp"

namespace srf_recycling_ws {

// Intel RealSense D435. UVC 비디오 스트림을 librealsense2로 읽어
// 워커 스레드에서 color는 decimation + JPEG, depth는 16UC1 raw로 가공해
// 최신 프레임만 보관한다. take_color/take_depth는 캐시 복사만 한다.
// 토픽 발행/프레임/진단은 Sensor 레이어(RealSenseSensor)가 담당한다.
class RealSenseDevice final : public RealSenseCamera {
 public:
  struct Options {
    // D435가 안정적으로 지원하는 스트림은 640x480이다.
    // 발행 전에 color/depth를 decimation해서 Pi 대역폭과 JPEG 비용을 줄인다.
    // depth 스트림 크기. 4:3 모드는 640x480 뿐이라 화각(depth_hfov 등)을 그대로 두려면 바꾸지 않는다.
    int width = 640;
    int height = 480;
    // color 스트림 크기: 처음부터 발행 크기(320x240)로 받는다 — librealsense 가 640x480 RGB 를 변환하고
    // 우리가 다시 줄이는 일이 없다. color_decimation 은 이 크기에서 더 줄일 때만 쓴다 (기본 1).
    int color_width = 320;
    int color_height = 240;
    int fps = 15;
    int jpeg_quality = 70;
    int color_decimation = 1;  // 320x240 그대로 JPEG
    int depth_decimation = 4;  // 640x480 -> 160x120 16UC1
    bool enable_color = true;
    bool enable_depth = true;
    // depth 후처리 (librealsense): spatial · temporal 로 잔구멍 · 떨림을 줄인다 (사용자 2026-12-11).
    //   hole-filling 은 쓰지 않는다 — 너무 가까워 못 잰 그리퍼 · 바로 앞 바닥을 둘레의 먼 값 (3 m) 으로 채워 없는 거리를 지어냈다 (실기 2026-12-11)
    bool depth_filter = true;
    // 비우면 첫 장치를 쓴다. 여러 대일 때만 지정한다.
    std::string serial;
  };

  RealSenseDevice();
  explicit RealSenseDevice(Options options);
  ~RealSenseDevice() override;

  RealSenseDevice(const RealSenseDevice&) = delete;
  RealSenseDevice& operator=(const RealSenseDevice&) = delete;

  void start() override;
  void stop() override;
  void connect() override;
  void disconnect() override;
  [[nodiscard]] bool is_connected() const override;

  [[nodiscard]] std::optional<RealSenseImage> take_color() override;
  [[nodiscard]] std::optional<RealSenseImage> take_depth() override;
  [[nodiscard]] RealSenseStats stats() const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace srf_recycling_ws
