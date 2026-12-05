#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "srf/hardware/hardware.hpp"

namespace srf_recycling_ws {

// MJPEG 바이트 스트림에서 JPEG 한 장씩 잘라낸다 (SOI FF D8 … EOI FF D9).
// 엔트로피 데이터는 FF 를 FF 00 으로 쓰므로 데이터 안에 FF D9 가 나오지 않는다.
// shortcut: APPn 에 든 썸네일의 FF D9 는 못 거른다 (rpicam-vid mjpeg 는 EXIF 가 없다), EXIF 를 쓰게 되면 세그먼트 길이로 건너뛴다.
class JpegFrameSplitter {
 public:
  void push(const std::uint8_t* data, std::size_t size);
  // 다 받은 가장 오래된 한 장. 없으면 nullopt.
  [[nodiscard]] std::optional<std::vector<std::uint8_t>> pop();

 private:
  std::vector<std::uint8_t> buffer_;
};

// JPEG 한 장과 찍은 시각.
struct PiCameraFrame {
  std::vector<std::uint8_t> jpeg;
  // 찍은 시각 (초, 엔진 시계와 같은 기준: 실기 = 시스템 시각, 시뮬레이터 = 시뮬레이션 시각). 0 = 모름 (그러면 받은 시각을 쓴다)
  double stamp = 0.0;
};

struct PiCameraStats {
  bool running = false;  // rpicam-vid 가 살아 있고 최근 3 s 안에 프레임이 왔다
  std::uint64_t frames = 0;
  double age = 0.0;  // 마지막 프레임 이후 s (프레임이 없었으면 0)
};

// Pi CSI 카메라 장치 인터페이스. 실기 RpicamCamera 와 시뮬레이터 SimulatorPiCamera 가 같이 쓴다.
// Hardware 는 물리 계층만, 토픽 발행은 PiCameraSensor 가 한다.
class PiCamera : public srf::hardware::Hardware {
 public:
  // 새 JPEG 가 있을 때만 (가져가면 비운다). 크기는 width() x height() — JPEG 헤더는 읽지 않는다.
  [[nodiscard]] virtual std::optional<PiCameraFrame> take() = 0;
  [[nodiscard]] virtual PiCameraStats stats() const = 0;
  [[nodiscard]] virtual int width() const = 0;
  [[nodiscard]] virtual int height() const = 0;
};

// 실기: Raspberry Pi CSI 카메라 (IMX219 등). libcamera 를 직접 쓰지 않고 `rpicam-vid --codec mjpeg` 를 자식 프로세스로 띄워
// ISP·화이트밸런스가 된 JPEG 를 받는다 (Ubuntu 에서 apt 로 설치: rpicam-apps). 죽으면 2 s 뒤 다시 띄운다.
class RpicamCamera final : public PiCamera {
 public:
  struct Options {
    int width = 640;
    int height = 480;
    int fps = 15;
    int quality = 70;
    std::string command = "rpicam-vid";
  };

  RpicamCamera();
  explicit RpicamCamera(Options options);
  ~RpicamCamera() override;

  RpicamCamera(const RpicamCamera&) = delete;
  RpicamCamera& operator=(const RpicamCamera&) = delete;

  void start() override;
  void stop() override;
  void connect() override {}     // 자식 프로세스 수명은 start()/stop() 이 맡는다
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override;

  [[nodiscard]] std::optional<PiCameraFrame> take() override;
  [[nodiscard]] PiCameraStats stats() const override;
  [[nodiscard]] int width() const override;
  [[nodiscard]] int height() const override;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace srf_recycling_ws
