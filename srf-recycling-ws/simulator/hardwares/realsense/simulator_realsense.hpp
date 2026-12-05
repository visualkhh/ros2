#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

#include "hardwares/picamera/pi_camera.hpp"
#include "hardwares/realsense/realsense_camera.hpp"
#include "render/scene_renderer.hpp"
#include "robot/waffle_pi_arm.hpp"

namespace srf_recycling_ws::sim {

using Bytes = std::vector<std::uint8_t>;

// 시뮬레이터의 D435 스텁. URDF 로봇 메시(관절 FK)와 월드(재활용 월드면 방·수거함·물품)를
// 3D 소프트웨어 렌더러로 camera_color_optical_frame에서 그려 color(RGB8)/depth(16UC1, mm)를 만든다.
// 실기와 같은 RealSenseCamera 인터페이스를 쓴다.
// 렌더는 WafflePiArm::tick의 camera callback(시뮬레이션 스레드)에서 장면만 복사해 큐에 넣고,
// 실제 래스터화는 워커 스레드가 한다 — 카메라 렌더가 월드 스텝/센서 주기를 막지 않는다.
class SimulatorRealSense final : public RealSenseCamera {
 public:
  SimulatorRealSense(WafflePiArm& robot, const std::string& urdf_path, bool noisy = true,
                     std::uint32_t seed = 42, std::uint32_t width = 424, std::uint32_t height = 240);
  ~SimulatorRealSense() override;

  SimulatorRealSense(const SimulatorRealSense&) = delete;
  SimulatorRealSense& operator=(const SimulatorRealSense&) = delete;

  void start() override;
  void stop() override;
  void connect() override { start(); }
  void disconnect() override { stop(); }
  [[nodiscard]] bool is_connected() const override { return running_.load(); }

  [[nodiscard]] std::optional<RealSenseImage> take_color() override;
  [[nodiscard]] std::optional<RealSenseImage> take_depth() override;
  [[nodiscard]] RealSenseStats stats() const override;

  // Qt 패널용. Sensor가 가져간 프레임과 무관하게 최신 프레임을 복사해서 준다.
  [[nodiscard]] std::optional<RealSenseImage> snapshot_color() const;
  [[nodiscard]] std::optional<RealSenseImage> snapshot_depth() const;
  [[nodiscard]] std::string noise_summary() const;
  // 차체 Pi 카메라 (pi_camera_optical_frame, 수평 62.2°, 400x300 (4:3)): 같은 장면 복사본에서 렌더마다 한 번 더 그린다 (kPiEvery).
  // JPEG 로 인코딩해 PiCamera 인터페이스(SimulatorPiCamera)가 가져간다. URDF 에 그 링크가 없으면 꺼진다.
  [[nodiscard]] std::optional<PiCameraFrame> take_pi_jpeg();
  [[nodiscard]] PiCameraStats pi_stats() const;
  // Qt 패널용: 가져가기(take)와 무관하게 마지막 JPEG 복사본
  [[nodiscard]] std::optional<std::vector<std::uint8_t>> snapshot_pi_jpeg() const;
  // 진실 화면이 같은 로봇 메시를 쓴다 (한 번만 읽는다).
  [[nodiscard]] const render::RobotMesh& robot_mesh() const { return *robot_mesh_; }

 private:
  struct Job {
    std::vector<render::Instance> instances;
    render::Camera camera;        // color (RGB 센서)
    render::Camera depth_camera;  // depth (왼쪽 IR 센서: RGB 에서 15 mm 옆, 화각 87° — 실기 D435 처럼 따로)
    render::Lighting lighting;
    render::RenderOptions options;
    double stamp = 0.0;  // 찍은 시각 (시뮬레이션)
    bool render_pi = false;
    render::Camera pi_camera;  // 차체 Pi 카메라 (같은 시각·같은 장면)
  };

  void render(double time);  // 시뮬레이션 스레드: 장면을 복사해 큐에 넣는다
  void worker_loop();        // 워커 스레드: 실제 래스터화

  WafflePiArm& robot_;
  const bool noisy_;
  const std::uint32_t width_;
  const std::uint32_t height_;
  std::mt19937 rng_;
  std::atomic<bool> running_{false};
  std::atomic<std::uint32_t> submit_seq_{0};

  std::thread worker_;
  std::mutex job_mutex_;
  std::condition_variable job_cv_;
  std::optional<Job> job_;
  bool worker_stop_ = false;

  mutable std::mutex mutex_;
  RealSenseImage color_;
  RealSenseImage depth_;
  std::uint64_t color_seq_ = 0;
  std::uint64_t depth_seq_ = 0;
  std::uint64_t color_taken_ = 0;
  std::uint64_t depth_taken_ = 0;
  std::uint64_t frames_ = 0;
  std::uint64_t color_frames_ = 0;
  std::uint64_t depth_frames_ = 0;
  std::chrono::steady_clock::time_point color_time_{};
  std::chrono::steady_clock::time_point depth_time_{};

  double depth_sigma_ = 0.005;

  bool pi_enabled_ = true;
  std::uint32_t pi_counter_ = 0;
  PiCameraFrame pi_frame_;  // 아직 take 하지 않은 것 (찍은 시각과 함께)
  Bytes pi_last_;   // 마지막 프레임 (패널용, take 와 무관)
  std::uint64_t pi_seq_ = 0;
  std::uint64_t pi_taken_ = 0;
  std::uint64_t pi_frames_ = 0;
  std::chrono::steady_clock::time_point pi_time_{};

  std::unique_ptr<render::RobotMesh> robot_mesh_;
  std::vector<render::Instance> instances_;
  render::Lighting lighting_;
};

// PiCamera 인터페이스 어댑터: 렌더는 SimulatorRealSense 가 하고, 이쪽은 가져가기만 한다 (엔진은 실기와 같은 PiCameraSensor 를 쓴다).
class SimulatorPiCamera final : public PiCamera {
 public:
  explicit SimulatorPiCamera(SimulatorRealSense& source) : source_(source) {}
  void start() override { source_.start(); }
  void stop() override {}  // 렌더 워커는 SimulatorRealSense 의 수명이다
  void connect() override {}
  void disconnect() override {}
  [[nodiscard]] bool is_connected() const override { return source_.is_connected(); }
  [[nodiscard]] std::optional<PiCameraFrame> take() override { return source_.take_pi_jpeg(); }
  [[nodiscard]] PiCameraStats stats() const override { return source_.pi_stats(); }
  [[nodiscard]] int width() const override { return 400; }
  [[nodiscard]] int height() const override { return 300; }

 private:
  SimulatorRealSense& source_;
};

}  // namespace srf_recycling_ws::sim
