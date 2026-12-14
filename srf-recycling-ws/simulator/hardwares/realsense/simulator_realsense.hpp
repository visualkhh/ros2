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

#include "hardwares/realsense/d435_depth.hpp"
#include "realsense_srf/realsense_camera.hpp"
#include "render/scene_renderer.hpp"
#include "robot/waffle_pi_arm.hpp"

namespace srf_recycling_ws::sim {

using Bytes = std::vector<std::uint8_t>;

// 시뮬레이터의 D435 스텁. URDF 로봇 메시(관절 FK)와 월드(재활용 월드면 방·수거함·물품)를
// 3D 소프트웨어 렌더러로 camera_color_optical_frame에서 그려 color(RGB8)/depth(16UC1, mm)를 만든다.
// 실기와 같은 RealSenseCamera 인터페이스를 쓴다.
// 렌더는 WafflePiArm::tick의 camera callback(시뮬레이션 스레드)에서 장면만 복사해 큐에 넣고,
// 실제 래스터화는 워커 스레드가 한다 — 카메라 렌더가 월드 스텝/센서 주기를 막지 않는다.
class SimulatorRealSense final : public realsense_srf::RealSenseCamera {
 public:
  SimulatorRealSense(WafflePiArm& robot, const std::string& urdf_path, bool noisy = true,
                     std::uint32_t seed = 42, std::uint32_t width = 640, std::uint32_t height = 360);
  ~SimulatorRealSense() override;

  SimulatorRealSense(const SimulatorRealSense&) = delete;
  SimulatorRealSense& operator=(const SimulatorRealSense&) = delete;

  void start() override;
  void stop() override;
  void connect() override { start(); }
  void disconnect() override { stop(); }
  [[nodiscard]] bool is_connected() const override { return running_.load(); }

  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_color() override;
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> take_depth() override;
  [[nodiscard]] realsense_srf::RealSenseStats stats() const override;

  // Qt 패널용. Sensor가 가져간 프레임과 무관하게 최신 프레임을 복사해서 준다.
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> snapshot_color() const;
  [[nodiscard]] std::optional<realsense_srf::RealSenseImage> snapshot_depth() const;
  [[nodiscard]] std::string noise_summary() const;
  // 진실 화면이 같은 로봇 메시를 쓴다 (한 번만 읽는다).
  [[nodiscard]] const render::RobotMesh& robot_mesh() const { return *robot_mesh_; }
  // 손목 카메라 장착 오차 흉내 (color 광학 프레임 기준 · depth 도 같이 옮겨 둘 사이는 그대로). URDF 는 그대로, 렌더만 — vla_demos 가 회차마다.
  //   render() 와 같은 시뮬레이션 스레드에서 부른다
  void set_mount_offset(const render::Pose& color_from_mounted) { mount_ = color_from_mounted; }

 private:
  struct Job {
    std::vector<render::Instance> instances;
    render::Camera camera;        // color (RGB 센서)
    render::Camera depth_camera;  // depth (왼쪽 IR 센서: RGB 에서 15 mm 옆, 화각 87° — 실기 D435 처럼 따로)
    render::Lighting lighting;
    render::RenderOptions options;
    double stamp = 0.0;  // 찍은 시각 (시뮬레이션)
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
  realsense_srf::RealSenseImage color_;
  realsense_srf::RealSenseImage depth_;
  std::uint64_t color_seq_ = 0;
  std::uint64_t depth_seq_ = 0;
  std::uint64_t color_taken_ = 0;
  std::uint64_t depth_taken_ = 0;
  std::uint64_t frames_ = 0;
  double render_ms_ = 0;  // 워커 스레드만 쓴다
  int render_count_ = 0;
  std::uint64_t color_frames_ = 0;
  std::uint64_t depth_frames_ = 0;
  std::chrono::steady_clock::time_point color_time_{};
  std::chrono::steady_clock::time_point depth_time_{};

  double depth_sigma_ = d435::kDepthSigma;

  std::unique_ptr<render::RobotMesh> robot_mesh_;
  std::vector<render::Instance> instances_;
  render::Lighting lighting_;
  render::Pose mount_;  // 기본 = 그대로
};

}  // namespace srf_recycling_ws::sim
