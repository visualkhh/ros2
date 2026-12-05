#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <thread>

#include "hardwares/realsense/simulator_realsense.hpp"
#include "srf/simulator/worlds/maze_world.hpp"
#include "robot/waffle_pi_arm.hpp"

#include "test_framework.hpp"

SRF_TEST(sim_realsense_renders_color_and_depth) {
  srf::simulator::MazeWorld world(3, 42);
  auto robot = std::make_unique<srf_recycling_ws::sim::WafflePiArm>(false, 42, SRF_RECYCLING_WS_URDF_PATH);
  auto* model = static_cast<srf_recycling_ws::sim::WafflePiArm*>(world.add(std::move(robot)));
  srf_recycling_ws::sim::SimulatorRealSense camera(*model, SRF_RECYCLING_WS_URDF_PATH, false, 42, 64, 48);
  camera.start();
  for (int step = 0; step < 4; ++step) {
    world.step(0.05);
  }

  // 카메라 래스터화는 워커 스레드에서 비동기로 끝난다 → 첫 프레임을 잠깐 기다린다.
  std::optional<srf_recycling_ws::RealSenseImage> color;
  std::optional<srf_recycling_ws::RealSenseImage> depth;
  for (int i = 0; i < 200 && (!color || !depth); ++i) {
    if (!color) {
      color = camera.take_color();
    }
    if (!depth) {
      depth = camera.take_depth();
    }
    if (!color || !depth) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  CHECK(color.has_value());
  CHECK(depth.has_value());  if (color && depth) {
    CHECK_EQ(64u, color->width);
    CHECK_EQ(48u, color->height);
    CHECK_EQ(std::string("rgb8"), color->encoding);
    CHECK_EQ(64u * 3u, color->step);
    CHECK_EQ(64u * 48u * 3u, color->data.size());
    CHECK_EQ(std::string("16UC1"), depth->encoding);
    CHECK_EQ(424u, depth->width);  // depth 는 렌더 크기와 무관하게 실기 D435 depth 스트림과 같은 424x240 으로 나간다
    CHECK_EQ(240u, depth->height);
    CHECK_EQ(424u * 2u, depth->step);
    CHECK_EQ(424u * 240u * 2u, depth->data.size());
    bool has_depth = false;
    for (std::size_t index = 0; index < depth->data.size(); index += 2) {
      const std::uint16_t millimeters =
          static_cast<std::uint16_t>(depth->data[index]) |
          static_cast<std::uint16_t>(depth->data[index + 1] << 8);
      if (millimeters > 0) {
        has_depth = true;
        break;
      }
    }
    CHECK(has_depth);
  }
  CHECK(!camera.take_color().has_value());
  CHECK(!camera.take_depth().has_value());

  const auto stats = camera.stats();
  CHECK(stats.running);
  CHECK(stats.frames > 0);
  CHECK_EQ(std::string("sim"), stats.serial);
}

SRF_TEST(sim_pi_camera_renders_jpeg_from_pi_camera_frame) {
  srf::simulator::MazeWorld world(3, 42);
  auto robot = std::make_unique<srf_recycling_ws::sim::WafflePiArm>(false, 42, SRF_RECYCLING_WS_URDF_PATH);
  auto* model = static_cast<srf_recycling_ws::sim::WafflePiArm*>(world.add(std::move(robot)));
  srf_recycling_ws::sim::SimulatorRealSense camera(*model, SRF_RECYCLING_WS_URDF_PATH, false, 42, 64, 48);
  srf_recycling_ws::sim::SimulatorPiCamera pi(camera);  // PiCamera 인터페이스 (엔진의 PiCameraSensor 가 쓴다)
  pi.start();
  CHECK_EQ(400, pi.width());
  CHECK_EQ(300, pi.height());
  for (int step = 0; step < 4; ++step) {
    world.step(0.05);
  }
  std::optional<srf_recycling_ws::PiCameraFrame> frame;
  for (int i = 0; i < 300 && !frame; ++i) {
    frame = pi.take();
    if (!frame) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  CHECK(frame.has_value());
  if (frame) {  // 다 받은 JPEG (SOI … EOI)
    const auto& jpeg = frame->jpeg;
    CHECK(jpeg.size() > 500);
    CHECK(jpeg[0] == 0xFF && jpeg[1] == 0xD8);
    CHECK(jpeg[jpeg.size() - 2] == 0xFF && jpeg[jpeg.size() - 1] == 0xD9);
    CHECK(frame->stamp > 0.0);  // 찍은 시각 (시뮬레이션 시각) — 엔진은 이것을 header.stamp 로 쓴다
    CHECK(frame->stamp <= 0.2 + 1e-9);
  }
  CHECK(!pi.take().has_value());  // 가져가면 비운다
  CHECK(camera.snapshot_pi_jpeg().has_value());  // 패널용 스냅샷은 가져가도 남는다
  CHECK(pi.stats().frames >= 1);
}
