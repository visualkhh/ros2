#include "hardwares/realsense/simulator_realsense.hpp"

#include "render/gpu_renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>
#include <vector>

#include "hardwares/realsense/d435_depth.hpp"
#include "realsense_srf/frame_encode.hpp"
#include "world/recycling_world.hpp"

namespace srf_recycling_ws::sim {

namespace {

using Clock = std::chrono::steady_clock;

double seconds_since(Clock::time_point time) {
  return std::chrono::duration<double>(Clock::now() - time).count();
}

}  // namespace

SimulatorRealSense::SimulatorRealSense(WafflePiArm& robot, const std::string& urdf_path, bool noisy,
                                       std::uint32_t seed, std::uint32_t width, std::uint32_t height)
    : robot_(robot), noisy_(noisy), width_(width < 32 ? 32 : width),
      height_(height < 24 ? 24 : height), rng_(seed),
      robot_mesh_(std::make_unique<render::RobotMesh>(urdf_path)) {
  robot_mesh_->hide_link("end_effector_link");  // URDF 표시용 빨간 상자 (실물 카메라에는 없다)
  robot_.set_camera_callback([this](double time) { render(time); });
}

SimulatorRealSense::~SimulatorRealSense() {
  stop();
  robot_.set_camera_callback({});
}

void SimulatorRealSense::start() {
  if (running_.exchange(true)) {
    return;
  }
  if (!worker_.joinable()) {
    worker_ = std::thread([this] { worker_loop(); });
  }
}

void SimulatorRealSense::stop() {
  running_.store(false);
  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    worker_stop_ = true;
    job_.reset();
  }
  job_cv_.notify_all();
  if (worker_.joinable()) {
    worker_.join();
  }
  worker_stop_ = false;
}

// 시뮬레이션 스레드: 장면을 복사해 큐에 넣기만 한다. 실제 래스터화는 worker_loop.
// 이렇게 해야 카메라 렌더(수십 ms)가 월드 스텝과 센서/제어 주기를 막지 않는다.
void SimulatorRealSense::render(double time) {
  if (!running_.load()) {
    return;
  }
  const auto* world = robot_.world;
  if (world == nullptr) {
    return;
  }
  // 장면: 재활용 월드면 방·매트·수거함·물품을 그대로, 아니면 벽은 상자·물체는 원기둥으로.
  instances_.clear();
  if (const auto* recycling = dynamic_cast<const RecyclingWorld*>(world)) {
    recycling->add_render_instances(instances_);
  } else {
    for (const auto& wall : world->walls()) {
      instances_.push_back({render::make_box(wall.half_x * 2, wall.half_y * 2, wall.height),
                            render::Pose::translation(wall.center_x, wall.center_y, wall.height / 2) * render::Pose::yaw(wall.yaw),
                            render::solid({0.85F, 0.84F, 0.80F})});
    }
    instances_.push_back({render::make_box(20.0, 20.0, 0.01), render::Pose::translation(0, 0, -0.005),
                          render::solid({0.66F, 0.66F, 0.68F})});
    for (const auto& object : world->objects()) {
      if (object.get() == &robot_ || object->radius <= 0.0 || object->height <= 0.0) {
        continue;
      }
      instances_.push_back({render::make_cylinder(object->radius, object->height),
                            render::Pose::translation(object->pose.x, object->pose.y, object->z + object->height / 2),
                            render::solid({static_cast<float>(object->color[0]), static_cast<float>(object->color[1]),
                                           static_cast<float>(object->color[2])})});
    }
  }
  // 로봇 자신(URDF 메시): 팔·그리퍼가 카메라에 보인다.
  const auto joints = robot_.joint_positions();
  robot_mesh_->add_instances(robot_.pose, joints, instances_);

  Job job;
  job.camera.width = static_cast<int>(width_);
  job.camera.height = static_cast<int>(height_);
  d435::set_intrinsics(job.camera, d435::kColor640x360);
  const render::Pose color_pose = robot_mesh_->link_pose("camera_color_optical_frame", robot_.pose, joints);
  job.camera.world_from_optical = color_pose * mount_;
  job.depth_camera = d435::depth_camera(job.camera.world_from_optical * color_pose.inverse() *
                                        robot_mesh_->link_pose("camera_depth_optical_frame", robot_.pose, joints));
  job.stamp = time;  // 이 자세로 찍은 시각 (시뮬레이션 시각) — 영상에 붙여 TF 와 맞춘다
  job.instances = std::move(instances_);
  job.lighting = lighting_;
  job.options.supersample = 2;  // 계단 없이 (실제 센서 영상처럼)
  job.options.threads = 4;
  job.options.noise = noisy_ ? 0.008F : 0.0F;
  job.options.saturation = 0.6F;  // 실기 RealSense 컬러는 물빠진 색 (녹화 2026-12-09: 캔 빨강 R 135 · G 55 · B 45)
  job.options.blur = 0.7F;        // 실기 손목 영상 (2026-12-14) 같은 거리 바닥 무늬 선명도에 맞춘 값
  job.options.seed = submit_seq_.fetch_add(1, std::memory_order_relaxed) + 1;

  {
    std::lock_guard<std::mutex> lock(job_mutex_);
    if (worker_stop_) {
      return;
    }
    job_ = std::move(job);  // 렌더가 밀리면 이전 프레임은 버리고 최신만
  }
  job_cv_.notify_one();
}

void SimulatorRealSense::worker_loop() {
  render::Frame frame;
  while (true) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(job_mutex_);
      job_cv_.wait(lock, [this] { return worker_stop_ || job_.has_value(); });
      if (worker_stop_ || !job_.has_value()) {
        return;
      }
      job = std::move(*job_);
      job_.reset();
    }

    const auto t0 = Clock::now();
    const std::string backend = render::render_camera(job.camera, job.instances, job.lighting, frame, job.options);

    realsense_srf::RealSenseImage color;
    color.width = width_;
    color.height = height_;
    color.encoding = "rgb8";  // 패널 · vla_demos 는 rgb8 (snapshot_color). 엔진으로는 take_color 가 JPEG 로 바꿔 낸다
    color.step = width_ * 3;
    color.data = frame.rgb;
    color.stamp = job.stamp;
    // depth: 왼쪽 IR 자리·화각으로 따로 그린다 (640x360, d435_depth.hpp — dataset 도구와 같다)
    const auto depth_mm = d435::render_depth(job.depth_camera, job.instances, job.lighting, job.options, noisy_ ? &rng_ : nullptr, depth_sigma_);
    realsense_srf::RealSenseImage depth;
    depth.width = d435::kDepthWidth;
    depth.height = d435::kDepthHeight;
    depth.encoding = "16UC1";
    depth.step = d435::kDepthWidth * 2;
    depth.stamp = job.stamp;
    depth.data.resize(depth_mm.size() * 2);
    for (std::size_t i = 0; i < depth_mm.size(); ++i) {
      const auto mm = depth_mm[i];
      depth.data[i * 2 + 0] = static_cast<std::uint8_t>(mm & 0xFFu);  // 16UC1 little-endian
      depth.data[i * 2 + 1] = static_cast<std::uint8_t>((mm >> 8) & 0xFFu);
    }

    const auto now = Clock::now();
    // 카메라 한 벌 (color + depth) 그리는 데 든 시간 — 시뮬레이터 카메라 fps 의 상한
    render_ms_ += std::chrono::duration<double, std::milli>(now - t0).count();
    if (++render_count_ == 150) {
      std::fprintf(stderr, "[realsense] 카메라 렌더 %s: 한 벌 평균 %.1f ms\n", backend.c_str(), render_ms_ / render_count_);
      render_ms_ = 0;
      render_count_ = 0;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    color_ = std::move(color);
    depth_ = std::move(depth);
    ++color_seq_;
    ++depth_seq_;
    ++frames_;
    ++color_frames_;
    ++depth_frames_;
    color_time_ = now;
    depth_time_ = now;
  }
}

std::optional<realsense_srf::RealSenseImage> SimulatorRealSense::take_color() {
  realsense_srf::RealSenseImage color;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (color_seq_ == color_taken_ || color_.data.empty()) {
      return std::nullopt;
    }
    color_taken_ = color_seq_;
    color = color_;
  }
  // 실기 (RealSenseDevice) 처럼 JPEG 로 낸다 — raw rgb8 (675 KB) 로 내면 검출기 왕복이 3 배 (819 vs 257 ms) 라 rs 검출이 6 fps 였다
  color.data = realsense_srf::encode_jpeg_rgb(color.data.data(), color.width, color.height, color.step, 70);
  color.encoding = "jpeg";
  color.step = 0;
  return color;
}

std::optional<realsense_srf::RealSenseImage> SimulatorRealSense::take_depth() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_seq_ == depth_taken_ || depth_.data.empty()) {
    return std::nullopt;
  }
  depth_taken_ = depth_seq_;
  return depth_;
}

std::optional<realsense_srf::RealSenseImage> SimulatorRealSense::snapshot_color() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (color_.data.empty()) {
    return std::nullopt;
  }
  return color_;
}

std::optional<realsense_srf::RealSenseImage> SimulatorRealSense::snapshot_depth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_.data.empty()) {
    return std::nullopt;
  }
  return depth_;
}

realsense_srf::RealSenseStats SimulatorRealSense::stats() const {
  realsense_srf::RealSenseStats result;
  std::lock_guard<std::mutex> lock(mutex_);
  result.running = running_.load();
  result.frames = frames_;
  result.color_frames = color_frames_;
  result.depth_frames = depth_frames_;
  result.color_age = color_frames_ > 0 ? seconds_since(color_time_) : 1e9;
  result.depth_age = depth_frames_ > 0 ? seconds_since(depth_time_) : 1e9;
  result.serial = "sim";
  result.firmware = "sim";
  result.product = "Simulated D435";
  return result;
}

std::string SimulatorRealSense::noise_summary() const {
  if (!noisy_) {
    return "off";
  }
  char buffer[128];
  std::snprintf(buffer, sizeof(buffer), "depth sigma=%.1fmm %ux%u@%.0fHz",
                depth_sigma_ * 1000.0, width_, height_, 1.0 / WafflePiArm::kCameraPeriod);
  return buffer;
}

}  // namespace srf_recycling_ws::sim
