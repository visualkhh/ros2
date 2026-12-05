#include "hardwares/realsense/simulator_realsense.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <utility>
#include <vector>

#include "hardwares/realsense/frame_encode.hpp"
#include "world/recycling_world.hpp"

namespace srf_recycling_ws::sim {

namespace {

using Clock = std::chrono::steady_clock;

constexpr double kPi = 3.14159265358979323846;
constexpr double kHorizontalFov = 69.0 * kPi / 180.0;  // D435 color (69.4° × 42.5°)
constexpr double kDepthHorizontalFov = 87.0 * kPi / 180.0;  // D435 depth (87° × 58°) — 왼쪽 IR 센서 기준
// 깊이 최소 거리 (Min-Z): 848x480 에서 약 16.8 cm, 가로 해상도에 비례 (Intel D4xx 튜닝 가이드) → 424x240 약 8.4 cm. 그보다 가까우면 0 (값 없음)
constexpr double kDepthMinZ = 0.168 * 424.0 / 848.0;
constexpr double kDepthMaxZ = 10.0;

constexpr std::uint32_t kDepthWidth = 424, kDepthHeight = 240;  // 실기 D435 depth 스트림과 같은 크기 (color 는 렌더 크기 그대로)
constexpr std::uint32_t kPiEvery = 1;  // 시뮬 카메라 렌더마다 Pi 시점(400x300)도 그린다 (supersample 1 이라 가볍다). 부하가 크면 2~3으로
constexpr int kPiWidth = 400, kPiHeight = 300;  // Pi 카메라 V2 (IMX219) 4:3 전체 화각을 줄인 크기 (실기 run.cpp 기본과 같다)
constexpr double kPiHorizontalFov = 62.2 * kPi / 180.0;  // Pi 카메라 V2 (IMX219) 수평 화각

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
  job.camera.set_fov(kHorizontalFov);
  job.camera.world_from_optical = robot_mesh_->link_pose("camera_color_optical_frame", robot_.pose, joints);
  job.depth_camera.width = static_cast<int>(kDepthWidth);
  job.depth_camera.height = static_cast<int>(kDepthHeight);
  job.depth_camera.set_fov(kDepthHorizontalFov);
  job.depth_camera.world_from_optical = robot_mesh_->link_pose("camera_depth_optical_frame", robot_.pose, joints);
  job.stamp = time;  // 이 자세로 찍은 시각 (시뮬레이션 시각) — 영상에 붙여 TF 와 맞춘다
  if (pi_enabled_ && (pi_counter_++ % kPiEvery) == 0) {
    try {
      job.pi_camera.width = kPiWidth;
      job.pi_camera.height = kPiHeight;
      job.pi_camera.set_fov(kPiHorizontalFov);
      job.pi_camera.world_from_optical = robot_mesh_->link_pose("pi_camera_optical_frame", robot_.pose, joints);
      job.render_pi = true;
    } catch (const std::exception&) {
      pi_enabled_ = false;  // URDF 에 Pi 카메라가 없는 구성
    }
  }
  job.instances = std::move(instances_);
  job.lighting = lighting_;
  job.options.supersample = 2;  // 계단 없이 (실제 센서 영상처럼)
  job.options.threads = 4;
  job.options.noise = noisy_ ? 0.008F : 0.0F;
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

    render::render(job.camera, job.instances, job.lighting, frame, job.options);

    RealSenseImage color;
    color.width = width_;
    color.height = height_;
    color.encoding = "rgb8";
    color.step = width_ * 3;
    color.data = frame.rgb;
    color.stamp = job.stamp;
    // depth: 왼쪽 IR 자리·화각으로 따로 그린다 (424x240 그대로). Min-Z 보다 가깝거나 너무 멀면 0
    render::Frame depth_frame;
    render::RenderOptions depth_options = job.options;
    depth_options.supersample = 1;
    depth_options.noise = 0.0F;
    render::render(job.depth_camera, job.instances, job.lighting, depth_frame, depth_options);
    RealSenseImage depth;
    depth.width = kDepthWidth;
    depth.height = kDepthHeight;
    depth.encoding = "16UC1";
    depth.step = kDepthWidth * 2;
    depth.stamp = job.stamp;
    depth.data.resize(depth_frame.depth_mm.size() * 2);
    std::normal_distribution<double> normal(0.0, 1.0);
    for (std::size_t i = 0; i < depth_frame.depth_mm.size(); ++i) {
      double millimeters = depth_frame.depth_mm[i];
      if (millimeters < kDepthMinZ * 1000.0 || millimeters > kDepthMaxZ * 1000.0) millimeters = 0.0;
      if (millimeters > 0.0 && noisy_) {
        millimeters = std::clamp(millimeters + normal(rng_) * depth_sigma_ * 1000.0, 1.0, 65535.0);
      }
      const auto mm = static_cast<std::uint16_t>(millimeters);
      depth.data[i * 2 + 0] = static_cast<std::uint8_t>(mm & 0xFFu);  // 16UC1 little-endian
      depth.data[i * 2 + 1] = static_cast<std::uint8_t>((mm >> 8) & 0xFFu);
    }

    Bytes pi_jpeg;
    if (job.render_pi) {
      render::Frame pi_frame;
      render::RenderOptions pi_options = job.options;
      pi_options.supersample = 1;  // 400x300 은 작아서 충분하다
      pi_options.threads = 2;
      render::render(job.pi_camera, job.instances, job.lighting, pi_frame, pi_options);
      pi_jpeg = encode_jpeg_rgb(pi_frame.rgb.data(), job.pi_camera.width, job.pi_camera.height, job.pi_camera.width * 3, 70);
    }

    const auto now = Clock::now();
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pi_jpeg.empty()) {
      pi_last_ = pi_jpeg;
      pi_frame_ = PiCameraFrame{std::move(pi_jpeg), job.stamp};  // 찍은 시각 = color/depth 와 같은 시뮬레이션 시각
      ++pi_seq_;
      ++pi_frames_;
      pi_time_ = now;
    }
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

std::optional<RealSenseImage> SimulatorRealSense::take_color() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (color_seq_ == color_taken_ || color_.data.empty()) {
    return std::nullopt;
  }
  color_taken_ = color_seq_;
  return color_;
}

std::optional<PiCameraFrame> SimulatorRealSense::take_pi_jpeg() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (pi_frame_.jpeg.empty() || pi_seq_ == pi_taken_) {
    return std::nullopt;
  }
  pi_taken_ = pi_seq_;
  return std::exchange(pi_frame_, PiCameraFrame{});
}

std::optional<Bytes> SimulatorRealSense::snapshot_pi_jpeg() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (pi_last_.empty()) {
    return std::nullopt;
  }
  return pi_last_;
}

PiCameraStats SimulatorRealSense::pi_stats() const {
  std::lock_guard<std::mutex> lock(mutex_);
  PiCameraStats stats;
  stats.frames = pi_frames_;
  stats.age = pi_frames_ == 0 ? 0.0 : seconds_since(pi_time_);
  stats.running = running_.load() && pi_frames_ > 0 && stats.age <= 3.0;
  return stats;
}

std::optional<RealSenseImage> SimulatorRealSense::take_depth() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_seq_ == depth_taken_ || depth_.data.empty()) {
    return std::nullopt;
  }
  depth_taken_ = depth_seq_;
  return depth_;
}

std::optional<RealSenseImage> SimulatorRealSense::snapshot_color() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (color_.data.empty()) {
    return std::nullopt;
  }
  return color_;
}

std::optional<RealSenseImage> SimulatorRealSense::snapshot_depth() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (depth_.data.empty()) {
    return std::nullopt;
  }
  return depth_;
}

RealSenseStats SimulatorRealSense::stats() const {
  RealSenseStats result;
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
