#include "data_maker.hpp"

#include <QDir>
#include <QFile>
#include <QImage>
#include <QTimer>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <filesystem>
#include <stdexcept>
#include <utility>
#include <vector>

#include "srf/control/controller_manager.hpp"
#include "srf/node.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws::datamaker {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kArmSpeed = 1.2;      // rad/s, 큰 자세 이동 (stow·복귀)
// 스텝 목표 도달 판정 (rad). OpenManipulator 는 자세에 따라 중력 때문에
// joint2~4 에 0.01 rad 안팎의 잔류 오차가 남는다. joint1 은 스텝 간격(1.2°=0.021 rad)보다
// 작게 잡아야 미세 회전이 누적된다.
// j3 은 stow 자세(79° 한계 2° 앞)에서 D435 무게·백래시로 ±1.7° 안 맞는 일이 있다 → 0.045.
// j2 는 자세에 따라 중력으로 1~2° 정착 오차가 남는다 (실측 +1.2°) → 0.035. j1 은 스윕 간격(3°)에 비해 작게 둔다.
constexpr std::array<double, 4> kArmStepTolerance{0.008, 0.035, 0.045, 0.030};
// 5 초 기다려도 위 허용 오차에 못 들어오면 이 정도까지는 경고만 하고 찍는다 (실제 관절값은 frames.jsonl 에 남는다).
// 이보다 크게 벗어나면 (걸림·토크 꺼짐) 실패로 멈춘다.
constexpr std::array<double, 4> kArmLooseTolerance{0.03, 0.08, 0.10, 0.06};
constexpr double kSmoothTolerance = 0.060;     // stow·복귀 도달 판정 (rad, D435 무게로 인한 중력 처짐 포함)

constexpr std::array<double, 4> kStowJoints{0.0, -1.7500, 1.3440, 0.9023};
// 주행/ stow 좌우용: stow 에서 joint4 만 올려 손목 카메라가 정면 아래(약 24°)를 본다.
// j4=0.30 rad (17.2°) — 실제 URDF 상한 0.35 rad 안쪽. 바닥은 앞 0.75 m 부근.
constexpr std::array<double, 4> kDriveJoints{0.0, -1.7500, 1.3440, 0.3000};
constexpr std::array<double, 4> kArmUpJoints{0.0, -1.0000, 0.3000, 0.7000};
constexpr std::array<double, 4> kLookJoints{0.0, -1.2000, 0.6000, 0.8000};
constexpr std::array<double, 4> kLowJoints{0.0, -1.4000, 0.8000, 0.9000};
// joint2·joint3 을 앞으로 내밀어 앞쪽 아래(약 0.8 m) 물체를 보는 자세.
// 카메라 방향 = j2+j3+j4 + 손목 마운트 기울기 (URDF camera_joint 의 pitch 30°). 아래로 향할수록 크다.
// 확인: front(−100.27, 77.01, 17.19) → 24° 아래 = 주석의 "정면 아래 약 24°" 와 일치.
constexpr double kCameraMountPitch = 0.523598776;
// footer: 팔꿈치를 앞으로 펴서 카메라가 차체 앞끝 위(x≈0.115 m, 높이 0.29 m)에서 68° 아래를 본다 (URDF 로 계산).
// 시야는 차체 앞끝 바로 앞 바닥(x≈0.12 m)부터 0.38 m 까지. 임시 값 — 로봇으로 보고 잡아서 저장할 것.
constexpr std::array<double, 4> kFooterJoints{0.0, -0.1745, 0.5236, 0.3142};  // -10°, 30°, 18°
constexpr double kJ4Min = -1.75;
constexpr double kJ4Max = 2.04;  // 실제 OpenMANIPULATOR-X 가동 범위
constexpr std::array<double, 4> kFrontJoints{0.0, -0.4363, 0.5236, -0.0873};
constexpr double kYawTolerance = 0.026;  // 1.5° — 사진마다 실제 yaw 가 frames.jsonl 에 남는다. 0.5° 는 지연 속에서 왕복만 만든다
constexpr const char* kJointNames[4] = {"joint1", "joint2", "joint3", "joint4"};

// 수동/자동 스텝 번호: 3 stow 좌, 6 올려 좌, 8 물건 좌, 10 낮은 좌, 12 앞아래 좌. 나머지 짝은 우.

double wrap_angle(double angle) {
  while (angle > kPi) angle -= 2.0 * kPi;
  while (angle < -kPi) angle += 2.0 * kPi;
  return angle;
}

std::string local_time_text(const char* format) {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char text[64];
  std::strftime(text, sizeof(text), format, &local);
  return text;
}

srf::Json array4(const std::array<double, 4>& values) {
  srf::Json out = srf::Json::array();
  for (const double value : values) {
    out.push(std::round(value * 1e6) / 1e6);
  }
  return out;
}

srf::Json pose_json(const ArmPose& pose) {
  srf::Json out = srf::Json::object();
  out["joints"] = array4(pose.joints);
  return out;
}

QString qtext(const std::string& text) { return QString::fromStdString(text); }

bool write_bytes(const std::filesystem::path& path, const std::vector<std::uint8_t>& bytes, QString& error) {
  QFile file(QString::fromStdString(path.string()));
  if (!file.open(QIODevice::WriteOnly)) {
    error = QString("파일을 열 수 없다: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  if (file.write(reinterpret_cast<const char*>(bytes.data()), static_cast<qint64>(bytes.size())) !=
      static_cast<qint64>(bytes.size())) {
    error = QString("파일 쓰기 실패: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  return true;
}

QImage image_from_color(const srf::msgs::Image& message) {
  if (message.width == 0 || message.height == 0) {
    return {};
  }
  if (message.encoding == "jpeg") {
    QImage image;
    image.loadFromData(message.data.data(), static_cast<int>(message.data.size()), "JPEG");
    return image;
  }
  if (message.encoding != "rgb8" && message.encoding != "bgr8") {
    return {};
  }
  const auto width = static_cast<int>(message.width);
  const auto height = static_cast<int>(message.height);
  if (message.step < static_cast<std::uint32_t>(width) * 3U ||
      message.data.size() < static_cast<std::size_t>(message.step) * static_cast<std::size_t>(height)) {
    return {};
  }
  const QImage image(message.data.data(), width, height, static_cast<int>(message.step), QImage::Format_RGB888);
  return message.encoding == "bgr8" ? image.rgbSwapped() : image.copy();
}

QImage depth_preview_image(const srf::msgs::Image& message) {
  if (message.encoding != "16UC1" || message.width == 0 || message.height == 0) {
    return {};
  }
  const auto width = static_cast<int>(message.width);
  const auto height = static_cast<int>(message.height);
  if (message.data.size() < static_cast<std::size_t>(message.step) * static_cast<std::size_t>(height)) {
    return {};
  }
  QImage image(width, height, QImage::Format_RGB32);
  image.fill(Qt::black);
  for (int y = 0; y < height; ++y) {
    auto* line = reinterpret_cast<QRgb*>(image.scanLine(y));
    const std::size_t row = static_cast<std::size_t>(y) * message.step;
    for (int x = 0; x < width; ++x) {
      const std::size_t offset = row + static_cast<std::size_t>(x) * 2U;
      const std::uint16_t millimeters = static_cast<std::uint16_t>(message.data[offset]) |
                                        (static_cast<std::uint16_t>(message.data[offset + 1]) << 8U);
      if (millimeters == 0) {
        continue;
      }
      const double t = std::clamp((static_cast<double>(millimeters) / 1000.0 - 0.2) / 2.8, 0.0, 1.0);
      const auto red = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * t - 3.0), 0.0, 1.0) * 255.0);
      const auto green = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * t - 2.0), 0.0, 1.0) * 255.0);
      const auto blue = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * t - 1.0), 0.0, 1.0) * 255.0);
      line[x] = qRgb(red, green, blue);
    }
  }
  return image;
}

bool save_color_jpeg(const srf::msgs::Image& message, const std::filesystem::path& path, QString& error) {
  if (message.encoding == "jpeg") {
    return write_bytes(path, message.data, error);
  }
  const QImage image = image_from_color(message);
  if (image.isNull() || !image.save(QString::fromStdString(path.string()), "JPEG", 95)) {
    error = QString("컬러 이미지를 저장할 수 없다: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  return true;
}

bool save_pi_jpeg(const srf::msgs::Image& message, const std::filesystem::path& path, QString& error) {
  if (message.encoding == "jpeg") {
    return write_bytes(path, message.data, error);
  }
  const QImage image = image_from_color(message);
  if (image.isNull() || !image.save(QString::fromStdString(path.string()), "JPEG", 95)) {
    error = QString("Pi 이미지를 저장할 수 없다: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  return true;
}

bool save_depth_vis_jpeg(const srf::msgs::Image& message, const std::filesystem::path& path, QString& error) {
  const QImage image = depth_preview_image(message);
  if (image.isNull() || !image.save(QString::fromStdString(path.string()), "JPEG", 90)) {
    error = QString("깊이 미리보기를 저장할 수 없다: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  return true;
}

bool save_depth_png(const srf::msgs::Image& message, const std::filesystem::path& path, QString& error) {
  if (message.encoding != "16UC1") {
    error = QString("깊이 인코딩이 16UC1 이 아니다: %1").arg(qtext(message.encoding));
    return false;
  }
  const auto width = static_cast<int>(message.width);
  const auto height = static_cast<int>(message.height);
  if (width <= 0 || height <= 0 ||
      message.data.size() < static_cast<std::size_t>(message.step) * static_cast<std::size_t>(height)) {
    error = "깊이 프레임 크기가 잘못됐다";
    return false;
  }
  const QImage image(message.data.data(), width, height, static_cast<int>(message.step), QImage::Format_Grayscale16);
  if (image.isNull() || !image.save(QString::fromStdString(path.string()), "PNG")) {
    error = QString("깊이 이미지를 저장할 수 없다: %1").arg(QString::fromStdString(path.string()));
    return false;
  }
  return true;
}

double seconds_between(std::chrono::steady_clock::time_point from,
                       std::chrono::steady_clock::time_point to) {
  return std::chrono::duration<double>(to - from).count();
}

}  // namespace

DataMaker::DataMaker(srf::Context& context, Options options, QObject* parent)
    : QObject(parent), context_(context), options_(std::move(options)) {
  stow_ = ArmPose{kStowJoints, 0.0};
  drive_ = ArmPose{kDriveJoints, 0.0};
  arm_up_ = ArmPose{kArmUpJoints, 0.0};
  look_ = ArmPose{kLookJoints, 0.0};
  low_ = ArmPose{kLowJoints, 0.0};
  front_ = ArmPose{kFrontJoints, 0.0};
  footer_ = ArmPose{kFooterJoints, 0.0};
  poses_path_ = (std::filesystem::path(options_.output_dir) / "poses.json").string();
  std::array<bool, kPoseCount> from_file{};
  load_poses(from_file);
  make_lookdown_defaults(from_file);  // 파일에 없는 *-lookdown 은 (수정된) base 자세에서 만든다
  command_joints_ = stow_.joints;
  active_pose_ = stow_;

  node_ = std::make_unique<srf::Node>(context_, "data_maker");

  node_->subscribe<srf::msgs::Image>(
      options_.color_topic,
      [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        color_ = message;
        have_color_ = true;
        color_at_ = Clock::now();
        ++stream_stat_[0].count;
        stream_stat_[0].wall = std::chrono::system_clock::now();
      },
      srf::QOS_SENSOR_DATA);
  node_->subscribe<srf::msgs::Image>(
      options_.depth_topic,
      [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        depth_ = message;
        have_depth_ = true;
        depth_at_ = Clock::now();
        ++stream_stat_[1].count;
        stream_stat_[1].wall = std::chrono::system_clock::now();
      },
      srf::QOS_SENSOR_DATA);
  node_->subscribe<srf::msgs::Image>(
      options_.pi_topic,
      [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        pi_ = message;
        have_pi_ = true;
        pi_at_ = Clock::now();
        ++stream_stat_[2].count;
        stream_stat_[2].wall = std::chrono::system_clock::now();
      },
      srf::QOS_SENSOR_DATA);
  node_->subscribe<srf::msgs::Odometry>(
      options_.odom_topic,
      [this](const srf::msgs::Odometry& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        const double x = message.pose.pose.position.x;
        const double y = message.pose.pose.position.y;
        const double yaw = srf::tfmath::yaw_of(message.pose.pose.orientation);
        if (have_last_odom_) {
          const double dx = x - last_odom_x_;
          const double dy = y - last_odom_y_;
          const double distance = std::hypot(dx, dy);
          // 순간이동(초기화·재배치)만 뺀다. 0.2 m 로 두면 Wi-Fi 로 odom 이 1~2 초 끊긴 사이 간 거리를 버려 목표를 지나쳤다
          if (distance < 0.5) {
            path_ += distance;
          }
          const double delta_yaw = wrap_angle(yaw - last_odom_yaw_);
          if (std::abs(delta_yaw) < 1.2) {  // 회전 누적 (랩 ±180° 처리). 0.5 rad 이면 odom 이 끊긴 사이 돈 각도를 버려 지나쳤다
            yaw_ += delta_yaw;
          }
        }
        last_odom_x_ = x;
        last_odom_y_ = y;
        last_odom_yaw_ = yaw;
        have_last_odom_ = true;
        odom_ = message;
        odom_linear_ = message.twist.twist.linear.x;
        have_odom_ = true;
        odom_at_ = Clock::now();
        ++stream_stat_[3].count;
        stream_stat_[3].wall = std::chrono::system_clock::now();
      },
      srf::QOS_DEFAULT);
  node_->subscribe<srf::msgs::JointState>(
      options_.joints_topic,
      [this](const srf::msgs::JointState& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        joints_.clear();
        const std::size_t count = std::min(message.name.size(), message.position.size());
        for (std::size_t index = 0; index < count; ++index) {
          joints_[message.name[index]] = message.position[index];
          if (index < message.effort.size()) joint_effort_[message.name[index]] = message.effort[index];
          if (index < message.velocity.size()) joint_velocity_[message.name[index]] = message.velocity[index];
        }
        have_joints_ = true;
        joints_at_ = Clock::now();
      },
      srf::QOS_DEFAULT);

  timer_ = new QTimer(this);
  timer_->setInterval(20);  // 50 Hz 상태 기계
  connect(timer_, &QTimer::timeout, this, [this] { tick(); });
  timer_->start();

  build_phases();
}

// 자동 순서 = 번호 순서: 전진 1.5 m(5장) → front·low·middle·top 좌/우 → 0.5 m 더 전진(5장)
// → 몸통 우/좌 → top-lookdown, middle·top -forward-lookdown 좌/우 → stow 로 접고 끝.
void DataMaker::build_phases() {
  phases_.clear();
  int number = 0;
  const auto add = [this, &number](const std::string& dir, const QString& label, Kind kind, int count, int pose, int sign,
                                   double distance, bool capture) {
    ++number;
    char prefix[16];
    std::snprintf(prefix, sizeof(prefix), "%02d_", number);
    Phase phase;
    phase.dir = prefix + dir;
    phase.title = QString("%1. %2").arg(number).arg(label);
    phase.count = count;
    phase.kind = kind;
    phase.pose = pose;
    phase.sign = sign;
    phase.distance = distance;
    phase.capture = capture;
    phases_.push_back(std::move(phase));
  };
  add("forward", QString("전진 %1 m").arg(options_.forward_distance), Kind::Forward, options_.forward_count, 0, 0,
      options_.forward_distance, true);
  const auto sweeps = [&](int pose) {
    const std::string name = pose_name(pose);
    add(name + "_left", QString::fromStdString(name) + " 좌", Kind::ArmSweep, options_.yaw_count, pose, 1, 0.0, true);
    add(name + "_right", QString::fromStdString(name) + " 우", Kind::ArmSweep, options_.yaw_count, pose, -1, 0.0, true);
  };
  for (int pose = 1; pose < 5; ++pose) {  // front, low, middle, top (stow 좌우는 뺐다)
    sweeps(pose);
  }
  add("forward_more", QString("추가 전진 %1 m").arg(options_.approach_distance), Kind::Forward, options_.forward_count, 0, 0,
      options_.approach_distance, true);
  add("base_right", QStringLiteral("몸통 우"), Kind::BaseTurn, options_.yaw_count, 1, -1, 0.0, true);
  add("base_left", QStringLiteral("몸통 좌"), Kind::BaseTurn, options_.yaw_count, 1, 1, 0.0, true);
  for (int pose = 6; pose < kPoseCount; ++pose) {  // top-lookdown, middle·top-forward-lookdown
    if (pose != 9 && pose != 12 && pose != 13) continue;  // top-lookdown, middle·top-forward-lookdown 만 (나머지는 바닥만 보인다)
    sweeps(pose);
  }
}

DataMaker::~DataMaker() {
  if (timer_ != nullptr) {
    timer_->stop();
  }
  if (running_) {
    close_session(false, QStringLiteral("창이 닫혀 중지"));
  }
  if (frames_.is_open()) {
    frames_.close();
  }
  if (result_.is_open()) {
    result_.close();
  }
  if (node_ != nullptr) {
    node_->shutdown();
  }
}

void DataMaker::set_options(const Options& options) {
  if (running_) {
    return;
  }
  options_ = options;
  build_phases();
}

QString DataMaker::session_dir() const { return qtext(session_path_); }

QString DataMaker::color_resolution() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_color_ || color_.width == 0 || color_.height == 0) return QStringLiteral("—");
  return QString("%1x%2").arg(static_cast<qulonglong>(color_.width))
      .arg(static_cast<qulonglong>(color_.height));
}

QString DataMaker::depth_resolution() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_depth_ || depth_.width == 0 || depth_.height == 0) return QStringLiteral("—");
  return QString("%1x%2").arg(static_cast<qulonglong>(depth_.width))
      .arg(static_cast<qulonglong>(depth_.height));
}

QString DataMaker::pi_resolution() const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_pi_ || pi_.width == 0 || pi_.height == 0) return QStringLiteral("—");
  return QString("%1x%2").arg(static_cast<qulonglong>(pi_.width))
      .arg(static_cast<qulonglong>(pi_.height));
}

QString DataMaker::stream_info(int stream) const {
  std::lock_guard<std::mutex> lock(mutex_);
  auto& stat = stream_stat_[static_cast<std::size_t>(stream)];
  if (stat.count == 0) {
    return QStringLiteral("수신 없음");
  }
  const auto now = Clock::now();
  const double window = seconds_between(stat.window_at, now);
  if (window >= 2.0 || stat.window_at == Clock::time_point{}) {  // 2 초마다 fps 를 다시 잰다
    stat.fps = stat.window_at == Clock::time_point{} ? 0.0 : static_cast<double>(stat.count - stat.window_count) / window;
    stat.window_count = stat.count;
    stat.window_at = now;
  }
  const std::time_t wall = std::chrono::system_clock::to_time_t(stat.wall);
  char text[16];
  std::tm local{};
  localtime_r(&wall, &local);
  std::strftime(text, sizeof(text), "%H:%M:%S", &local);
  const double age = std::chrono::duration<double>(std::chrono::system_clock::now() - stat.wall).count();
  return QString("%1 fps · 마지막 %2 (%3 s 전)%4")
      .arg(stat.fps, 0, 'f', 1)
      .arg(text)
      .arg(age, 0, 'f', 1)
      .arg(age > 3.0 ? QStringLiteral(" ⚠ 멈춤") : QString());
}

QString DataMaker::camera_summary() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  const auto age = [&now](bool have, Clock::time_point at) -> QString {
    if (!have) {
      return QStringLiteral("없음");
    }
    return QString("%1s").arg(seconds_between(at, now), 0, 'f', 1);
  };
  const auto resolution = [](const srf::msgs::Image& message, bool have) -> QString {
    if (!have || message.width == 0 || message.height == 0) return QStringLiteral("—");
    return QString("%1x%2").arg(static_cast<qulonglong>(message.width))
        .arg(static_cast<qulonglong>(message.height));
  };
  return QString("D435 color %1 (%2s) · depth %3 (%4s) · Pi %5 (%6s)")
      .arg(resolution(color_, have_color_), age(have_color_, color_at_),
           resolution(depth_, have_depth_), age(have_depth_, depth_at_),
           resolution(pi_, have_pi_), age(have_pi_, pi_at_));
}

QString DataMaker::robot_summary() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto joint = [this](const char* name) -> double {
    const auto found = joints_.find(name);
    return found == joints_.end() ? std::nan("") : found->second;
  };
  const double yaw = joint("joint1") * 180.0 / kPi;
  return QString("이동 %1 m · joint1 %2° · joint2 %3° · joint3 %4°")
      .arg(path_, 0, 'f', 3)
      .arg(yaw, 0, 'f', 1)
      .arg(joint("joint2") * 180.0 / kPi, 0, 'f', 1)
      .arg(joint("joint3") * 180.0 / kPi, 0, 'f', 1);
}

std::optional<QImage> DataMaker::color_preview() const {
  srf::msgs::Image message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_color_) {
      return std::nullopt;
    }
    message = color_;
  }
  QImage image = image_from_color(message);
  if (image.isNull()) {
    return std::nullopt;
  }
  return image;
}

std::optional<QImage> DataMaker::depth_preview() const {
  srf::msgs::Image message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_depth_) {
      return std::nullopt;
    }
    message = depth_;
  }
  QImage image = depth_preview_image(message);
  if (image.isNull()) {
    return std::nullopt;
  }
  return image;
}

std::optional<QImage> DataMaker::pi_preview() const {
  srf::msgs::Image message;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pi_) {
      return std::nullopt;
    }
    message = pi_;
  }
  QImage image = image_from_color(message);
  if (image.isNull()) {
    return std::nullopt;
  }
  return image;
}

void DataMaker::start_manual() { start_session(true); }

void DataMaker::start_full() { start_session(false); }

void DataMaker::start_session(bool manual) {
  if (running_) {
    emit_log(QStringLiteral("이미 세션이 열려 있다 — 중지 후 다시 시작"));
    return;
  }
  for (const auto& phase : phases_) {
    if (phase.count <= 0) {
      emit finished(false, QStringLiteral("사진 수가 0인 스텝이 있다"));
      return;
    }
  }
  if (options_.forward_count <= 0 || options_.forward_distance <= 0.0) {
    emit finished(false, QStringLiteral("전진 거리/사진 수가 잘못됐다"));
    return;
  }
  try {
    begin_session();
  } catch (const std::exception& exception) {
    emit finished(false, QString("세션 폴더를 만들 수 없다: %1").arg(qtext(exception.what())));
    return;
  }

  overall_done_ = 0;
  overall_total_ = 0;
  for (const auto& phase : phases_) {
    if (phase.capture) {
      overall_total_ += phase.count;
    }
  }
  captured_ = 0;
  phase_ = 0;
  step_ = 0;
  command_joints_ = drive_.joints;
  gripper_ = 0.0;
  arm_bias_.fill(0.0);
  bias_gain_ = 0.6;
  bias_last_error_ = 0.0;
  bias_last_actual_ = std::nan("");
  bias_still_since_ = Clock::time_point{};
  active_pose_ = drive_;
  manual_session_ = manual;
  ready_ = false;
  single_phase_ = false;
  manual_phase_ = -1;
  pending_phase_ = -1;
  running_ = true;
  state_ = State::Connecting;
  connect_since_ = Clock::now();
  state_since_ = connect_since_;
  connect_attempts_ = 0;
  command_stop();
  emit ready_changed(false);
  emit_log(QString("%1 — %2")
               .arg(manual ? QStringLiteral("수동 세션 시작") : QStringLiteral("전체 자동 시작"))
               .arg(session_dir()));
  emit_log(QStringLiteral("로봇 연결·카메라 프레임을 기다린다"));
  emit phase_status(manual ? QStringLiteral("준비") : QStringLiteral("연결"), 0, 1, 0, overall_total_);
}

void DataMaker::run_phase(int index) {
  if (index < 0 || index >= static_cast<int>(phases_.size())) {
    return;
  }
  if (!running_) {
    start_manual();
    if (running_) {
      pending_phase_ = index;
    }
    return;
  }
  if (!manual_session_) {
    emit_log(QStringLiteral("전체 자동 실행 중 — 중지한 뒤 수동 스텝을 누른다"));
    return;
  }
  if (!ready_) {
    pending_phase_ = index;
    emit_log(QStringLiteral("지금 동작이 끝나면 %1 스텝을 실행한다")
                 .arg(phases_[static_cast<std::size_t>(index)].title));
    return;
  }
  ready_ = false;
  single_phase_ = true;
  manual_phase_ = index;
  emit ready_changed(false);
  const Phase& chosen = phases_[static_cast<std::size_t>(index)];
  const ArmPose target = chosen.kind == Kind::ArmSweep ? named_pose(chosen.pose) : drive_;  // 이동·회전은 front 자세로
  emit_log(QString("수동 스텝 %1 — %2").arg(index + 1).arg(phases_[static_cast<std::size_t>(index)].title));
  begin_prepose_phase(index, target);
}

void DataMaker::stop() {
  if (!running_) {
    return;
  }
  close_session(false, QStringLiteral("사용자가 중지했다"));
}

void DataMaker::tick() {
  if (!running_ || paused_) {
    return;
  }
  const auto now = Clock::now();
  switch (state_) {
    case State::Idle:
    case State::Done:
    case State::Ready:
      return;

    case State::Connecting: {
      connect_robot();
      return;
    }

    case State::Smooth: {
      const auto elapsed = seconds_between(state_since_, now);
      if (now - last_arm_command_ >= std::chrono::milliseconds(50)) {
        for (std::size_t index = 0; index < 4; ++index) {
          const double delta = smooth_target_.joints[index] - command_joints_[index];
          const double step = kArmSpeed * 0.05;
          command_joints_[index] += std::clamp(delta, -step, step);
        }
        command_arm(ArmPose{command_joints_, gripper_});
        last_arm_command_ = now;
      }
      bool commanded = true;
      for (std::size_t index = 0; index < 4; ++index) {
        commanded = commanded && std::abs(command_joints_[index] - smooth_target_.joints[index]) < 1e-4;
      }
      if (commanded && elapsed >= 0.15 && joints_near(smooth_target_.joints, kSmoothTolerance)) {
        if (after_smooth_ == AfterSmooth::StartPhase) {
          start_phase(next_phase_);
        } else if (after_smooth_ == AfterSmooth::Ready) {
          state_ = State::Ready;
          ready_ = true;
          emit ready_changed(true);
          emit_log(QStringLiteral("준비 — 스텝 버튼을 누르세요"));
          if (pending_phase_ >= 0) {
            const int pending = pending_phase_;
            pending_phase_ = -1;
            run_phase(pending);
          }
        } else {
          try {
            switch_controller(false);
          } catch (const std::exception& exception) {
            emit_log(QString("컨트롤러 복귀 실패(무시): %1").arg(qtext(exception.what())));
          }
          close_session(true, QString("완료: %1장 (%2)").arg(captured_).arg(session_dir()));
        }
        return;
      }
      if (elapsed > 25.0) {
        if (smooth_soft_) {
          smooth_soft_ = false;
          state_ = State::Ready;
          ready_ = true;
          emit ready_changed(true);
          emit_log(QStringLiteral("자세 이동이 25초 안에 끝나지 않았다 — 현재 자세에서 대기한다"));
          return;
        }
        std::string detail;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (std::size_t index = 0; index < 4; ++index) {
            const auto found = joints_.find(kJointNames[index]);
            char text[96];
            std::snprintf(text, sizeof(text), " j%zu 실제 %.1f° 목표 %.1f°", index + 1,
                          found != joints_.end() ? found->second * 180.0 / kPi : 0.0,
                          smooth_target_.joints[index] * 180.0 / kPi);
            detail += text;
          }
        }
        fail(QString("팔 자세 이동이 25초 안에 끝나지 않았다 —%1").arg(QString::fromStdString(detail)));
      }
      return;
    }

    case State::MoveBase: {
      if (!odom_fresh(3.0)) {
        fail(QStringLiteral("odom 이 오지 않는다"));
        return;
      }
      const double path = path_distance();
      if (path >= base_target_ - 0.001) {
        command_stop();
        settle_path_ = path;
        settle_begin_ = now;
        state_ = State::SettleBase;
        state_since_ = now;
        return;
      }
      if (seconds_between(stall_since_, now) > 2.5) {
        if (odom_fresh(0.7) && path - stall_path_ < 0.001) {
          fail(QString("전진이 멈췄다 (목표 %1 m, 현재 %2 m) — 충돌/장애물 확인")
                   .arg(base_target_, 0, 'f', 3)
                   .arg(path, 0, 'f', 3));
          return;
        }
        stall_path_ = path;
        stall_since_ = now;
      }
      if (!odom_fresh(1.0)) {  // 되먹임이 낡으면 지나친다 — 멈추고 기다린다
        command_stop();
        stall_since_ = now;
        stall_path_ = path;
        return;
      }
      const double error = base_target_ - path;
      const double speed = std::clamp(error * 3.0, 0.03, options_.base_speed);
      command_base(speed);
      if (seconds_between(state_since_, now) > 20.0) {
        fail(QString("전진 스텝 시간 초과 (목표 %1 m, 현재 %2 m)")
                 .arg(base_target_, 0, 'f', 3)
                 .arg(path, 0, 'f', 3));
      }
      return;
    }

    case State::SettleBase: {
      command_stop();
      const double path = path_distance();
      if (std::abs(path - settle_path_) > 0.002) {
        // 아직 굴러가는 중이면 다시 기다린다.
        settle_path_ = path;
        state_since_ = now;
      }
      if (seconds_between(state_since_, now) < options_.settle_sec) {
        if (seconds_between(settle_begin_, now) < 8.0) {
          return;
        }
        emit_log(QStringLiteral("정지가 늦다 — 8초 뒤 그대로 촬영한다"));
      }
      if (!phases_[static_cast<std::size_t>(phase_)].capture) {
        phase_done();  // 사진 없이 이동만 하는 스텝
        return;
      }
      QString error;
      switch (capture_or_wait(error)) {
        case CaptureResult::Ok: break;
        case CaptureResult::Waiting: return;
        case CaptureResult::Failed: fail(error); return;
      }
      next_step();
      return;
    }

    case State::RotateBase: {
      if (!odom_fresh(3.0)) {
        fail(QStringLiteral("odom 이 오지 않는다"));
        return;
      }
      const double yaw = base_yaw();
      const double error = base_target_yaw_ - yaw;
      if (std::abs(error) <= kYawTolerance) {
        command_stop();
        settle_yaw_ = yaw;
        settle_begin_ = now;
        state_ = State::SettleRotate;
        state_since_ = now;
        return;
      }
      if (seconds_between(stall_since_, now) > 2.5) {
        // odom 이 낡았으면(Wi-Fi 지연) 움직임을 알 수 없다 — 멈춤으로 보지 않고 다시 잰다
        if (odom_fresh(0.7) && std::abs(yaw - stall_yaw_) < 0.005) {
          fail(QString("로봇 회전이 멈췄다 (목표 %1°, 현재 %2°) — 충돌/장애물 확인")
                   .arg(base_target_yaw_ * 180.0 / kPi, 0, 'f', 1)
                   .arg(yaw * 180.0 / kPi, 0, 'f', 1));
          return;
        }
        stall_yaw_ = yaw;
        stall_since_ = now;
      }
      // 되먹임이 낡으면(Wi-Fi 지연) 앞서 가며 지나친다 — 멈추고 새 odom 을 기다린다.
      if (!odom_fresh(1.0)) {
        command_stop();
        stall_since_ = now;
        stall_yaw_ = yaw;
        return;
      }
      const double speed = std::copysign(std::clamp(std::abs(error) * 1.5, 0.06, 0.2), error);
      command_twist(0.0, speed);
      if (seconds_between(state_since_, now) > 20.0) {
        fail(QString("로봇 회전 스텝 시간 초과 (목표 %1°, 현재 %2°)")
                 .arg(base_target_yaw_ * 180.0 / kPi, 0, 'f', 1)
                 .arg(yaw * 180.0 / kPi, 0, 'f', 1));
      }
      return;
    }

    case State::SettleRotate: {
      command_stop();
      const double yaw = base_yaw();
      if (std::abs(yaw - settle_yaw_) > 0.005) {
        settle_yaw_ = yaw;
        state_since_ = now;
      }
      if (seconds_between(state_since_, now) < options_.settle_sec) {
        if (seconds_between(settle_begin_, now) < 8.0) {
          return;
        }
        emit_log(QStringLiteral("회전 정지가 늦다 — 8초 뒤 그대로 촬영한다"));
      }
      if (!base_capture_) {
        phase_done();
        return;
      }
      QString error;
      switch (capture_or_wait(error)) {
        case CaptureResult::Ok: break;
        case CaptureResult::Waiting: return;
        case CaptureResult::Failed: fail(error); return;
      }
      next_step();
      return;
    }

    case State::WaitJoints: {
      if (seconds_between(state_since_, now) > 0.5) {
        update_arm_bias(step_target_);
      }
      if (now - last_arm_command_ >= std::chrono::milliseconds(100)) {
        std::array<double, 4> biased = step_target_;
        for (std::size_t index = 0; index < 4; ++index) {
          biased[index] += arm_bias_[index];
        }
        command_arm(ArmPose{biased, gripper_});
        last_arm_command_ = now;
      }
      const bool tight = joints_near(step_target_, kArmStepTolerance);
      const double waited = seconds_between(state_since_, now);
      // 10 초가 지나면 오차가 커도 멈추지 않고 실제 관절값으로 촬영한다 (frames.jsonl 에 실제값이 남는다).
      // 관절 상태가 아예 없을 때만 실패한다.
      bool forced = false;
      double joints_age = 0.0;
      if (waited > 10.0) {
        std::lock_guard<std::mutex> lock(mutex_);
        joints_age = have_joints_ ? seconds_between(joints_at_, now) : 1e9;
        forced = have_joints_ && joints_age < 20.0;  // 20 초 넘게 안 오면 연결 문제라 실패
      }
      if (forced && !tight) {
        // j1(좌우 회전)이 목표에서 2° 넘게 안 움직이면 이 스텝은 사진이 모두 같은 화면이다 → 건너뛴다.
        double j1_error = 0.0;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          const auto found = joints_.find(kJointNames[0]);
          if (found != joints_.end()) j1_error = (found->second - step_target_[0]) * 180.0 / kPi;
        }
        if (std::abs(j1_error) > 2.0) {
          double effort = 0.0;
          double velocity = 0.0;
          {
            std::lock_guard<std::mutex> lock(mutex_);
            if (const auto found = joint_effort_.find(kJointNames[0]); found != joint_effort_.end()) effort = found->second;
            if (const auto found = joint_velocity_.find(kJointNames[0]); found != joint_velocity_.end()) velocity = found->second;
          }
          emit_log(QString("j1 이 움직이지 않는다 (실제-목표 %1°, j1 전류/effort %2, 속도 %3) — 이 스텝(%4)을 건너뛴다. "
                           "effort≈0 이면 토크가 꺼진 것(서보 에러/과열), 크면 어딘가에 걸린 것")
                       .arg(j1_error, 0, 'f', 1)
                       .arg(effort, 0, 'f', 3)
                       .arg(velocity, 0, 'f', 3)
                       .arg(qtext(phases_[static_cast<std::size_t>(phase_)].dir)));
          phase_done();
          return;
        }
      }
      if (forced && joints_age > 1.0) {
        return;  // 네트워크 지연으로 joint_states 가 낡았다 — 낡은 값으로 촬영하지 않고 새 값을 기다린다 (20 초 넘으면 실패)
      }
      if (tight || (waited > 2.5 && joints_near(step_target_, kArmLooseTolerance)) || forced) {
        if (!arrived_) {
          arrived_ = true;
          arrived_since_ = now;
          if (!tight) {
            std::string detail;
            {
              std::lock_guard<std::mutex> lock(mutex_);
              for (std::size_t index = 0; index < 4; ++index) {
                const auto found = joints_.find(kJointNames[index]);
                if (found != joints_.end()) {
                  char text[64];
                  std::snprintf(text, sizeof(text), " j%zu %+.1f°", index + 1,
                                (found->second - step_target_[index]) * 180.0 / kPi);
                  detail += text;
                }
              }
            }
            emit_log(QString("[%3 %4/%5] 관절 오차(실제-목표)%1 — 허용(j1 0.5° j2 2° j3 2.6° j4 1.7°) 초과, joint_states 나이 %2 s, 그대로 촬영한다")
                         .arg(QString::fromStdString(detail))
                         .arg(joints_age, 0, 'f', 1)
                         .arg(qtext(phases_[static_cast<std::size_t>(phase_)].dir))
                         .arg(step_ + 1)
                         .arg(phases_[static_cast<std::size_t>(phase_)].count));
          }
        }
        if (seconds_between(arrived_since_, now) >= options_.settle_sec) {
          QString error;
          switch (capture_or_wait(error)) {
            case CaptureResult::Ok: break;
            case CaptureResult::Waiting: return;
            case CaptureResult::Failed: fail(error); return;
          }
          next_step();
        }
        return;
      }
      arrived_ = false;
      if (seconds_between(state_since_, now) > 10.0) {
        QStringList errors;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          for (std::size_t index = 0; index < 4; ++index) {
            const auto found = joints_.find(kJointNames[index]);
            if (found == joints_.end()) {
              errors << QString("j%1 없음").arg(index + 1);
            } else {
              errors << QString("j%1 %2° (목표 %3°)")
                            .arg(index + 1)
                            .arg(found->second * 180.0 / kPi, 0, 'f', 2)
                            .arg(step_target_[index] * 180.0 / kPi, 0, 'f', 2);
            }
          }
        }
        fail(QString("관절이 10초 안에 목표에 도달하지 않았다 (joint_states %1 s 전 마지막) — %2")
                 .arg(joints_age, 0, 'f', 0)
                 .arg(errors.join(", ")));
      }
      return;
    }
  }
}

void DataMaker::connect_robot() {
  const auto now = Clock::now();
  const auto elapsed = seconds_between(connect_since_, now);
  if (elapsed > 20.0) {
    fail(QStringLiteral("로봇에 20초 안에 연결하지 못했다 (토픽/서비스 확인)"));
    return;
  }
  if (connect_attempts_ > 0 && seconds_between(state_since_, now) < 0.5) {
    return;
  }

  QString error;
  bool ready = frames_ready(error);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ready = ready && have_odom_ && have_joints_ && seconds_between(odom_at_, now) < 3.0 &&
            seconds_between(joints_at_, now) < 2.0;
  }
  if (!ready) {
    if (connect_attempts_ == 0) {
      emit_log(QStringLiteral("카메라/odom/joint_states 를 기다린다"));
    }
    connect_attempts_ = std::max(1, connect_attempts_);
    return;
  }

  try {
    set_torque(true);
    switch_controller(true);
  } catch (const std::exception& exception) {
    connect_attempts_ = std::max(1, connect_attempts_);
    state_since_ = now;
    if (connect_attempts_ % 5 == 0) {
      emit_log(QString("컨트롤러 준비 재시도: %1").arg(qtext(exception.what())));
    }
    return;
  }

  double gripper = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (const auto found = joints_.find("gripper_left_joint"); found != joints_.end()) {
      gripper = std::clamp(found->second, -0.010, 0.019);
    }
  }
  gripper_ = gripper;
  stow_.gripper = gripper_;
  drive_.gripper = gripper_;
  arm_up_.gripper = gripper_;
  look_.gripper = gripper_;
  low_.gripper = gripper_;
  front_.gripper = gripper_;
  footer_.gripper = gripper_;
  for (auto& pose : lookdown_) {
    pose.gripper = gripper_;
  }
  active_pose_ = drive_;
  emit_log(QStringLiteral("로봇 연결됨 — stow(j4 올려 정면 아래) 자세로 이동"));
  if (manual_session_) {
    begin_smooth(drive_, AfterSmooth::Ready);
  } else {
    next_phase_ = 0;
    begin_smooth(drive_, AfterSmooth::StartPhase);
  }
}

void DataMaker::switch_controller(bool manual) {
  srf::control::SwitchControllerRequest request;
  request.start_controllers = manual ? std::vector<std::string>{"arm_command_controller"}
                                     : std::vector<std::string>{"joint_trajectory_controller"};
  request.stop_controllers = manual ? std::vector<std::string>{"joint_trajectory_controller"}
                                    : std::vector<std::string>{"arm_command_controller"};
  request.strictness = 0;
  const auto response = node_->call_service<srf::control::SwitchControllerRequest,
                                            srf::control::SwitchControllerResponse>(
      "controller_manager/switch_controller", request);
  if (!response.ok) {
    throw std::runtime_error(response.message.empty() ? "switch_controller 실패" : response.message);
  }
}

void DataMaker::set_torque(bool on) {
  try {
    (void)node_->call_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>(
        "arm/set_torque", srf::msgs::SetBoolRequest{on});
  } catch (const std::exception& exception) {
    emit_log(QString("토크 서비스 실패(무시): %1").arg(qtext(exception.what())));
  }
}

void DataMaker::begin_session() {
  if (options_.output_dir.empty()) {
    throw std::runtime_error("출력 폴더가 비어 있다");
  }
  const std::filesystem::path root(options_.output_dir);
  std::filesystem::create_directories(root);
  std::string name = options_.session;
  if (name.empty()) {
    name = "session_" + local_time_text("%Y%m%d_%H%M%S");
  }
  std::filesystem::path session = root / name;
  int suffix = 2;
  while (std::filesystem::exists(session)) {
    session = root / (name + "_" + std::to_string(suffix++));
  }
  std::filesystem::create_directories(session);
  for (const auto& phase : phases_) {
    std::filesystem::create_directories(session / phase.dir / "rs_color");
    std::filesystem::create_directories(session / phase.dir / "rs_depth");
    std::filesystem::create_directories(session / phase.dir / "rs_depth_vis");
    std::filesystem::create_directories(session / phase.dir / "pi_color");
  }
  session_path_ = session.string();

  srf::Json meta = srf::Json::object();
  meta["app"] = "srf_recycling_ws_data_maker";
  meta["created_at"] = local_time_text("%Y-%m-%dT%H:%M:%S");
  meta["robot"] = options_.robot;
  meta["topics"] = srf::Json::object();
  meta["topics"]["color"] = options_.color_topic;
  meta["topics"]["depth"] = options_.depth_topic;
  meta["topics"]["pi"] = options_.pi_topic;
  meta["topics"]["odom"] = options_.odom_topic;
  meta["topics"]["joints"] = options_.joints_topic;
  srf::Json steps = srf::Json::array();
  for (const auto& phase : phases_) {
    srf::Json item = srf::Json::object();
    item["dir"] = phase.dir;
    item["title"] = phase.title.toStdString();
    item["count"] = phase.count;
    steps.push(item);
  }
  meta["steps"] = std::move(steps);
  srf::Json settings = srf::Json::object();
  settings["forward_distance_m"] = options_.forward_distance;
  settings["approach_distance_m"] = options_.approach_distance;
  settings["forward_count"] = options_.forward_count;
  settings["arm_count"] = options_.arm_count;
  settings["yaw_deg"] = options_.yaw_deg;
  settings["yaw_count"] = options_.yaw_count;
  settings["base_speed_mps"] = options_.base_speed;
  settings["settle_sec"] = options_.settle_sec;
  settings["pi_required"] = options_.pi_required;
  meta["settings"] = std::move(settings);
  srf::Json poses = srf::Json::object();
  for (int index = 0; index < kPoseCount; ++index) {
    poses[pose_name(index)] = pose_json(named_pose(index));  // stow·front·low·middle·top
  }
  poses["reach"] = pose_json(front_);  // 수동 스텝 13·14 의 앞으로 내미는 자세 (편집 안 됨)
  poses["gripper"] = "시작 시 위치 유지";
  meta["poses"] = std::move(poses);

  std::ofstream meta_file(session / "session.json");
  if (!meta_file) {
    throw std::runtime_error("session.json 을 쓸 수 없다");
  }
  meta_file << meta.dump() << "\n";
  frames_.open(session / "frames.jsonl", std::ios::out | std::ios::trunc);
  if (!frames_) {
    throw std::runtime_error("frames.jsonl 을 쓸 수 없다");
  }
  result_.open(session / "result.json", std::ios::out | std::ios::trunc);
  if (!result_) {
    throw std::runtime_error("result.json 을 쓸 수 없다");
  }
}

void DataMaker::close_session(bool ok, const QString& message) {
  if (!running_ && state_ == State::Done) {
    return;
  }
  command_stop();
  running_ = false;
  if (paused_) {
    paused_ = false;
    emit paused_changed(false);
  }
  ready_ = false;
  capture_waiting_ = false;
  manual_session_ = false;
  single_phase_ = false;
  pending_phase_ = -1;
  manual_phase_ = -1;
  state_ = State::Done;
  emit ready_changed(false);
  if (frames_.is_open()) {
    frames_.flush();
    frames_.close();
  }
  if (result_.is_open()) {
    srf::Json result = srf::Json::object();
    result["ok"] = ok;
    result["message"] = message.toStdString();
    result["captures"] = captured_;
    result["finished_at"] = local_time_text("%Y-%m-%dT%H:%M:%S");
    result_ << result.dump() << "\n";
    result_.flush();
    result_.close();
  }
  emit_log(message);
  emit finished(ok, message);
}

void DataMaker::start_phase(int index) {
  if (index < 0 || index >= static_cast<int>(phases_.size())) {
    fail(QStringLiteral("잘못된 스텝 번호"));
    return;
  }
  phase_ = index;
  step_ = 0;
  const Phase& phase = phases_[static_cast<std::size_t>(index)];
  emit phase_status(phase.title, 0, phase.count, overall_done_, overall_total_);
  emit_log(QString("스텝 %1/%2 — %3 (%4장)")
               .arg(index + 1)
               .arg(phases_.size())
               .arg(phase.title)
               .arg(phase.count));
  state_since_ = Clock::now();
  last_arm_command_ = Clock::time_point{};

  arm_bias_.fill(0.0);
  bias_gain_ = 0.6;
  bias_last_error_ = 0.0;  // j3 처짐 보정은 자세마다 다르다 — 스텝이 바뀌면 새로 맞춘다
  if (forward_phase(index)) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      path_ = 0.0;
      have_last_odom_ = false;
    }
    manual_path_ = 0.0;
    base_target_ = phase.distance / static_cast<double>(phase.count);
    settle_path_ = 0.0;
    stall_path_ = 0.0;
    stall_since_ = Clock::now();
    command_stop();
    state_ = State::MoveBase;
    return;
  }

  if (phase.kind == Kind::BaseTurn) {  // 로봇 몸통 회전 (바퀴)
    active_pose_ = drive_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      yaw_ = 0.0;
      have_last_odom_ = false;
    }
    manual_yaw_ = 0.0;
    const double sign = phase.sign;
    base_target_yaw_ = sign * options_.yaw_deg * kPi / 180.0 / static_cast<double>(phase.count);
    base_capture_ = true;
    stall_yaw_ = 0.0;
    stall_since_ = Clock::now();
    command_arm(drive_);
    command_stop();
    state_ = State::RotateBase;
    return;
  }
  active_pose_ = named_pose(phase.pose);
  {
    const double sign = phase.sign;
    const double yaw = sign * options_.yaw_deg * kPi / 180.0 / static_cast<double>(phase.count);
    step_target_ = active_pose_.joints;
    step_target_[0] = yaw;
  }
  arrived_ = false;
  command_arm(ArmPose{step_target_, gripper_});
  last_arm_command_ = Clock::now();
  state_ = State::WaitJoints;
}

void DataMaker::phase_done() {
  // 수동 스텝 하나를 마쳤으면 세션은 열어 둔 채 다음 버튼을 기다린다.
  if (single_phase_) {
    single_phase_ = false;
    manual_phase_ = -1;
    state_ = State::Ready;
    ready_ = true;
    command_stop();
    emit ready_changed(true);
    emit_log(QStringLiteral("스텝 완료 — 다음 스텝 버튼을 누르세요"));
    if (pending_phase_ >= 0) {
      const int pending = pending_phase_;
      pending_phase_ = -1;
      run_phase(pending);
    }
    return;
  }

  // 자동: 번호 순서대로. 팔 스텝은 그 자세로(j1=0) 옮긴 뒤 시작하고, 이동·회전은 front 자세에서 한다.
  const int next = phase_ + 1;
  if (next >= static_cast<int>(phases_.size())) {
    begin_smooth(stow_, AfterSmooth::Finish);  // 마지막: stow 로 접고 끝
    return;
  }
  const Phase& previous = phases_[static_cast<std::size_t>(phase_)];
  const Phase& following = phases_[static_cast<std::size_t>(next)];
  if (following.kind == Kind::ArmSweep) {
    begin_prepose_phase(next, named_pose(following.pose));
  } else if (previous.kind == Kind::ArmSweep) {
    begin_prepose_phase(next, drive_);  // 팔 스텝 뒤: front 자세로 돌아와 이동·회전
  } else {
    start_phase(next);  // 이동·회전끼리는 팔이 이미 front 자세
  }
}

void DataMaker::next_step() {
  const Phase& phase = phases_[static_cast<std::size_t>(phase_)];
  ++step_;
  if (step_ >= phase.count) {
    if (turn_phase(phase_)) {
      // 30° 밖으로 찍은 뒤 0°로 복귀 (캡처 없음) → 다음 스텝
      base_target_yaw_ = manual_yaw_;  // 처음 정면 + 수동으로 잡아 준 만큼으로 복귀
      base_capture_ = false;
      stall_yaw_ = base_yaw();
      stall_since_ = Clock::now();
      state_since_ = Clock::now();
      state_ = State::RotateBase;
      return;
    }
    phase_done();
    return;
  }
  emit phase_status(phase.title, step_, phase.count, overall_done_, overall_total_);
  state_since_ = Clock::now();

  if (forward_phase(phase_)) {
    base_target_ = static_cast<double>(step_ + 1) * phase.distance / static_cast<double>(phase.count) + manual_path_;
    stall_path_ = path_distance();
    stall_since_ = Clock::now();
    state_ = State::MoveBase;
    return;
  }

  if (turn_phase(phase_)) {
    const double sign = phase.sign;
    base_target_yaw_ = sign * options_.yaw_deg * kPi / 180.0 *
                           static_cast<double>(step_ + 1) / static_cast<double>(phase.count) +
                       manual_yaw_;
    stall_yaw_ = base_yaw();
    stall_since_ = Clock::now();
    state_ = State::RotateBase;
    return;
  }

  step_target_ = active_pose_.joints;
  step_target_[0] = static_cast<double>(phase.sign) * options_.yaw_deg * kPi / 180.0 *
                    static_cast<double>(step_ + 1) / static_cast<double>(phase.count);
  arrived_ = false;
  command_arm(ArmPose{step_target_, gripper_});
  last_arm_command_ = Clock::now();
  state_ = State::WaitJoints;
}

void DataMaker::begin_smooth(const ArmPose& target, AfterSmooth after) {
  smooth_target_ = target;
  smooth_target_.gripper = gripper_;
  after_smooth_ = after;
  smooth_soft_ = false;
  command_joints_ = current_pose().joints;
  state_ = State::Smooth;
  state_since_ = Clock::now();
  last_arm_command_ = Clock::time_point{};
  command_arm(ArmPose{command_joints_, gripper_});
  last_arm_command_ = Clock::now();
}

void DataMaker::begin_prepose_phase(int index, const ArmPose& pose) {
  next_phase_ = index;
  ArmPose target = pose;
  target.joints[0] = 0.0;
  target.gripper = gripper_;
  begin_smooth(target, AfterSmooth::StartPhase);
}

const char* DataMaker::pose_name(int index) {
  static constexpr const char* kNames[kPoseCount] = {"stow",           "front",          "low",           "middle",
                                                "top",            "footer",         "front-lookdown", "low-lookdown",
                                                "middle-lookdown", "top-lookdown", "front-forward-lookdown",
                                                "low-forward-lookdown", "middle-forward-lookdown", "top-forward-lookdown"};
  return index >= 0 && index < kPoseCount ? kNames[index] : "";
}

// stow=접은 자세, front=주행·정면(drive_), low=low_, middle=look_, top=arm_up_, footer=바로 앞 바닥 내려다봄
ArmPose& DataMaker::named_pose(int index) {
  switch (index) {
    case 0: return stow_;
    case 1: return drive_;
    case 2: return low_;
    case 3: return look_;
    case 4: return arm_up_;
    case 5: return footer_;
    default: return lookdown_[static_cast<std::size_t>(index - 6)];
  }
}

const ArmPose& DataMaker::named_pose(int index) const {
  return const_cast<DataMaker*>(this)->named_pose(index);
}

std::array<double, 4> DataMaker::pose_joints(int index) const {
  return index >= 0 && index < kPoseCount ? named_pose(index).joints : std::array<double, 4>{};
}

// *-lookdown: j2·j3 로 카메라를 차체 앞끝 위(x≈0.105 m)까지 내밀고 j4 로 아래를 본다 (카메라 마운트 30° 포함 60° 아래).
// URDF 로 계산한 임시 값 — 카메라 높이 front 0.26 / low 0.29 / middle 0.32 / top 0.35 m. 로봇으로 보고 잡아서 저장할 것.
void DataMaker::make_lookdown_defaults(const std::array<bool, kPoseCount>& from_file) {
  static constexpr double kDeg = kPi / 180.0;
  static constexpr std::array<std::array<double, 4>, 8> kLookdown{{
      {0.0, 16.5 * kDeg, 14.0 * kDeg, 29.5 * kDeg},    // front-lookdown
      {0.0, 10.5 * kDeg, 8.5 * kDeg, 41.0 * kDeg},     // low-lookdown
      {0.0, 8.0 * kDeg, -3.0 * kDeg, 55.0 * kDeg},     // middle-lookdown
      {0.0, 8.0 * kDeg, -16.0 * kDeg, 68.0 * kDeg},    // top-lookdown
      // *-forward-lookdown: j2 를 60→30° 로 줄여 무게중심이 앞으로 쏠리지 않게 하고, j3 를 더 접어 카메라를 높인다 (URDF 계산:
      // 카메라 높이 +6/+12/+17/+21 cm, 앞으로 38→31 cm, 아래각 모두 70° = j2+j3+j4+30°). 임시 값 — 로봇으로 보고 잡을 것.
      {0.0, 60.0 * kDeg, -45.0 * kDeg, 25.0 * kDeg},    // front-forward-lookdown
      {0.0, 50.0 * kDeg, -60.0 * kDeg, 50.0 * kDeg},    // low-forward-lookdown
      {0.0, 40.0 * kDeg, -70.0 * kDeg, 70.0 * kDeg},    // middle-forward-lookdown
      {0.0, 30.0 * kDeg, -80.0 * kDeg, 90.0 * kDeg},    // top-forward-lookdown
  }};
  for (std::size_t index = 0; index < 8; ++index) {
    if (from_file[6 + index]) continue;
    lookdown_[index].joints = kLookdown[index];
  }
}

void DataMaker::load_poses(std::array<bool, kPoseCount>& from_file) {
  std::ifstream file(poses_path_);
  if (!file) {
    return;  // 아직 저장한 적 없음 — 기본값
  }
  const std::string text((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());
  const auto doc = srf::Json::parse(text);
  if (!doc || !doc->is_object()) {
    std::fprintf(stderr, "[data-maker] %s 를 읽지 못해 기본 자세를 쓴다\n", poses_path_.c_str());
    return;
  }
  for (int index = 0; index < kPoseCount; ++index) {
    if (!doc->contains(pose_name(index))) continue;
    const auto& list = (*doc)[pose_name(index)];
    if (!list.is_array() || list.as_array().size() < 4) continue;
    for (std::size_t joint = 0; joint < 4; ++joint) {
      named_pose(index).joints[joint] = list.as_array()[joint].as_double() * kPi / 180.0;
    }
    from_file[static_cast<std::size_t>(index)] = true;
  }
}

void DataMaker::save_poses() {
  srf::Json doc = srf::Json::object();
  for (int index = 0; index < kPoseCount; ++index) {
    srf::Json list = srf::Json::array();
    for (const double joint : named_pose(index).joints) {
      list.push(std::round(joint * 180.0 / kPi * 100.0) / 100.0);
    }
    doc[pose_name(index)] = std::move(list);
  }
  std::error_code ignored;
  std::filesystem::create_directories(std::filesystem::path(poses_path_).parent_path(), ignored);
  std::ofstream file(poses_path_, std::ios::out | std::ios::trunc);
  if (!file) {
    emit_log(QString("자세 파일을 쓸 수 없다: %1").arg(qtext(poses_path_)));
    return;
  }
  file << doc.dump() << "\n";
}

void DataMaker::set_pose(int index, const std::array<double, 4>& joints) {
  if (index < 0 || index >= kPoseCount || (running_ && state_ != State::Ready)) {
    return;
  }
  named_pose(index).joints = joints;
  save_poses();
}

bool DataMaker::reset_joint(const std::string& target) {
  if (!node_ || (running_ && state_ != State::Ready && !paused_)) {
    emit_log(QStringLiteral("스텝이 도는 중에는 리셋하지 않는다 — 일시정지하거나 중지한 뒤 누른다"));
    return false;
  }
  try {
    srf::msgs::ArmResetRequest request;
    request.target = target;
    const auto response =
        node_->call_service<srf::msgs::ArmResetRequest, srf::msgs::ArmResetResponse>("arm/reset", request);
    emit_log(QString("관절 리셋 %1 — %2").arg(qtext(target)).arg(response.success ? "요청했다 (서보가 돌아오는 데 1~2초)" : "실패"));
    arm_bias_.fill(0.0);
  bias_gain_ = 0.6;
  bias_last_error_ = 0.0;
    arm_jog_at_ = Clock::time_point{};  // 다음 수동 조작은 실제 자세에서 다시 시작
    return response.success;
  } catch (const std::exception& exception) {
    emit_log(QString("관절 리셋 실패: %1").arg(qtext(exception.what())));
    return false;
  }
}

bool DataMaker::go_pose(int index) {
  if (!node_ || !can_go_pose() || index < 0 || index >= kPoseCount) {
    return false;
  }
  ready_ = false;
  emit ready_changed(false);
  emit_log(QString("자세 %1 로 이동").arg(pose_name(index)));
  begin_smooth(named_pose(index), AfterSmooth::Ready);
  smooth_soft_ = true;  // begin_smooth 가 false 로 되돌리므로 그 뒤에 켠다
  return true;
}

void DataMaker::command_arm(const ArmPose& pose) {
  srf::msgs::JointState command;
  command.header.stamp = context_.now();
  command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  command.position = {pose.joints[0], pose.joints[1], pose.joints[2], pose.joints[3], gripper_};
  node_->publish(options_.arm_topic, std::move(command), srf::QOS_DEFAULT);
}

void DataMaker::command_twist(double linear, double angular) {
  const bool fresh = seconds_between(jog_at_, Clock::now()) < 0.3;  // jog 는 ~10 Hz 로 온다
  publish_twist(linear + (fresh ? jog_linear_ : 0.0), angular + (fresh ? jog_angular_ : 0.0));
}

void DataMaker::publish_twist(double linear, double angular) {
  srf::msgs::Twist twist;
  twist.linear.x = linear;
  twist.angular.z = angular;
  node_->publish(options_.cmd_topic, twist, srf::QOS_COMMAND);
}

void DataMaker::pause() {
  if (!running_ || paused_ || state_ == State::Idle || state_ == State::Connecting || state_ == State::Ready ||
      state_ == State::Done) {
    return;
  }
  command_stop();
  pause_path_ = path_distance();
  pause_yaw_ = base_yaw();
  paused_ = true;
  emit paused_changed(true);
  emit_log(QStringLiteral("일시정지 — W/A/S/D 로 방향을 잡고 P(또는 계속 버튼)로 이어간다"));
}

void DataMaker::resume() {
  if (!paused_) {
    return;
  }
  command_stop();
  // 수동으로 움직인 만큼 목표를 옮겨 남은 거리·각도를 그대로 둔다.
  const double dpath = path_distance() - pause_path_;
  const double dyaw = wrap_angle(base_yaw() - pause_yaw_);
  base_target_ += dpath;
  manual_path_ += dpath;
  manual_yaw_ += dyaw;
  settle_path_ += dpath;
  stall_path_ += dpath;
  base_target_yaw_ += dyaw;
  settle_yaw_ += dyaw;
  stall_yaw_ += dyaw;
  const auto now = Clock::now();
  state_since_ = now;  // 8 s·10 s 시간 초과를 다시 센다
  stall_since_ = now;
  settle_begin_ = now;
  capture_wait_since_ = now;
  arrived_ = false;
  paused_ = false;
  emit paused_changed(false);
  emit_log(QString("계속 — 수동으로 %1 m · %2° 움직였다")
               .arg(dpath, 0, 'f', 2)
               .arg(dyaw * 180.0 / kPi, 0, 'f', 1));
}

void DataMaker::jog(double linear, double angular) {
  if (!node_) {
    return;
  }
  const auto now = Clock::now();
  const bool prev_fresh = seconds_between(jog_at_, now) < 0.3;
  const double dt = prev_fresh ? seconds_between(jog_at_, now) : 0.0;
  const bool in_step = running_ && !paused_ && state_ != State::Ready;
  if (in_step && prev_fresh) {
    // 지금까지 보낸 수동 속도만큼 움직였으니 목표를 같이 옮긴다 (경로 거리는 부호 없음).
    if (forward_phase(phase_) && (state_ == State::MoveBase || state_ == State::SettleBase)) {
      const double moved = std::abs(jog_linear_) * dt;
      manual_path_ += moved;
      base_target_ += moved;
    }
    if (turn_phase(phase_) && (state_ == State::RotateBase || state_ == State::SettleRotate)) {
      const double turned = jog_angular_ * dt;
      manual_yaw_ += turned;
      base_target_yaw_ += turned;
    }
  }
  jog_linear_ = linear;
  jog_angular_ = angular;
  jog_at_ = now;
  if (in_step) {
    // 명령은 tick 이 자동 명령에 더해서 보낸다. 움직이는 동안은 정지 판정·시간 초과를 다시 센다.
    if (linear != 0.0 || angular != 0.0) {
      state_since_ = now;
      stall_since_ = now;
    }
    return;
  }
  command_twist(0.0, 0.0);  // 대기·일시정지 중: 수동 속도만 나간다
}

bool DataMaker::jog_arm(int joint, double delta) {
  if (!node_ || !running_ || state_ != State::Ready || joint < 0 || joint > 4) {
    return false;
  }
  // 실제 OpenMANIPULATOR-X 가동 범위 (rad). 그리퍼는 m.
  static constexpr std::array<std::array<double, 2>, 5> kLimit{{{-2.827, 2.827},
                                                             {-1.79, 1.57},
                                                             {-0.94, 1.38},
                                                             {-1.75, 2.04},
                                                             {-0.010, 0.019}}};
  const auto now = Clock::now();
  if (seconds_between(arm_jog_at_, now) > 0.5) {
    arm_jog_pose_ = current_pose();  // 새로 누를 때마다 실제 자세에서 시작
  }
  arm_jog_at_ = now;
  const auto& limit = kLimit[static_cast<std::size_t>(joint)];
  double& value = joint < 4 ? arm_jog_pose_.joints[static_cast<std::size_t>(joint)] : arm_jog_pose_.gripper;
  value = std::clamp(value + delta, limit[0], limit[1]);
  gripper_ = arm_jog_pose_.gripper;
  command_arm(arm_jog_pose_);
  return true;
}

void DataMaker::command_base(double linear) { command_twist(linear, 0.0); }

void DataMaker::command_stop() { command_twist(0.0, 0.0); }

DataMaker::CaptureResult DataMaker::capture_or_wait(QString& error) {
  // 수동으로 움직이는 중에는 찍지 않는다 (멈추고 settle 이 지나야 찍는다).
  if ((jog_linear_ != 0.0 || jog_angular_ != 0.0) && seconds_between(jog_at_, Clock::now()) < 0.6) {
    return CaptureResult::Waiting;
  }
  if (capture(error)) {
    capture_waiting_ = false;
    return CaptureResult::Ok;
  }
  const auto now = Clock::now();
  if (!capture_waiting_) {
    capture_waiting_ = true;
    capture_wait_since_ = now;
    emit_log(QString("%1 — 새 프레임을 기다린다").arg(error));
  }
  if (seconds_between(capture_wait_since_, now) < 8.0) {
    return CaptureResult::Waiting;
  }
  capture_waiting_ = false;
  return CaptureResult::Failed;
}

bool DataMaker::frames_ready(QString& error) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  if (!have_color_ || seconds_between(color_at_, now) > 3.0) {
    error = QStringLiteral("D435 color 프레임이 없다");
    return false;
  }
  if (!have_depth_ || seconds_between(depth_at_, now) > 3.0) {
    error = QStringLiteral("D435 depth 프레임이 없다");
    return false;
  }
  if (options_.pi_required && (!have_pi_ || seconds_between(pi_at_, now) > 3.0)) {
    error = QStringLiteral("Pi camera 프레임이 없다 (--no-pi 로 건너뛸 수 있다)");
    return false;
  }
  return true;
}

bool DataMaker::capture(QString& error) {
  srf::msgs::Image color;
  srf::msgs::Image depth;
  srf::msgs::Image pi;
  bool has_pi = false;
  srf::msgs::Odometry odom;
  std::map<std::string, double> joints;
  double path = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = Clock::now();
    if (!have_color_ || seconds_between(color_at_, now) > 3.0) {
      error = QStringLiteral("D435 color 프레임이 없다");
      return false;
    }
    if (!have_depth_ || seconds_between(depth_at_, now) > 3.0) {
      error = QStringLiteral("D435 depth 프레임이 없다");
      return false;
    }
    color = color_;
    depth = depth_;
    if (!pi_phase(phase_)) {
      // 팔만 움직이는 스텝: Pi 사진은 저장하지 않는다 (몸통 고정이라 똑같다).
    } else if (have_pi_ && seconds_between(pi_at_, now) <= 2.0) {
      pi = pi_;
      has_pi = true;
    } else if (options_.pi_required) {
      error = QStringLiteral("Pi camera 프레임이 없다");
      return false;
    }
    odom = odom_;
    joints = joints_;
    path = path_;
  }
  if (!has_pi && pi_phase(phase_)) {
    emit_log(QStringLiteral("Pi 프레임이 없어 이 장은 D435만 저장한다"));
  }

  const Phase& phase = phases_[static_cast<std::size_t>(phase_)];
  const int number = step_ + 1;
  char stem[16];
  std::snprintf(stem, sizeof(stem), "%04d", number);
  const std::filesystem::path base = std::filesystem::path(session_path_) / phase.dir;
  const std::filesystem::path color_path = base / "rs_color" / (std::string(stem) + ".jpg");
  const std::filesystem::path depth_path = base / "rs_depth" / (std::string(stem) + ".png");
  const std::filesystem::path depth_vis_path = base / "rs_depth_vis" / (std::string(stem) + ".jpg");
  const std::filesystem::path pi_path = base / "pi_color" / (std::string(stem) + ".jpg");

  if (!save_color_jpeg(color, color_path, error)) {
    return false;
  }
  if (!save_depth_png(depth, depth_path, error)) {
    return false;
  }
  if (!save_depth_vis_jpeg(depth, depth_vis_path, error)) {
    return false;
  }
  if (has_pi && !save_pi_jpeg(pi, pi_path, error)) {
    return false;
  }

  srf::Json row = srf::Json::object();
  row["index"] = captured_ + 1;
  row["phase"] = phase.dir;
  row["phase_title"] = phase.title.toStdString();
  row["phase_index"] = phase_;
  row["phase_step"] = number;
  row["phase_count"] = phase.count;
  row["time"] = local_time_text("%Y-%m-%dT%H:%M:%S");
  row["rs_color"] = (std::filesystem::path(phase.dir) / "rs_color" / (std::string(stem) + ".jpg")).string();
  row["rs_depth"] = (std::filesystem::path(phase.dir) / "rs_depth" / (std::string(stem) + ".png")).string();
  row["rs_depth_vis"] =
      (std::filesystem::path(phase.dir) / "rs_depth_vis" / (std::string(stem) + ".jpg")).string();
  row["pi_color"] = has_pi
                        ? (std::filesystem::path(phase.dir) / "pi_color" / (std::string(stem) + ".jpg")).string()
                        : "";
  int log_min_mm = 0;
  int log_max_mm = 0;
  double log_valid = 0.0;
  {
    std::uint16_t min_mm = 65535, max_mm = 0;
    std::size_t valid = 0;
    for (std::uint32_t y = 0; y < depth.height; ++y) {
      const std::size_t row_offset = static_cast<std::size_t>(y) * depth.step;
      for (std::uint32_t x = 0; x < depth.width; ++x) {
        const std::size_t offset = row_offset + static_cast<std::size_t>(x) * 2U;
        if (offset + 1 >= depth.data.size()) break;
        const std::uint16_t mm = static_cast<std::uint16_t>(depth.data[offset]) |
                                 (static_cast<std::uint16_t>(depth.data[offset + 1]) << 8U);
        if (mm == 0) continue;
        ++valid;
        min_mm = std::min(min_mm, mm);
        max_mm = std::max(max_mm, mm);
      }
    }
    row["depth_stats"] = srf::Json::object();
    row["depth_stats"]["min_mm"] = valid ? static_cast<int>(min_mm) : 0;
    row["depth_stats"]["max_mm"] = valid ? static_cast<int>(max_mm) : 0;
    row["depth_stats"]["valid_ratio"] =
        depth.width * depth.height == 0 ? 0.0 : static_cast<double>(valid) / (depth.width * static_cast<double>(depth.height));
    log_min_mm = valid ? static_cast<int>(min_mm) : 0;
    log_max_mm = valid ? static_cast<int>(max_mm) : 0;
    log_valid = depth.width * depth.height == 0 ? 0.0 : static_cast<double>(valid) / (depth.width * static_cast<double>(depth.height));
  }
  row["stamp"] = srf::Json::object();
  row["stamp"]["rs_color"] = color.header.stamp;
  row["stamp"]["rs_depth"] = depth.header.stamp;
  row["stamp"]["pi_color"] = has_pi ? pi.header.stamp : 0.0;
  row["size"] = srf::Json::object();
  row["size"]["rs_color"] = srf::Json::array();
  row["size"]["rs_color"].push(static_cast<int>(color.width));
  row["size"]["rs_color"].push(static_cast<int>(color.height));
  row["size"]["rs_depth"] = srf::Json::array();
  row["size"]["rs_depth"].push(static_cast<int>(depth.width));
  row["size"]["rs_depth"].push(static_cast<int>(depth.height));
  row["odom"] = srf::Json::object();
  row["odom"]["x"] = std::round(odom.pose.pose.position.x * 1e4) / 1e4;
  row["odom"]["y"] = std::round(odom.pose.pose.position.y * 1e4) / 1e4;
  row["odom"]["yaw"] =
      std::round(srf::tfmath::yaw_of(odom.pose.pose.orientation) * 1e4) / 1e4;
  row["path_m"] = std::round(path * 1e4) / 1e4;
  row["target"] = srf::Json::object();
  if (forward_phase(phase_)) {
    row["target"]["distance_m"] = std::round(base_target_ * 1e4) / 1e4;
  } else {
    row["target"]["joints"] = array4(step_target_);
    row["target"]["yaw_deg"] = std::round(step_target_[0] * 180.0 / kPi * 100.0) / 100.0;
  }
  row["joints"] = srf::Json::object();
  for (const auto& [name, position] : joints) {
    row["joints"][name] = std::round(position * 1e6) / 1e6;
  }
  frames_ << row.dump() << "\n";
  frames_.flush();

  ++captured_;
  ++overall_done_;
  emit phase_status(phase.title, number, phase.count, overall_done_, overall_total_);
  // 무엇이 어디에 얼마나 저장됐는지 장비별로 남긴다.
  const auto size_text = [](const std::filesystem::path& path) {
    std::error_code ec;
    const auto bytes = std::filesystem::file_size(path, ec);
    return ec ? QStringLiteral("?") : QString("%1 KB").arg(static_cast<double>(bytes) / 1024.0, 0, 'f', 1);
  };
  // 한 줄: 장비별로 몇 번째 장인지·해상도·크기. 팔만 움직이는 스텝은 picam 을 저장하지 않는다.
  QString pi_text;
  if (has_pi) {
    pi_text = QString("picam %1/%2 %3x%4 %5").arg(number).arg(phase.count).arg(pi.width).arg(pi.height).arg(size_text(pi_path));
  } else if (!pi_phase(phase_)) {
    pi_text = QStringLiteral("picam 저장 안 함(팔만 이동)");
  } else {
    pi_text = QStringLiteral("picam 저장 못 함(프레임 없음)");
  }
  emit_log(QString("저장 %1/%2 · %3 · rs-rgb %4/%5 %6x%7 %8 · rs-depth %4/%5 %9x%10 %11 (vis, 유효 %12%, %13~%14mm) · %15")
               .arg(captured_)
               .arg(overall_total_)
               .arg(qtext(phase.dir))
               .arg(number)
               .arg(phase.count)
               .arg(color.width)
               .arg(color.height)
               .arg(size_text(color_path))
               .arg(depth.width)
               .arg(depth.height)
               .arg(size_text(depth_path))
               .arg(log_valid * 100.0, 0, 'f', 0)
               .arg(log_min_mm)
               .arg(log_max_mm)
               .arg(pi_text));
  return true;
}

void DataMaker::update_arm_bias(const std::array<double, 4>& target) {
  // joint3 만 보정한다. D435 를 손목에 달아서 joint3 이 중력으로 처지고,
  // joint1/2/4 는 스텝 사이 이동 중이라 적분하면 오히려 크게 어긋난다.
  constexpr std::size_t kJoint = 2;
  const auto now = Clock::now();
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_joints_ || seconds_between(joints_at_, now) > 0.5) {
    return;
  }
  const auto found = joints_.find(kJointNames[kJoint]);
  if (found == joints_.end()) {
    return;
  }
  const double actual = found->second;
  if (!std::isfinite(bias_last_actual_) || std::abs(actual - bias_last_actual_) > 0.0015) {
    bias_last_actual_ = actual;
    bias_still_since_ = now;
    return;
  }
  if (seconds_between(bias_still_since_, now) < 0.35) {
    return;
  }
  const double error = target[kJoint] - actual;
  // 허용 오차 안(도달 판정이 곧 난다)에서는 적분하지 않는다. Dynamixel 불감대 때문에 실제값이 안 움직여
  // 오차가 남으면 적분이 -0.12 rad 까지 밀려 명령이 목표에서 멀어진다 (j3 가 5° 처졌던 원인).
  if (std::abs(error) < kArmStepTolerance[kJoint] * 0.6) {
    return;
  }
  // 부호가 뒤집혔다 = 목표를 지나쳤다. 이득을 절반으로 줄여 왕복을 감쇠시킨다 (고정하면 엉뚱한 값에 갇힌다).
  if (bias_last_error_ * error < 0.0) {
    bias_gain_ = std::max(0.05, bias_gain_ * 0.5);
  }
  bias_last_error_ = error;
  const double step = std::clamp(error * bias_gain_, -0.03, 0.03);
  arm_bias_[kJoint] = std::clamp(arm_bias_[kJoint] + step, -0.30, 0.30);
}

bool DataMaker::joints_near(const std::array<double, 4>& target, double tolerance) const {
  return joints_near(target, std::array<double, 4>{tolerance, tolerance, tolerance, tolerance});
}

bool DataMaker::joints_near(const std::array<double, 4>& target,
                            const std::array<double, 4>& tolerance) const {
  std::lock_guard<std::mutex> lock(mutex_);
  // joint_states 가 잠깐(≤1.5 s) 끊겨도 마지막 값으로 판정한다 (Wi-Fi 지터에 멈추지 않게).
  if (!have_joints_ || seconds_between(joints_at_, Clock::now()) > 1.5) {
    return false;
  }
  for (std::size_t index = 0; index < 4; ++index) {
    const auto found = joints_.find(kJointNames[index]);
    if (found == joints_.end() || std::abs(found->second - target[index]) > tolerance[index]) {
      return false;
    }
  }
  return true;
}

ArmPose DataMaker::current_pose() const {
  ArmPose pose = stow_;
  std::lock_guard<std::mutex> lock(mutex_);
  for (std::size_t index = 0; index < 4; ++index) {
    if (const auto found = joints_.find(kJointNames[index]); found != joints_.end()) {
      pose.joints[index] = found->second;
    }
  }
  pose.gripper = gripper_;
  return pose;
}

double DataMaker::path_distance() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return path_;
}

double DataMaker::base_yaw() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return yaw_;
}

bool DataMaker::odom_fresh(double max_age) const {
  std::lock_guard<std::mutex> lock(mutex_);
  return have_odom_ && seconds_between(odom_at_, Clock::now()) <= max_age;
}

void DataMaker::fail(const QString& message) {
  if (!running_) {
    return;
  }
  close_session(false, QString("실패: %1").arg(message));
}

void DataMaker::emit_log(const QString& message) {
  emit log_message(QString("[%1] %2").arg(now_text(), message));
}

std::array<double, 4> DataMaker::interpolate(const std::array<double, 4>& from,
                                             const std::array<double, 4>& to, double ratio) {
  std::array<double, 4> out{};
  for (std::size_t index = 0; index < 4; ++index) {
    out[index] = from[index] + (to[index] - from[index]) * ratio;
  }
  return out;
}

QString DataMaker::now_text() {
  const std::time_t now = std::time(nullptr);
  std::tm local{};
  localtime_r(&now, &local);
  char text[16];
  std::strftime(text, sizeof(text), "%H:%M:%S", &local);
  return QString::fromLatin1(text);
}

}  // namespace srf_recycling_ws::datamaker
