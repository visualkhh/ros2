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
constexpr double kArmSpeed = 0.7;      // rad/s, 큰 자세 이동 (stow·복귀)
constexpr double kArmStepTolerance = 0.0065;   // 스텝 목표 도달 판정 (rad)
constexpr double kSmoothTolerance = 0.015;     // stow·복귀 도달 판정 (rad)

constexpr std::array<double, 4> kStowJoints{0.0, -1.7500, 1.3440, 0.9023};
// 주행/ stow 좌우용: stow 에서 joint4 만 올려 손목 카메라가 정면 아래(약 24°)를 본다.
// j4=0.30 rad (17.2°) — 실제 URDF 상한 0.35 rad 안쪽. 바닥은 앞 0.75 m 부근.
constexpr std::array<double, 4> kDriveJoints{0.0, -1.7500, 1.3440, 0.3000};
constexpr std::array<double, 4> kArmUpJoints{0.0, -1.0000, 0.3000, 0.7000};
constexpr std::array<double, 4> kLookJoints{0.0, -1.2000, 0.6000, 0.8000};
constexpr std::array<double, 4> kLowJoints{0.0, -1.4000, 0.8000, 0.9000};
// joint2·joint3 을 앞으로 내밀어 앞쪽 아래(약 0.8 m) 물체를 보는 자세.
constexpr std::array<double, 4> kFrontJoints{0.0, -0.4363, 0.5236, -0.0873};
constexpr double kYawTolerance = 0.0087;  // 0.5°
constexpr const char* kJointNames[4] = {"joint1", "joint2", "joint3", "joint4"};

// 수동/자동 스텝 번호: 3 stow 좌, 6 올려 좌, 8 물건 좌, 10 낮은 좌, 12 앞아래 좌. 나머지 짝은 우.
bool left_sweep(int phase) {
  return phase == 3 || phase == 6 || phase == 8 || phase == 10 || phase == 12;
}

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
      },
      srf::QOS_SENSOR_DATA);
  node_->subscribe<srf::msgs::Image>(
      options_.depth_topic,
      [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        depth_ = message;
        have_depth_ = true;
        depth_at_ = Clock::now();
      },
      srf::QOS_SENSOR_DATA);
  node_->subscribe<srf::msgs::Image>(
      options_.pi_topic,
      [this](const srf::msgs::Image& message) {
        std::lock_guard<std::mutex> lock(mutex_);
        pi_ = message;
        have_pi_ = true;
        pi_at_ = Clock::now();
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
          if (distance < 0.2) {  // 순간이동(초기화·재배치)은 거리에서 뺀다
            path_ += distance;
          }
          const double delta_yaw = wrap_angle(yaw - last_odom_yaw_);
          if (std::abs(delta_yaw) < 0.5) {  // 회전 누적 (랩 ±180° 처리)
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
        }
        have_joints_ = true;
        joints_at_ = Clock::now();
      },
      srf::QOS_DEFAULT);

  timer_ = new QTimer(this);
  timer_->setInterval(20);  // 50 Hz 상태 기계
  connect(timer_, &QTimer::timeout, this, [this] { tick(); });
  timer_->start();

  const auto phase = [](const char* dir, const QString& title, int count) {
    return Phase{dir, title, count};
  };
  phases_ = {phase("01_forward", QStringLiteral("1. 전진 (stow)"), options_.forward_count),
             phase("02_base_left", QStringLiteral("2. 로봇 좌"), options_.yaw_count),
             phase("03_base_right", QStringLiteral("3. 로봇 우"), options_.yaw_count),
             phase("04_stow_left", QStringLiteral("4. stow 좌"), options_.yaw_count),
             phase("05_stow_right", QStringLiteral("5. stow 우"), options_.yaw_count),
             phase("06_arm_up", QStringLiteral("6. 팔 올리기"), options_.arm_count),
             phase("07_raise_left", QStringLiteral("7. 올려 좌"), options_.yaw_count),
             phase("08_raise_right", QStringLiteral("8. 올려 우"), options_.yaw_count),
             phase("09_look_left", QStringLiteral("9. 물건 좌"), options_.yaw_count),
             phase("10_look_right", QStringLiteral("10. 물건 우"), options_.yaw_count),
             phase("11_low_left", QStringLiteral("11. 낮은 좌"), options_.yaw_count),
             phase("12_low_right", QStringLiteral("12. 낮은 우"), options_.yaw_count),
             phase("13_front_left", QStringLiteral("13. 앞아래 좌"), options_.yaw_count),
             phase("14_front_right", QStringLiteral("14. 앞아래 우"), options_.yaw_count)};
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
  phases_[0].count = options_.forward_count;
  phases_[5].count = options_.arm_count;
  for (std::size_t index = 0; index < phases_.size(); ++index) {
    if (index != 0 && index != 5) {
      phases_[index].count = options_.yaw_count;
    }
  }
}

QString DataMaker::session_dir() const { return qtext(session_path_); }

QString DataMaker::camera_summary() const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  const auto age = [&now](bool have, Clock::time_point at) -> QString {
    if (!have) {
      return QStringLiteral("없음");
    }
    return QString("%1s").arg(seconds_between(at, now), 0, 'f', 1);
  };
  return QString("D435 color %1 · depth %2 · Pi %3")
      .arg(age(have_color_, color_at_), age(have_depth_, depth_at_), age(have_pi_, pi_at_));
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
    overall_total_ += phase.count;
  }
  captured_ = 0;
  phase_ = 0;
  step_ = 0;
  command_joints_ = drive_.joints;
  gripper_ = 0.0;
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
  ArmPose target = drive_;
  if (index == 6 || index == 7) {
    target = arm_up_;
  } else if (index == 8 || index == 9) {
    target = look_;
  } else if (index == 10 || index == 11) {
    target = low_;
  } else if (index == 12 || index == 13) {
    target = front_;
  }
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
  if (!running_) {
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
        fail(QStringLiteral("팔 자세 이동이 25초 안에 끝나지 않았다"));
      }
      return;
    }

    case State::MoveBase: {
      if (!odom_fresh(1.5)) {
        fail(QStringLiteral("odom 이 오지 않는다"));
        return;
      }
      const double path = path_distance();
      if (path >= base_target_ - 0.001) {
        command_stop();
        settle_path_ = path;
        state_ = State::SettleBase;
        state_since_ = now;
        return;
      }
      if (seconds_between(stall_since_, now) > 1.5) {
        if (path - stall_path_ < 0.001) {
          fail(QString("전진이 멈췄다 (목표 %1 m, 현재 %2 m) — 충돌/장애물 확인")
                   .arg(base_target_, 0, 'f', 3)
                   .arg(path, 0, 'f', 3));
          return;
        }
        stall_path_ = path;
        stall_since_ = now;
      }
      const double error = base_target_ - path;
      const double speed = std::clamp(error * 2.0, 0.02, options_.base_speed);
      command_base(speed);
      if (seconds_between(state_since_, now) > 8.0) {
        fail(QString("전진 스텝 시간 초과 (목표 %1 m, 현재 %2 m)")
                 .arg(base_target_, 0, 'f', 3)
                 .arg(path, 0, 'f', 3));
      }
      return;
    }

    case State::SettleBase: {
      command_stop();
      if (seconds_between(state_since_, now) < options_.settle_sec) {
        return;
      }
      const double path = path_distance();
      if (std::abs(path - settle_path_) > 0.002) {
        // 아직 굴러가는 중이면 다시 기다린다.
        settle_path_ = path;
        state_since_ = now;
        return;
      }
      QString error;
      if (!capture(error)) {
        fail(error);
        return;
      }
      next_step();
      return;
    }

    case State::RotateBase: {
      if (!odom_fresh(1.5)) {
        fail(QStringLiteral("odom 이 오지 않는다"));
        return;
      }
      const double yaw = base_yaw();
      const double error = base_target_yaw_ - yaw;
      if (std::abs(error) <= kYawTolerance) {
        command_stop();
        settle_yaw_ = yaw;
        state_ = State::SettleRotate;
        state_since_ = now;
        return;
      }
      if (seconds_between(stall_since_, now) > 1.5) {
        if (std::abs(yaw - stall_yaw_) < 0.005) {
          fail(QString("로봇 회전이 멈췄다 (목표 %1°, 현재 %2°) — 충돌/장애물 확인")
                   .arg(base_target_yaw_ * 180.0 / kPi, 0, 'f', 1)
                   .arg(yaw * 180.0 / kPi, 0, 'f', 1));
          return;
        }
        stall_yaw_ = yaw;
        stall_since_ = now;
      }
      const double speed = std::copysign(std::clamp(std::abs(error) * 2.0, 0.08, 0.5), error);
      command_twist(0.0, speed);
      if (seconds_between(state_since_, now) > 8.0) {
        fail(QString("로봇 회전 스텝 시간 초과 (목표 %1°, 현재 %2°)")
                 .arg(base_target_yaw_ * 180.0 / kPi, 0, 'f', 1)
                 .arg(yaw * 180.0 / kPi, 0, 'f', 1));
      }
      return;
    }

    case State::SettleRotate: {
      command_stop();
      if (seconds_between(state_since_, now) < options_.settle_sec) {
        return;
      }
      const double yaw = base_yaw();
      if (std::abs(yaw - settle_yaw_) > 0.005) {
        settle_yaw_ = yaw;
        state_since_ = now;
        return;
      }
      if (!base_capture_) {
        phase_done();
        return;
      }
      QString error;
      if (!capture(error)) {
        fail(error);
        return;
      }
      next_step();
      return;
    }

    case State::WaitJoints: {
      if (now - last_arm_command_ >= std::chrono::milliseconds(100)) {
        command_arm(ArmPose{step_target_, gripper_});
        last_arm_command_ = now;
      }
      if (joints_near(step_target_, kArmStepTolerance)) {
        if (seconds_between(state_since_, now) >= 0.1) {
          QString error;
          if (!capture(error)) {
            fail(error);
            return;
          }
          next_step();
        }
        return;
      }
      if (seconds_between(state_since_, now) > 6.0) {
        fail(QString("관절이 %1초 안에 목표에 도달하지 않았다 (joint1 %2°)")
                 .arg(6)
                 .arg(step_target_[0] * 180.0 / kPi, 0, 'f', 1));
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
    ready = ready && have_odom_ && have_joints_ && seconds_between(odom_at_, now) < 2.0 &&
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
  settings["forward_count"] = options_.forward_count;
  settings["arm_count"] = options_.arm_count;
  settings["yaw_deg"] = options_.yaw_deg;
  settings["yaw_count"] = options_.yaw_count;
  settings["base_speed_mps"] = options_.base_speed;
  settings["settle_sec"] = options_.settle_sec;
  settings["pi_required"] = options_.pi_required;
  meta["settings"] = std::move(settings);
  srf::Json poses = srf::Json::object();
  poses["stow"] = pose_json(stow_);
  poses["drive"] = pose_json(drive_);
  poses["arm_up"] = pose_json(arm_up_);
  poses["look"] = pose_json(look_);
  poses["low"] = pose_json(low_);
  poses["front"] = pose_json(front_);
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
  ready_ = false;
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

  if (index == 0) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      path_ = 0.0;
      have_last_odom_ = false;
    }
    base_target_ = options_.forward_distance / static_cast<double>(options_.forward_count);
    settle_path_ = 0.0;
    stall_path_ = 0.0;
    stall_since_ = Clock::now();
    command_stop();
    state_ = State::MoveBase;
    return;
  }

  if (index == 1 || index == 2) {  // 로봇 몸통 회전 (바퀴)
    active_pose_ = drive_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      yaw_ = 0.0;
      have_last_odom_ = false;
    }
    const double sign = index == 1 ? 1.0 : -1.0;
    base_target_yaw_ = sign * options_.yaw_deg * kPi / 180.0 / static_cast<double>(phase.count);
    base_capture_ = true;
    stall_yaw_ = 0.0;
    stall_since_ = Clock::now();
    command_arm(drive_);
    command_stop();
    state_ = State::RotateBase;
    return;
  }
  if (index == 3 || index == 4) {
    active_pose_ = drive_;
  } else if (index == 5 || index == 6 || index == 7) {
    active_pose_ = arm_up_;
  } else if (index == 8 || index == 9) {
    active_pose_ = look_;
  } else if (index == 10 || index == 11) {
    active_pose_ = low_;
  } else {
    active_pose_ = front_;
  }
  if (index == 5) {
    // 주행 자세 → 올리기: step 1..N 사이를 선형 보간
    step_target_ = interpolate(drive_.joints, arm_up_.joints, 1.0 / static_cast<double>(phase.count));
  } else {
    const double sign = left_sweep(index) ? 1.0 : -1.0;
    const double yaw = sign * options_.yaw_deg * kPi / 180.0 / static_cast<double>(phase.count);
    step_target_ = active_pose_.joints;
    step_target_[0] = yaw;
  }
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

  switch (phase_) {
    case 0:
      start_phase(1);  // 전진 후 로봇 몸통 좌
      return;
    case 1:
      start_phase(2);  // 몸통 좌 → 몸통 우 (둘 다 0으로 복귀)
      return;
    case 2:
      start_phase(3);  // 몸통 우 → stow 좌
      return;
    case 3:
      begin_prepose_phase(4, drive_);  // 정면으로 돌아온 뒤 stow 우
      return;
    case 4:
      begin_prepose_phase(5, drive_);  // 정면에서 팔 올리기
      return;
    case 5:
      start_phase(6);  // 올린 자세에서 좌
      return;
    case 6:
      begin_prepose_phase(7, arm_up_);
      return;
    case 7:
      begin_prepose_phase(8, look_);
      return;
    case 8:
      begin_prepose_phase(9, look_);
      return;
    case 9:
      begin_prepose_phase(10, low_);
      return;
    case 10:
      begin_prepose_phase(11, low_);
      return;
    case 11:
      begin_prepose_phase(12, front_);
      return;
    case 12:
      begin_prepose_phase(13, front_);
      return;
    case 13:
      begin_smooth(stow_, AfterSmooth::Finish);
      return;
    default:
      fail(QStringLiteral("스텝 순서 오류"));
  }
}

void DataMaker::next_step() {
  const Phase& phase = phases_[static_cast<std::size_t>(phase_)];
  ++step_;
  if (step_ >= phase.count) {
    if (phase_ == 1 || phase_ == 2) {
      // 60° 밖으로 찍은 뒤 0°로 복귀 (캡처 없음) → 다음 스텝
      base_target_yaw_ = 0.0;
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

  if (phase_ == 0) {
    base_target_ = static_cast<double>(step_ + 1) * options_.forward_distance /
                   static_cast<double>(options_.forward_count);
    stall_path_ = path_distance();
    stall_since_ = Clock::now();
    state_ = State::MoveBase;
    return;
  }

  if (phase_ == 1 || phase_ == 2) {
    const double sign = phase_ == 1 ? 1.0 : -1.0;
    base_target_yaw_ = sign * options_.yaw_deg * kPi / 180.0 *
                       static_cast<double>(step_ + 1) / static_cast<double>(phase.count);
    stall_yaw_ = base_yaw();
    stall_since_ = Clock::now();
    state_ = State::RotateBase;
    return;
  }

  if (phase_ == 5) {
    step_target_ = interpolate(drive_.joints, arm_up_.joints,
                               static_cast<double>(step_ + 1) / static_cast<double>(phase.count));
  } else {
    const double sign = left_sweep(phase_) ? 1.0 : -1.0;
    step_target_ = active_pose_.joints;
    step_target_[0] = sign * options_.yaw_deg * kPi / 180.0 *
                      static_cast<double>(step_ + 1) / static_cast<double>(phase.count);
  }
  command_arm(ArmPose{step_target_, gripper_});
  last_arm_command_ = Clock::now();
  state_ = State::WaitJoints;
}

void DataMaker::begin_smooth(const ArmPose& target, AfterSmooth after) {
  smooth_target_ = target;
  smooth_target_.gripper = gripper_;
  after_smooth_ = after;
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

void DataMaker::command_arm(const ArmPose& pose) {
  srf::msgs::JointState command;
  command.header.stamp = context_.now();
  command.name = {"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"};
  command.position = {pose.joints[0], pose.joints[1], pose.joints[2], pose.joints[3], gripper_};
  node_->publish(options_.arm_topic, std::move(command), srf::QOS_DEFAULT);
}

void DataMaker::command_twist(double linear, double angular) {
  srf::msgs::Twist twist;
  twist.linear.x = linear;
  twist.angular.z = angular;
  node_->publish(options_.cmd_topic, twist, srf::QOS_COMMAND);
}

void DataMaker::command_base(double linear) { command_twist(linear, 0.0); }

void DataMaker::command_stop() { command_twist(0.0, 0.0); }

bool DataMaker::frames_ready(QString& error) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto now = Clock::now();
  if (!have_color_ || seconds_between(color_at_, now) > 1.0) {
    error = QStringLiteral("D435 color 프레임이 없다");
    return false;
  }
  if (!have_depth_ || seconds_between(depth_at_, now) > 1.0) {
    error = QStringLiteral("D435 depth 프레임이 없다");
    return false;
  }
  if (options_.pi_required && (!have_pi_ || seconds_between(pi_at_, now) > 1.0)) {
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
    if (!have_color_ || seconds_between(color_at_, now) > 1.0) {
      error = QStringLiteral("D435 color 프레임이 없다");
      return false;
    }
    if (!have_depth_ || seconds_between(depth_at_, now) > 1.0) {
      error = QStringLiteral("D435 depth 프레임이 없다");
      return false;
    }
    color = color_;
    depth = depth_;
    if (have_pi_ && seconds_between(pi_at_, now) <= 2.0) {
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
  if (!has_pi) {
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
  if (phase_ == 0) {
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
  emit_log(QString("저장 %1/%2 · %3 %4/%5")
               .arg(captured_)
               .arg(overall_total_)
               .arg(qtext(phase.dir))
               .arg(number)
               .arg(phase.count));
  return true;
}

bool DataMaker::joints_near(const std::array<double, 4>& target, double tolerance) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!have_joints_ || seconds_between(joints_at_, Clock::now()) > 0.5) {
    return false;
  }
  for (std::size_t index = 0; index < 4; ++index) {
    const auto found = joints_.find(kJointNames[index]);
    if (found == joints_.end() || std::abs(found->second - target[index]) > tolerance) {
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
