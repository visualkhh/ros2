#include "panels/camera_panel.hpp"

#include <QDialog>
#include <QFont>
#include <QImage>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <functional>

#include "hardwares/realsense/simulator_realsense.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr int kImageWidth = 184;  // 이미지가 셋(color · depth · Pi)이라 오른쪽 열이 창 높이(약 1200px)에 들어가게 줄였다 — 크게 보기 버튼이 있다
constexpr int kImageHeight = 138;

QRgb depth_color(std::uint16_t millimeters) {
  if (millimeters == 0) {
    return qRgb(0, 0, 0);
  }
  const double t = std::clamp((static_cast<double>(millimeters) / 1000.0 - 0.2) / 2.8, 0.0, 1.0);
  const double clamp = std::clamp(t, 0.0, 1.0);
  const auto red = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 3.0), 0.0, 1.0) * 255.0);
  const auto green = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 2.0), 0.0, 1.0) * 255.0);
  const auto blue = static_cast<int>(std::clamp(1.5 - std::abs(4.0 * clamp - 1.0), 0.0, 1.0) * 255.0);
  return qRgb(red, green, blue);
}

}  // namespace

CameraPanel::CameraPanel(SimulatorRealSense& camera, QWidget* parent)
    : QWidget(parent), camera_(camera) {
  setObjectName("camera-panel");
  setMinimumWidth(280);
  setMaximumWidth(360);
  setStyleSheet(
      "#camera-panel { background: #11161f; color: #dbe4f0; }"
      "QLabel { color: #b8c4d6; }"
      "QLabel#camera-image { background: #000; border: 1px solid #2a3648; }");

  auto* layout = new QVBoxLayout(this);
  layout->setContentsMargins(10, 10, 10, 10);
  layout->setSpacing(6);

  auto* title = new QLabel("REALSENSE D435 (SIM)", this);
  QFont title_font = title->font();
  title_font.setBold(true);
  title->setFont(title_font);
  layout->addWidget(title);

  stats_ = new QLabel("waiting", this);
  stats_->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(stats_);

  auto* color_title = new QLabel("color", this);
  color_title->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(color_title);
  color_ = new QLabel("no frames", this);
  color_->setObjectName("camera-image");
  color_->setFixedSize(kImageWidth, kImageHeight);
  color_->setAlignment(Qt::AlignCenter);
  color_->setScaledContents(true);
  layout->addWidget(color_);

  // 큰 창: grab() 이 돌려주는 최신 이미지를 50 ms 마다 그린다
  const auto open_big = [this](const QString& title, std::function<QImage()> grab) {
    auto* dialog = new QDialog(this, Qt::Window);
    dialog->setAttribute(Qt::WA_DeleteOnClose);
    dialog->setWindowTitle(title);
    dialog->resize(1024, 768);
    auto* dialog_layout = new QVBoxLayout(dialog);
    auto* image = new QLabel(dialog);
    image->setAlignment(Qt::AlignCenter);
    image->setMinimumSize(640, 480);
    image->setStyleSheet("background:#000;");
    dialog_layout->addWidget(image);
    auto* timer = new QTimer(dialog);
    timer->setInterval(50);
    connect(timer, &QTimer::timeout, dialog, [image, grab = std::move(grab)] {
      const QImage source = grab();
      if (!source.isNull()) {
        image->setPixmap(QPixmap::fromImage(source).scaled(image->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
      }
    });
    timer->start();
    dialog->show();
  };
  auto* big = new QPushButton("D435 크게 보기", this);
  layout->addWidget(big);
  connect(big, &QPushButton::clicked, this, [this, open_big] {
    open_big("D435 camera (sim)", [this]() -> QImage {
      if (const auto frame = camera_.snapshot_color()) {
        if (frame->encoding == "rgb8" && frame->width > 0 && frame->height > 0) {
          return QImage(reinterpret_cast<const uchar*>(frame->data.data()), static_cast<int>(frame->width),
                        static_cast<int>(frame->height), static_cast<int>(frame->step), QImage::Format_RGB888).copy();
        }
      }
      return {};
    });
  });

  auto* depth_title = new QLabel("depth  0.2m(파랑) → 3.0m(빨강)", this);
  depth_title->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(depth_title);
  depth_ = new QLabel("no frames", this);
  depth_->setObjectName("camera-image");
  depth_->setFixedSize(kImageWidth, kImageHeight);
  depth_->setAlignment(Qt::AlignCenter);
  depth_->setScaledContents(true);
  layout->addWidget(depth_);

  auto* pi_title = new QLabel("RASPBERRY PI CAMERA (SIM) · 차체 정면", this);
  QFont pi_font = pi_title->font();
  pi_font.setBold(true);
  pi_title->setFont(pi_font);
  layout->addWidget(pi_title);
  pi_stats_ = new QLabel("waiting", this);
  pi_stats_->setStyleSheet("color: #8e9bb0; font-size: 11px;");
  layout->addWidget(pi_stats_);
  pi_ = new QLabel("no frames", this);
  pi_->setObjectName("camera-image");
  pi_->setFixedSize(kImageWidth, kImageHeight);
  pi_->setAlignment(Qt::AlignCenter);
  pi_->setScaledContents(true);
  layout->addWidget(pi_);
  auto* pi_big = new QPushButton("Pi 카메라 크게 보기", this);
  layout->addWidget(pi_big);
  connect(pi_big, &QPushButton::clicked, this, [this, open_big] {
    open_big("Raspberry Pi camera (sim)", [this]() -> QImage {
      QImage image;
      if (const auto jpeg = camera_.snapshot_pi_jpeg()) {
        image.loadFromData(jpeg->data(), static_cast<uint>(jpeg->size()), "JPEG");
      }
      return image;
    });
  });
  layout->addStretch(1);

  timer_ = new QTimer(this);
  timer_->setInterval(100);
  connect(timer_, &QTimer::timeout, this, [this] { refresh(); });
  timer_->start();
  refresh();
}

void CameraPanel::refresh() {
  if (const auto frame = camera_.snapshot_color()) {
    if (frame->encoding == "rgb8" && frame->width > 0 && frame->height > 0) {
      const QImage image(reinterpret_cast<const uchar*>(frame->data.data()),
                         static_cast<int>(frame->width), static_cast<int>(frame->height),
                         static_cast<int>(frame->step), QImage::Format_RGB888);
      color_->setPixmap(QPixmap::fromImage(image.copy()));
    }
  }

  if (const auto frame = camera_.snapshot_depth()) {
    if (frame->encoding == "16UC1" && frame->width > 0 && frame->height > 0) {
      QImage image(static_cast<int>(frame->width), static_cast<int>(frame->height),
                   QImage::Format_RGB32);
      image.fill(Qt::black);
      for (std::uint32_t y = 0; y < frame->height; ++y) {
        auto* line = reinterpret_cast<QRgb*>(image.scanLine(static_cast<int>(y)));
        for (std::uint32_t x = 0; x < frame->width; ++x) {
          if ((x & 1u) != 0 || (y & 1u) != 0) {
            continue;  // 2x2 샘플 = particle
          }
          const std::size_t offset =
              static_cast<std::size_t>(y) * frame->step + static_cast<std::size_t>(x) * 2;
          const std::uint16_t millimeters =
              static_cast<std::uint16_t>(frame->data[offset]) |
              static_cast<std::uint16_t>(frame->data[offset + 1] << 8);
          const QRgb color = depth_color(millimeters);
          line[x] = color;
        }
      }
      depth_->setPixmap(QPixmap::fromImage(image));
    }
  }

  const PiCameraStats pi_stats = camera_.pi_stats();
  if (pi_stats.frames != last_pi_frames_) {  // 새 프레임일 때만 JPEG 를 푼다
    if (const auto jpeg = camera_.snapshot_pi_jpeg()) {
      QImage image;
      if (image.loadFromData(jpeg->data(), static_cast<uint>(jpeg->size()), "JPEG")) {
        pi_->setPixmap(QPixmap::fromImage(image));
        last_pi_frames_ = pi_stats.frames;
      }
    }
  }
  char pi_text[96];
  std::snprintf(pi_text, sizeof(pi_text), "320x240 JPEG · %llu 장 · age %.2fs", static_cast<unsigned long long>(pi_stats.frames), pi_stats.age);
  pi_stats_->setText(QString::fromUtf8(pi_text));

  const RealSenseStats stats = camera_.stats();
  char text[160];
  std::snprintf(text, sizeof(text), "color %llu · depth %llu · age %.2fs / %.2fs",
                static_cast<unsigned long long>(stats.color_frames),
                static_cast<unsigned long long>(stats.depth_frames),
                stats.color_age, stats.depth_age);
  stats_->setText(QString::fromUtf8(text));
}

}  // namespace srf_recycling_ws::sim
