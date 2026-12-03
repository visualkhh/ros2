#include "main_window.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFont>
#include <QFormLayout>
#include <QFrame>
#include <QGridLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QLabel>
#include <QLineEdit>
#include <QPixmap>
#include <QPlainTextEdit>
#include <QProgressBar>
#include <QPushButton>
#include <QSpinBox>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace srf_recycling_ws::datamaker {

namespace {

QLabel* make_view(const QString& caption, QWidget* parent, QBoxLayout* layout) {
  auto* column = new QVBoxLayout();
  column->setContentsMargins(0, 0, 0, 0);
  column->setSpacing(4);
  auto* title = new QLabel(caption, parent);
  title->setStyleSheet("color:#9fb0c8;font-size:11px;");
  column->addWidget(title);
  auto* image = new QLabel(parent);
  image->setMinimumSize(320, 240);
  image->setAlignment(Qt::AlignCenter);
  image->setStyleSheet("background:#05070a;color:#5c6b80;border:1px solid #2a3648;");
  image->setText("waiting");
  image->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Expanding);
  column->addWidget(image, 1);
  layout->addLayout(column, 1);
  return image;
}

void set_preview(QLabel* label, const std::optional<QImage>& image) {
  if (label == nullptr) {
    return;
  }
  if (!image.has_value() || image->isNull()) {
    if (label->pixmap().isNull()) {
      label->setText("waiting");
    }
    return;
  }
  label->setText(QString());
  label->setPixmap(QPixmap::fromImage(*image).scaled(label->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
}

}  // namespace

MainWindow::MainWindow(DataMaker& maker, const Options& options, QWidget* parent)
    : QMainWindow(parent), maker_(maker) {
  build_ui(options);

  connect(&maker_, &DataMaker::log_message, this,
          [this](const QString& text) { log_->appendPlainText(text); });
  connect(&maker_, &DataMaker::phase_status, this,
          [this](const QString& phase, int step, int total, int overall, int overall_total) {
            if (overall_total <= 0) {
              phase_label_->setText("준비");
              progress_->setRange(0, 1);
              progress_->setValue(0);
              return;
            }
            progress_->setRange(0, overall_total);
            progress_->setValue(overall);
            phase_label_->setText(QString("%1 · %2/%3  (전체 %4/%5)")
                                      .arg(phase)
                                      .arg(step)
                                      .arg(total)
                                      .arg(overall)
                                      .arg(overall_total));
          });
  connect(&maker_, &DataMaker::ready_changed, this, [this](bool ready) {
    if (ready) {
      phase_label_->setText(QStringLiteral("준비 — 스텝 버튼을 누르세요"));
    }
    const bool enabled = ready || !maker_.running();
    for (auto* button : step_buttons_) {
      if (button != nullptr) {
        button->setEnabled(enabled);
      }
    }
  });
  connect(&maker_, &DataMaker::finished, this, [this](bool ok, const QString& message) {
    set_running_ui(false);
    phase_label_->setText(ok ? QStringLiteral("완료") : QStringLiteral("중지/실패"));
    log_->appendPlainText(ok ? QStringLiteral("✔ ") + message : QStringLiteral("✖ ") + message);
  });

  refresh_timer_ = new QTimer(this);
  refresh_timer_->setInterval(100);
  connect(refresh_timer_, &QTimer::timeout, this, [this] { refresh(); });
  refresh_timer_->start();
  refresh();
}

void MainWindow::build_ui(const Options& options) {
  setWindowTitle("data-maker — D435 + Pi 수집");
  resize(1480, 900);
  setStyleSheet(
      "QMainWindow { background:#0d1117; }"
      "QWidget { color:#dbe4f0; font-size:12px; }"
      "QGroupBox { border:1px solid #2a3648; border-radius:6px; margin-top:10px; padding-top:10px; }"
      "QGroupBox::title { subcontrol-origin: margin; left:10px; padding:0 4px; color:#9fb0c8; }"
      "QLineEdit, QSpinBox, QDoubleSpinBox, QPlainTextEdit { background:#111823; border:1px solid #2a3648;"
      " border-radius:4px; padding:3px 5px; selection-background-color:#2a5d9f; }"
      "QPushButton { background:#1b2636; border:1px solid #31425a; border-radius:4px; padding:6px 12px; }"
      "QPushButton:hover { background:#24344a; }"
      "QPushButton:disabled { color:#5c6b80; background:#141b25; }"
      "QProgressBar { border:1px solid #2a3648; border-radius:4px; background:#111823; text-align:center; }"
      "QProgressBar::chunk { background:#2f7d57; border-radius:3px; }");

  auto* central = new QWidget(this);
  auto* root = new QVBoxLayout(central);
  root->setContentsMargins(12, 10, 12, 10);
  root->setSpacing(8);

  auto* header = new QHBoxLayout();
  auto* title = new QLabel("DATA MAKER — RealSense D435 + Pi camera", central);
  QFont title_font = title->font();
  title_font.setBold(true);
  title_font.setPointSize(title_font.pointSize() + 2);
  title->setFont(title_font);
  header->addWidget(title);
  header->addStretch(1);
  session_label_ = new QLabel("세션: —", central);
  session_label_->setStyleSheet("color:#8e9bb0;");
  header->addWidget(session_label_);
  root->addLayout(header);

  auto* folder_row = new QHBoxLayout();
  folder_row->addWidget(new QLabel("저장 폴더", central));
  output_ = new QLineEdit(QString::fromStdString(options.output_dir), central);
  output_->setMinimumWidth(320);
  folder_row->addWidget(output_, 1);
  auto* browse = new QPushButton("찾아보기", central);
  folder_row->addWidget(browse);
  start_ = new QPushButton("● 시작", central);
  start_->setStyleSheet("background:#1f6b43;border:1px solid #2f9d63;padding:6px 18px;font-weight:bold;");
  full_ = new QPushButton("전체 자동", central);
  stop_ = new QPushButton("■ 중지", central);
  stop_->setStyleSheet("background:#6b2020;border:1px solid #9d2f2f;padding:6px 18px;font-weight:bold;");
  stop_->setEnabled(false);
  folder_row->addWidget(start_);
  folder_row->addWidget(full_);
  folder_row->addWidget(stop_);
  root->addLayout(folder_row);
  connect(browse, &QPushButton::clicked, this, [this] {
    const QString folder = QFileDialog::getExistingDirectory(this, "저장 폴더", output_->text());
    if (!folder.isEmpty()) {
      output_->setText(folder);
    }
  });
  connect(start_, &QPushButton::clicked, this, [this] {
    apply_options();
    maker_.start_manual();
  });
  connect(full_, &QPushButton::clicked, this, [this] {
    apply_options();
    maker_.start_full();
  });
  connect(stop_, &QPushButton::clicked, this, [this] { maker_.stop(); });

  auto* splitter = new QSplitter(Qt::Horizontal, central);
  root->addWidget(splitter, 1);

  auto* left = new QWidget(splitter);
  auto* preview_root = new QVBoxLayout(left);
  preview_root->setContentsMargins(0, 0, 0, 0);
  preview_root->setSpacing(6);
  auto* preview_grid = new QGridLayout();
  preview_grid->setHorizontalSpacing(10);
  preview_grid->setVerticalSpacing(8);
  auto* top_row = new QHBoxLayout();
  color_view_ = make_view("RealSense D435 · color", left, top_row);
  depth_view_ = make_view("RealSense D435 · depth (0.2m 파랑 → 3.0m 빨강)", left, top_row);
  preview_grid->addLayout(top_row, 0, 0);
  auto* bottom_row = new QHBoxLayout();
  pi_view_ = make_view("Raspberry Pi camera · color", left, bottom_row);
  auto* info_box = new QVBoxLayout();
  auto* info_title = new QLabel("상태", left);
  info_title->setStyleSheet("color:#9fb0c8;font-size:11px;");
  info_box->addWidget(info_title);
  camera_label_ = new QLabel("카메라: —", left);
  camera_label_->setStyleSheet("color:#b8c4d6;");
  camera_label_->setWordWrap(true);
  info_box->addWidget(camera_label_);
  robot_label_ = new QLabel("로봇: —", left);
  robot_label_->setStyleSheet("color:#b8c4d6;");
  robot_label_->setWordWrap(true);
  info_box->addWidget(robot_label_);
  auto* hint = new QLabel(
      "스텝: 전진 → 로봇 좌/우 → stow 좌/우 → 팔 올리기 → 올려 좌/우 → 물건 좌/우 → 낮은 좌/우 → 앞아래 좌/우.\n"
      "시작을 누르면 stow(j4 들어 정면 아래)로 접은 뒤 수동 스텝 버튼을 기다린다. 전체 자동은 14 스텝을 연속 실행한다.",
      left);
  hint->setWordWrap(true);
  hint->setStyleSheet("color:#7f8ea6;font-size:11px;");
  info_box->addWidget(hint);
  info_box->addStretch(1);
  auto* info_widget = new QWidget(left);
  info_widget->setLayout(info_box);
  bottom_row->addWidget(info_widget, 1);
  preview_grid->addLayout(bottom_row, 1, 0);
  preview_root->addLayout(preview_grid, 1);

  auto* right = new QWidget(splitter);
  auto* right_layout = new QVBoxLayout(right);
  right_layout->setContentsMargins(0, 0, 0, 0);
  right_layout->setSpacing(8);

  phase_label_ = new QLabel("준비", right);
  phase_label_->setStyleSheet("color:#dbe4f0;font-weight:bold;");
  right_layout->addWidget(phase_label_);
  progress_ = new QProgressBar(right);
  progress_->setRange(0, 1);
  progress_->setValue(0);
  progress_->setTextVisible(true);
  progress_->setFormat("%v / %m");
  right_layout->addWidget(progress_);

  auto* step_group = new QGroupBox("수동 스텝", right);
  auto* step_grid = new QGridLayout(step_group);
  step_grid->setHorizontalSpacing(6);
  step_grid->setVerticalSpacing(6);
  const auto add_step = [this, step_group, step_grid](int phase, const QString& label, int row, int column,
                                                      int span = 1) {
    auto* button = new QPushButton(label, step_group);
    button->setMinimumHeight(26);
    button->setStyleSheet("background:#172233;border:1px solid #2f4663;text-align:center;");
    connect(button, &QPushButton::clicked, this, [this, phase] {
      apply_options();
      maker_.run_phase(phase);
    });
    step_grid->addWidget(button, row, column, 1, span);
    step_buttons_[static_cast<std::size_t>(phase)] = button;
  };
  add_step(0, "전진", 0, 0, 2);
  add_step(1, "로봇 좌", 1, 0);
  add_step(2, "로봇 우", 1, 1);
  add_step(3, "stow 좌", 2, 0);
  add_step(4, "stow 우", 2, 1);
  add_step(5, "팔 올리기", 3, 0, 2);
  add_step(6, "올려 좌", 4, 0);
  add_step(7, "올려 우", 4, 1);
  add_step(8, "물건 좌", 5, 0);
  add_step(9, "물건 우", 5, 1);
  add_step(10, "낮은 좌", 6, 0);
  add_step(11, "낮은 우", 6, 1);
  add_step(12, "앞아래 좌", 7, 0);
  add_step(13, "앞아래 우", 7, 1);
  right_layout->addWidget(step_group);

  auto* settings = new QGroupBox("스텝 설정", right);
  auto* form = new QFormLayout(settings);
  form->setLabelAlignment(Qt::AlignRight);
  session_ = new QLineEdit(QString::fromStdString(options.session), settings);
  session_->setPlaceholderText("비우면 session_날짜_시간");
  form->addRow("세션 이름", session_);
  forward_distance_ = new QDoubleSpinBox(settings);
  forward_distance_->setRange(0.05, 10.0);
  forward_distance_->setDecimals(2);
  forward_distance_->setSingleStep(0.1);
  forward_distance_->setSuffix(" m");
  forward_distance_->setValue(options.forward_distance);
  form->addRow("전진 거리", forward_distance_);
  forward_count_ = new QSpinBox(settings);
  forward_count_->setRange(1, 2000);
  forward_count_->setValue(options.forward_count);
  form->addRow("전진 사진", forward_count_);
  arm_count_ = new QSpinBox(settings);
  arm_count_->setRange(1, 2000);
  arm_count_->setValue(options.arm_count);
  form->addRow("팔 올리기 사진", arm_count_);
  yaw_deg_ = new QDoubleSpinBox(settings);
  yaw_deg_->setRange(5.0, 80.0);
  yaw_deg_->setDecimals(1);
  yaw_deg_->setSingleStep(5.0);
  yaw_deg_->setSuffix(" °");
  yaw_deg_->setValue(options.yaw_deg);
  form->addRow("좌/우 회전", yaw_deg_);
  yaw_count_ = new QSpinBox(settings);
  yaw_count_->setRange(1, 1000);
  yaw_count_->setValue(options.yaw_count);
  form->addRow("회전 사진", yaw_count_);
  speed_ = new QDoubleSpinBox(settings);
  speed_->setRange(0.01, 0.2);
  speed_->setDecimals(3);
  speed_->setSingleStep(0.01);
  speed_->setSuffix(" m/s");
  speed_->setValue(options.base_speed);
  form->addRow("전진 속도", speed_);
  pi_required_ = new QCheckBox("Pi 카메라 필수", settings);
  pi_required_->setChecked(options.pi_required);
  form->addRow("", pi_required_);
  right_layout->addWidget(settings);

  log_ = new QPlainTextEdit(right);
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(1000);
  log_->setMinimumHeight(140);
  QFont mono("Menlo");
  mono.setStyleHint(QFont::Monospace);
  mono.setPointSize(10);
  log_->setFont(mono);
  log_->setStyleSheet("background:#080b10;color:#a9b8cc;");
  right_layout->addWidget(log_, 1);

  splitter->addWidget(left);
  splitter->addWidget(right);
  splitter->setStretchFactor(0, 3);
  splitter->setStretchFactor(1, 1);
  left->setMinimumWidth(760);
  right->setMinimumWidth(360);

  setCentralWidget(central);
}

void MainWindow::start_auto() {
  apply_options();
  log_->appendPlainText("[ui] 전체 자동 시작");
  maker_.start_full();
}

void MainWindow::apply_options() {
  Options options = maker_.options();
  options.output_dir = output_->text().toStdString();
  options.session = session_->text().toStdString();
  options.forward_distance = forward_distance_->value();
  options.forward_count = std::max(1, forward_count_->value());
  options.arm_count = std::max(1, arm_count_->value());
  options.yaw_deg = yaw_deg_->value();
  options.yaw_count = std::max(1, yaw_count_->value());
  options.base_speed = speed_->value();
  options.pi_required = pi_required_->isChecked();
  log_->appendPlainText(QString("[ui] 저장 %1 · 세션 %2 · 사진 %3/%4/%5")
                           .arg(QString::fromStdString(options.output_dir),
                                options.session.empty() ? QStringLiteral("(자동)") : QString::fromStdString(options.session))
                           .arg(options.forward_count)
                           .arg(options.arm_count)
                           .arg(options.yaw_count));
  maker_.set_options(options);
}

void MainWindow::set_running_ui(bool running) {
  start_->setEnabled(!running);
  full_->setEnabled(!running);
  stop_->setEnabled(running);
  const std::array<QWidget*, 9> settings{output_, session_, forward_distance_, forward_count_, arm_count_,
                                         yaw_deg_,       yaw_count_, speed_,          pi_required_};
  for (QWidget* widget : settings) {
    if (widget != nullptr) {
      widget->setEnabled(!running);
    }
  }
  const bool step_enabled = !running || maker_.ready_for_step();
  for (auto* button : step_buttons_) {
    if (button != nullptr) {
      button->setEnabled(step_enabled);
    }
  }
}

void MainWindow::refresh() {
  const bool running = maker_.running();
  if (start_->isEnabled() == running) {
    set_running_ui(running);
  }
  const bool step_enabled = maker_.ready_for_step() || !running;
  for (auto* button : step_buttons_) {
    if (button != nullptr) {
      button->setEnabled(step_enabled);
    }
  }
  full_->setEnabled(!running);
  camera_label_->setText("카메라: " + maker_.camera_summary());
  robot_label_->setText("로봇: " + maker_.robot_summary());
  const QString session = maker_.session_dir();
  session_label_->setText(session.isEmpty() ? QStringLiteral("세션: —") : "세션: " + session);
  set_preview(color_view_, maker_.color_preview());
  set_preview(depth_view_, maker_.depth_preview());
  set_preview(pi_view_, maker_.pi_preview());
}

}  // namespace srf_recycling_ws::datamaker
