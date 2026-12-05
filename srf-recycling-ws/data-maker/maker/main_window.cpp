#include "main_window.hpp"

#include <QCheckBox>
#include <QDoubleSpinBox>
#include <QFileDialog>
#include <QFont>
#include <QFormLayout>
#include <QFrame>
#include <QApplication>
#include <QKeyEvent>
#include <QMessageBox>
#include <QAbstractSpinBox>
#include <QMouseEvent>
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
#include <QScrollArea>
#include <QSlider>
#include <QSplitter>
#include <QTimer>
#include <QVBoxLayout>

#include <algorithm>
#include <cmath>

namespace srf_recycling_ws::datamaker {

namespace {

QLabel* make_view(const QString& caption, QWidget* parent, QBoxLayout* layout,
                  QLabel** title_out = nullptr) {
  auto* column = new QVBoxLayout();
  column->setContentsMargins(0, 0, 0, 0);
  column->setSpacing(4);
  auto* title = new QLabel(caption, parent);
  title->setStyleSheet("color:#9fb0c8;font-size:11px;");
  if (title_out != nullptr) *title_out = title;
  column->addWidget(title);
  auto* image = new QLabel(parent);
  image->setMinimumSize(320, 180);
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

// 한글 자판이어도 같은 물리 키를 W/A/S/D 로 본다.
// 1) 키 코드 (리눅스 xcb = evdev+8: W25 A38 S39 D40, macOS 가상키: W13 A0 S1 D2)
// 2) 라틴 글자  3) 한글 자모 (ㅈ=w ㅁ=a ㄴ=s ㅇ=d)
int jog_key_of(const QKeyEvent* event) {
#if defined(Q_OS_MACOS)
  switch (event->nativeVirtualKey()) {
    case 13: return Qt::Key_W;
    case 0: return Qt::Key_A;
    case 1: return Qt::Key_S;
    case 2: return Qt::Key_D;
    case 12: return Qt::Key_Q;
    case 6: return Qt::Key_Z;
    case 35: return Qt::Key_P;
    default: break;
  }
#elif defined(Q_OS_LINUX)
  switch (event->nativeScanCode()) {
    case 25: return Qt::Key_W;
    case 38: return Qt::Key_A;
    case 39: return Qt::Key_S;
    case 40: return Qt::Key_D;
    case 24: return Qt::Key_Q;
    case 52: return Qt::Key_Z;
    case 33: return Qt::Key_P;
    default: break;
  }
#endif
  const QString text = event->text().toLower();
  const QChar ch = text.isEmpty() ? QChar() : text.at(0);
  if (event->key() == Qt::Key_W || ch == u'w' || ch == QChar(0x3148)) return Qt::Key_W;
  if (event->key() == Qt::Key_A || ch == u'a' || ch == QChar(0x3141)) return Qt::Key_A;
  if (event->key() == Qt::Key_S || ch == u's' || ch == QChar(0x3134)) return Qt::Key_S;
  if (event->key() == Qt::Key_D || ch == u'd' || ch == QChar(0x3147)) return Qt::Key_D;
  if (event->key() == Qt::Key_Q || ch == u'q' || ch == QChar(0x3142)) return Qt::Key_Q;  // ㅂ
  if (event->key() == Qt::Key_Z || ch == u'z' || ch == QChar(0x314B)) return Qt::Key_Z;  // ㅋ
  if (event->key() == Qt::Key_P || ch == u'p' || ch == QChar(0x3154)) return Qt::Key_P;  // ㅔ
  return 0;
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
  connect(&maker_, &DataMaker::paused_changed, this, [this](bool paused) {
    pause_->setText(paused ? QStringLiteral("▶ 계속 (P)") : QStringLiteral("⏸ 일시정지"));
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
  qApp->installEventFilter(this);  // W/A/S/D 단축키
  setFocus();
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
  output_->setReadOnly(true);  // 클릭하면 폴더 대화상자 (찾아보기·경로 입력)
  output_->setCursor(Qt::PointingHandCursor);
  output_->installEventFilter(this);
  folder_row->addWidget(output_, 1);
  auto* browse = new QPushButton("찾아보기", central);
  folder_row->addWidget(browse);
  start_ = new QPushButton("● 시작", central);
  start_->setStyleSheet("background:#1f6b43;border:1px solid #2f9d63;padding:6px 18px;font-weight:bold;");
  full_ = new QPushButton("전체 자동", central);
  stop_ = new QPushButton("■ 중지", central);
  stop_->setStyleSheet("background:#6b2020;border:1px solid #9d2f2f;padding:6px 18px;font-weight:bold;");
  stop_->setEnabled(false);
  pause_ = new QPushButton("⏸ 일시정지", central);
  pause_->setFocusPolicy(Qt::NoFocus);
  pause_->setEnabled(false);
  connect(pause_, &QPushButton::clicked, this, [this] { toggle_pause(); });
  folder_row->addWidget(start_);
  folder_row->addWidget(full_);
  folder_row->addWidget(pause_);
  folder_row->addWidget(stop_);
  root->addLayout(folder_row);
  connect(browse, &QPushButton::clicked, this, [this] { choose_output(); });
  connect(start_, &QPushButton::clicked, this, [this] {
    apply_options();
    maker_.start_manual();
  });
  connect(full_, &QPushButton::clicked, this, [this] {
    apply_options();
    maker_.start_full();
  });
  connect(stop_, &QPushButton::clicked, this, [this] { maker_.stop(); });

  // 위: 미리보기 | 설정, 아래: 창 전체 폭 로그 (한 줄 로그를 가로로 길게 본다). 경계는 끌어서 높이 조절.
  auto* vertical = new QSplitter(Qt::Vertical, central);
  root->addWidget(vertical, 1);
  auto* splitter = new QSplitter(Qt::Horizontal, vertical);
  vertical->addWidget(splitter);

  auto* left = new QWidget(splitter);
  auto* preview_root = new QVBoxLayout(left);
  preview_root->setContentsMargins(0, 0, 0, 0);
  preview_root->setSpacing(6);
  auto* preview_grid = new QGridLayout();
  preview_grid->setHorizontalSpacing(10);
  preview_grid->setVerticalSpacing(8);
  auto* top_row = new QHBoxLayout();
  color_view_ = make_view("RealSense D435 · color", left, top_row, &color_title_);
  depth_view_ = make_view("RealSense D435 · depth (0.2m 파랑 → 3.0m 빨강)", left, top_row, &depth_title_);
  preview_grid->addLayout(top_row, 0, 0);
  auto* bottom_row = new QHBoxLayout();
  pi_view_ = make_view("Raspberry Pi camera · color", left, bottom_row, &pi_title_);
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

  auto* right = new QWidget();  // 아래에서 스크롤 영역에 넣는다 (패널이 길어서)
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

  auto* step_group = new QGroupBox("수동 스텝 (번호 = 자동 순서)", right);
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
  step_buttons_.assign(static_cast<std::size_t>(maker_.phase_count()), nullptr);
  for (int phase = 0; phase < maker_.phase_count(); ++phase) {
    // 번호 순서 = 자동 순서. 좌/우 짝은 한 줄에 둔다.
    add_step(phase, maker_.phase_title(phase), phase / 2, phase % 2);
  }
  right_layout->addWidget(step_group);

  auto* jog_group = new QGroupBox("수동 주행 (W/S 전후 · A/D 회전 · Q 빠르게 · Z 느리게 · P 일시정지/계속 · Space 정지)", right);
  auto* jog_grid = new QGridLayout(jog_group);
  const auto add_jog = [this, jog_group, jog_grid](const QString& label, int key, int row, int column) {
    auto* button = new QPushButton(label, jog_group);
    button->setMinimumHeight(28);
    button->setFocusPolicy(Qt::NoFocus);  // 키 입력이 창으로 가게
    connect(button, &QPushButton::pressed, this, [this, key] { jog_keys_.insert(key); send_jog(); });
    connect(button, &QPushButton::released, this, [this, key] { jog_keys_.remove(key); send_jog(); });
    jog_grid->addWidget(button, row, column);
  };
  add_jog("▲ 전진", Qt::Key_W, 0, 1);
  add_jog("◀ 좌회전", Qt::Key_A, 1, 0);
  add_jog("▼ 후진", Qt::Key_S, 1, 1);
  add_jog("▶ 우회전", Qt::Key_D, 1, 2);
  jog_speed_ = new QDoubleSpinBox(jog_group);
  jog_speed_->setRange(0.01, 0.2);
  jog_speed_->setDecimals(2);
  jog_speed_->setSingleStep(0.01);
  jog_speed_->setSuffix(" m/s");
  jog_speed_->setValue(0.08);
  jog_turn_ = new QDoubleSpinBox(jog_group);
  jog_turn_->setRange(5.0, 60.0);
  jog_turn_->setDecimals(0);
  jog_turn_->setSuffix(" °/s");
  jog_turn_->setSingleStep(1.0);
  jog_turn_->setValue(30.0);
  jog_grid->addWidget(jog_speed_, 2, 0, 1, 1);
  jog_grid->addWidget(jog_turn_, 2, 1, 1, 2);
  right_layout->addWidget(jog_group);
  auto* pose_group = new QGroupBox("팔 자세 (°) — 수정하면 poses.json 에 저장 · 이동은 시작 후", right);
  auto* pose_grid = new QGridLayout(pose_group);
  pose_grid->setHorizontalSpacing(4);
  const char* joint_names[4] = {"j1", "j2", "j3", "j4"};
  for (int column = 0; column < 4; ++column) {
    auto* title = new QLabel(joint_names[column], pose_group);
    title->setAlignment(Qt::AlignCenter);
    title->setStyleSheet("color:#9fb0c8;font-size:11px;");
    pose_grid->addWidget(title, 0, 1 + column);
  }
  for (int pose = 0; pose < DataMaker::kPoseCount; ++pose) {
    const auto p = static_cast<std::size_t>(pose);
    auto* name = new QLabel(DataMaker::pose_name(pose), pose_group);
    name->setStyleSheet("font-weight:bold;");
    pose_grid->addWidget(name, 1 + pose * 2, 0);
    const auto joints = maker_.pose_joints(pose);
    for (int column = 0; column < 4; ++column) {
      auto* spin = new QDoubleSpinBox(pose_group);
      spin->setRange(-180.0, 180.0);
      spin->setDecimals(1);
      spin->setSingleStep(1.0);
      spin->setValue(joints[static_cast<std::size_t>(column)] * 180.0 / M_PI);
      spin->setMinimumWidth(62);
      pose_spin_[p][static_cast<std::size_t>(column)] = spin;
      pose_grid->addWidget(spin, 1 + pose * 2, 1 + column);
      connect(spin, &QDoubleSpinBox::valueChanged, this, [this, pose] {
        std::array<double, 4> rad{};
        for (std::size_t j = 0; j < 4; ++j) {
          rad[j] = pose_spin_[static_cast<std::size_t>(pose)][j]->value() * M_PI / 180.0;
        }
        maker_.set_pose(pose, rad);
      });
    }
    auto* go = new QPushButton("이동", pose_group);
    go->setFocusPolicy(Qt::NoFocus);
    go->setEnabled(false);
    pose_go_[p] = go;
    connect(go, &QPushButton::clicked, this, [this, pose] { maker_.go_pose(pose); });
    auto* grab = new QPushButton("현재 자세 저장", pose_group);
    grab->setFocusPolicy(Qt::NoFocus);
    connect(grab, &QPushButton::clicked, this, [this, pose] {
      const ArmPose now = maker_.arm_pose();
      for (std::size_t j = 0; j < 4; ++j) {
        pose_spin_[static_cast<std::size_t>(pose)][j]->setValue(now.joints[j] * 180.0 / M_PI);
      }
      log_->appendPlainText(QString("[ui] %1 자세를 현재 관절값으로 저장했다").arg(DataMaker::pose_name(pose)));
    });
    auto* buttons = new QHBoxLayout();
    buttons->addWidget(go);
    buttons->addWidget(grab);
    pose_grid->addLayout(buttons, 2 + pose * 2, 1, 1, 4);
  }
  right_layout->addWidget(pose_group);

  auto* arm_group = new QGroupBox("수동 팔 (시작 후 · 1~5 로 관절 선택, ↑/↓ 이동)", right);
  auto* arm_grid = new QGridLayout(arm_group);
  const auto confirm_reset = [this](const QString& label, const std::string& target) {
    const auto answer = QMessageBox::question(
        this, "관절 리셋",
        QString("%1 서보를 reboot 한다 (LED 깜박임 = Hardware Error 해제). 그동안 토크가 꺼져 팔이 처질 수 있으니 손으로 받쳐 주세요.\n계속할까요?")
            .arg(label));
    if (answer == QMessageBox::Yes) {
      maker_.reset_joint(target);
    }
  };
  const char* reset_targets[5] = {"joint1", "joint2", "joint3", "joint4", "gripper"};
  const char* arm_names[5] = {"j1 좌우", "j2 어깨", "j3 팔꿈치", "j4 손목", "그리퍼"};
  for (int joint = 0; joint < 5; ++joint) {
    arm_name_[static_cast<std::size_t>(joint)] = new QLabel(QString("%1 %2").arg(joint + 1).arg(arm_names[joint]), arm_group);
    arm_angle_[static_cast<std::size_t>(joint)] = new QLabel("—", arm_group);
    arm_angle_[static_cast<std::size_t>(joint)]->setMinimumWidth(56);
    arm_angle_[static_cast<std::size_t>(joint)]->setAlignment(Qt::AlignRight | Qt::AlignVCenter);
    auto* minus = new QPushButton("−", arm_group);
    auto* plus = new QPushButton("+", arm_group);
    for (auto* button : {minus, plus}) {
      button->setFocusPolicy(Qt::NoFocus);
      button->setMaximumWidth(44);
    }
    connect(minus, &QPushButton::pressed, this, [this, joint] { select_joint(joint); arm_hold_[static_cast<std::size_t>(joint)] = -1; send_jog(); });
    connect(minus, &QPushButton::released, this, [this, joint] { arm_hold_[static_cast<std::size_t>(joint)] = 0; send_jog(); });
    connect(plus, &QPushButton::pressed, this, [this, joint] { select_joint(joint); arm_hold_[static_cast<std::size_t>(joint)] = 1; send_jog(); });
    connect(plus, &QPushButton::released, this, [this, joint] { arm_hold_[static_cast<std::size_t>(joint)] = 0; send_jog(); });
    arm_grid->addWidget(arm_name_[static_cast<std::size_t>(joint)], joint, 0);
    arm_grid->addWidget(arm_angle_[static_cast<std::size_t>(joint)], joint, 1);
    arm_grid->addWidget(minus, joint, 2);
    arm_grid->addWidget(plus, joint, 3);
    auto* reset = new QPushButton("리셋", arm_group);
    reset->setFocusPolicy(Qt::NoFocus);
    reset->setMaximumWidth(52);
    reset->setToolTip("이 서보를 reboot 해서 Hardware Error(LED 깜박임)를 푼다");
    connect(reset, &QPushButton::clicked, this, [confirm_reset, joint, reset_targets, arm_names] {
      confirm_reset(QString::fromUtf8(arm_names[joint]), reset_targets[joint]);
    });
    arm_grid->addWidget(reset, joint, 4);
  }
  arm_speed_ = new QDoubleSpinBox(arm_group);
  arm_speed_->setRange(2.0, 60.0);
  arm_speed_->setDecimals(0);
  arm_speed_->setSuffix(" °/s");
  arm_speed_->setSingleStep(1.0);
  arm_speed_->setValue(20.0);
  // 팔 속도는 슬라이더(스크롤)로 조절한다. 숫자 칸과 같이 움직이고 Q/Z 키도 같은 값을 바꾼다.
  auto* arm_slider = new QSlider(Qt::Horizontal, arm_group);
  arm_slider->setRange(2, 60);
  arm_slider->setFocusPolicy(Qt::NoFocus);
  arm_slider->setValue(static_cast<int>(arm_speed_->value()));
  connect(arm_slider, &QSlider::valueChanged, this, [this](int value) { arm_speed_->setValue(value); });
  connect(arm_speed_, &QDoubleSpinBox::valueChanged, this, [arm_slider](double value) {
    arm_slider->setValue(static_cast<int>(value + 0.5));
  });
  arm_speed_->setMaximumWidth(78);
  arm_grid->addWidget(new QLabel("팔 속도", arm_group), 5, 0);
  arm_grid->addWidget(arm_slider, 5, 1, 1, 3);
  arm_grid->addWidget(arm_speed_, 5, 4);
  auto* reset_all = new QPushButton("전체 리셋", arm_group);
  reset_all->setFocusPolicy(Qt::NoFocus);
  connect(reset_all, &QPushButton::clicked, this, [confirm_reset] { confirm_reset(QStringLiteral("모든 관절"), "all"); });
  arm_grid->addWidget(reset_all, 6, 0, 1, 5);
  right_layout->addWidget(arm_group);
  select_joint(0);


  // twist_mux timeout 때문에 눌린 동안 계속 보낸다. 앱이 죽으면 로봇이 스스로 선다.
  jog_timer_ = new QTimer(this);
  jog_timer_->setInterval(100);
  connect(jog_timer_, &QTimer::timeout, this, [this] { send_jog(); });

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

  log_ = new QPlainTextEdit(vertical);
  log_->setReadOnly(true);
  log_->setMaximumBlockCount(1000);
  log_->setMinimumHeight(140);
  QFont mono("Menlo");
  mono.setStyleHint(QFont::Monospace);
  mono.setPointSize(10);
  log_->setFont(mono);
  log_->setStyleSheet("background:#080b10;color:#a9b8cc;");
  vertical->addWidget(log_);
  vertical->setStretchFactor(0, 4);
  vertical->setStretchFactor(1, 1);

  splitter->addWidget(left);
  auto* scroll = new QScrollArea(splitter);
  scroll->setWidget(right);
  scroll->setWidgetResizable(true);
  scroll->setFrameShape(QFrame::NoFrame);
  scroll->setHorizontalScrollBarPolicy(Qt::ScrollBarAlwaysOff);
  splitter->addWidget(scroll);
  splitter->setStretchFactor(0, 3);
  splitter->setStretchFactor(1, 1);
  left->setMinimumWidth(760);
  scroll->setMinimumWidth(420);

  setCentralWidget(central);

  // 입력칸은 클릭했을 때만 포커스를 받는다 (시작하자마자 거기로 타이핑되지 않게).
  // 빈 곳을 클릭하거나 Enter/Esc 면 창 본체로 돌아와 W/A/S/D 단축키가 다시 먹는다.
  for (auto* edit : findChildren<QLineEdit*>()) {
    edit->setFocusPolicy(Qt::ClickFocus);
    connect(edit, &QLineEdit::editingFinished, this, [this] { setFocus(); });
  }
  for (auto* spin : findChildren<QAbstractSpinBox*>()) {
    spin->setFocusPolicy(Qt::ClickFocus);
  }
  log_->setFocusPolicy(Qt::ClickFocus);
  central->setFocusPolicy(Qt::ClickFocus);
  setFocusPolicy(Qt::StrongFocus);
  setFocus();
}

void MainWindow::choose_output() {
  if (!output_->isEnabled()) {
    return;
  }
  const QString folder = QFileDialog::getExistingDirectory(this, "저장 폴더 (찾아보기 · Ctrl+L 로 경로 입력)", output_->text());
  if (!folder.isEmpty()) {
    output_->setText(folder);
  }
}

void MainWindow::toggle_pause() {
  if (maker_.paused()) {
    maker_.resume();
  } else {
    maker_.pause();
  }
}

void MainWindow::select_joint(int joint) {
  arm_selected_ = joint;
  for (std::size_t index = 0; index < arm_name_.size(); ++index) {
    if (arm_name_[index] != nullptr) {
      arm_name_[index]->setStyleSheet(static_cast<int>(index) == joint ? "color:#7fd1a0;font-weight:bold;" : "");
    }
  }
}

void MainWindow::send_jog() {
  double linear = 0.0;
  double angular = 0.0;
  if (jog_keys_.contains(Qt::Key_W)) linear += jog_speed_->value();
  if (jog_keys_.contains(Qt::Key_S)) linear -= jog_speed_->value();
  if (jog_keys_.contains(Qt::Key_A)) angular += jog_turn_->value() * M_PI / 180.0;
  if (jog_keys_.contains(Qt::Key_D)) angular -= jog_turn_->value() * M_PI / 180.0;
  maker_.jog(linear, angular);  // 스텝이 도는 중에도 자동 명령에 더해져 같이 돈다 (P 로 따로 일시정지 가능)
  bool arm_active = false;
  for (int joint = 0; joint < 5; ++joint) {
    const int direction = arm_hold_[static_cast<std::size_t>(joint)];
    if (direction == 0) continue;
    arm_active = true;
    // 그리퍼는 m (0.1초에 2 mm), 관절은 °/s × 0.1 s
    const double step = joint == 4 ? 0.002 : arm_speed_->value() * M_PI / 180.0 * 0.1;
    if (!maker_.jog_arm(joint, direction * step) && !jog_timer_->isActive()) {
      log_->appendPlainText(QStringLiteral("[ui] 팔 수동 조작은 '시작'을 눌러 수동 세션이 준비된 뒤에만 된다"));
    }
  }
  if (jog_keys_.isEmpty() && !arm_active) {
    jog_timer_->stop();
  } else if (!jog_timer_->isActive()) {
    jog_timer_->start();
  }
}

// 앱 전체 키 필터: 어느 위젯에 포커스가 있어도 단축키로 동작한다 (글자를 직접 치는 입력칸은 제외).
bool MainWindow::eventFilter(QObject* watched, QEvent* event) {
  if (watched == output_ && event->type() == QEvent::MouseButtonRelease) {
    choose_output();
    return true;
  }
  if (event->type() != QEvent::KeyPress && event->type() != QEvent::KeyRelease) {
    return QMainWindow::eventFilter(watched, event);
  }
  if (!isActiveWindow()) {
    return false;
  }
  const QWidget* focus = QApplication::focusWidget();
  const auto* line = qobject_cast<const QLineEdit*>(focus);
  if ((line != nullptr && !line->isReadOnly()) || qobject_cast<const QPlainTextEdit*>(focus) != nullptr) {
    return false;
  }
  const auto* key_event = static_cast<QKeyEvent*>(event);
  const int speed_key = jog_key_of(key_event);
  if (speed_key == Qt::Key_Q || speed_key == Qt::Key_Z) {
    // Q 빠르게 / Z 느리게: 주행 직진·회전·팔 속도를 한꺼번에 ×1.25 / ÷1.25 (누르고 있으면 계속)
    if (event->type() == QEvent::KeyPress) {
      const double factor = speed_key == Qt::Key_Q ? 1.25 : 0.8;
      for (auto* spin : {jog_speed_, jog_turn_, arm_speed_}) {
        const double before = spin->value();
        spin->setValue(before * factor);
        if (spin->value() == before) spin->setValue(before + (factor > 1 ? 1 : -1) * spin->singleStep());  // 반올림으로 안 변할 때
      }
    }
    return true;
  }
  if (speed_key == Qt::Key_P) {
    if (event->type() == QEvent::KeyPress && !key_event->isAutoRepeat()) {
      toggle_pause();
    }
    return true;
  }
  if (key_event->isAutoRepeat()) {
    return speed_key != 0;  // 반복 이벤트는 삼키기만 한다
  }
  const bool press = event->type() == QEvent::KeyPress;
  // 팔: 숫자 1~5 로 관절을 고르고 ↑/↓ 로 움직인다 (한/영 무관). 스핀박스에 포커스가 있으면 건드리지 않는다.
  if (qobject_cast<const QAbstractSpinBox*>(focus) == nullptr) {
    const int key = key_event->key();
    if (press && key >= Qt::Key_1 && key <= Qt::Key_5) {
      select_joint(key - Qt::Key_1);
      return true;
    }
    if (key == Qt::Key_Up || key == Qt::Key_Down) {
      arm_hold_[static_cast<std::size_t>(arm_selected_)] = press ? (key == Qt::Key_Up ? 1 : -1) : 0;
      send_jog();
      return true;
    }
  }
  if (const int key = jog_key_of(key_event); key != 0) {
    if (press) jog_keys_.insert(key); else jog_keys_.remove(key);
    send_jog();
    return true;
  }
  if (press && key_event->key() == Qt::Key_Space) {
    jog_keys_.clear();
    arm_hold_.fill(0);
    send_jog();
    return true;
  }
  return false;
}

// 창이 포커스를 잃으면 release 를 못 받으니 정지한다.
void MainWindow::focusOutEvent(QFocusEvent* event) {
  jog_keys_.clear();
  arm_hold_.fill(0);
  send_jog();
  QMainWindow::focusOutEvent(event);
}

void MainWindow::changeEvent(QEvent* event) {
  if (event->type() == QEvent::ActivationChange && !isActiveWindow()) {
    jog_keys_.clear();
    arm_hold_.fill(0);
    send_jog();
  }
  QMainWindow::changeEvent(event);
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
  pause_->setEnabled(running && (!maker_.ready_for_step() || maker_.paused()));
  for (auto* go : pose_go_) {
    go->setEnabled(maker_.can_go_pose());
  }
  {
    const ArmPose pose = maker_.arm_pose();
    for (std::size_t joint = 0; joint < 4; ++joint) {
      arm_angle_[joint]->setText(QString("%1°").arg(pose.joints[joint] * 180.0 / M_PI, 0, 'f', 1));
    }
    arm_angle_[4]->setText(QString("%1 mm").arg(pose.gripper * 1000.0, 0, 'f', 1));
  }
  camera_label_->setText("카메라: " + maker_.camera_summary());
  robot_label_->setText("로봇: " + maker_.robot_summary() + " · odom " + maker_.stream_info(3));
  const QString session = maker_.session_dir();
  session_label_->setText(session.isEmpty() ? QStringLiteral("세션: —") : "세션: " + session);
  set_preview(color_view_, maker_.color_preview());
  set_preview(depth_view_, maker_.depth_preview());
  set_preview(pi_view_, maker_.pi_preview());
  if (color_title_ != nullptr) {
    color_title_->setText(QString("RealSense D435 · color %1 · %2").arg(maker_.color_resolution(), maker_.stream_info(0)));
  }
  if (depth_title_ != nullptr) {
    depth_title_->setText(QString("RealSense D435 · depth %1 · %2 (0.2m 파랑 → 3.0m 빨강)")
                              .arg(maker_.depth_resolution(), maker_.stream_info(1)));
  }
  if (pi_title_ != nullptr) {
    pi_title_->setText(QString("Raspberry Pi camera · color %1 · %2").arg(maker_.pi_resolution(), maker_.stream_info(2)));
  }
}

}  // namespace srf_recycling_ws::datamaker
