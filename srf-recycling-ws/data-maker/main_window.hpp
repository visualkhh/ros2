#pragma once

// data-maker 창: 미리보기 3개(D435 color · depth · Pi) + 스텝 설정 + 진행/로그.

#include <QMainWindow>

#include <array>

#include "data_maker.hpp"

class QCheckBox;
class QDoubleSpinBox;
class QLabel;
class QLineEdit;
class QPlainTextEdit;
class QProgressBar;
class QPushButton;
class QSpinBox;
class QTimer;

namespace srf_recycling_ws::datamaker {

class MainWindow final : public QMainWindow {
  Q_OBJECT

 public:
  MainWindow(DataMaker& maker, const Options& options, QWidget* parent = nullptr);

  // CLI --auto-start: 10 스텝 전체 자동 (시험용)
  void start_auto();

 private:
  void build_ui(const Options& options);
  void apply_options();
  void set_running_ui(bool running);
  void refresh();

  DataMaker& maker_;
  QLineEdit* output_ = nullptr;
  QLineEdit* session_ = nullptr;
  QDoubleSpinBox* forward_distance_ = nullptr;
  QSpinBox* forward_count_ = nullptr;
  QSpinBox* arm_count_ = nullptr;
  QDoubleSpinBox* yaw_deg_ = nullptr;
  QSpinBox* yaw_count_ = nullptr;
  QDoubleSpinBox* speed_ = nullptr;
  QCheckBox* pi_required_ = nullptr;
  QPushButton* start_ = nullptr;
  QPushButton* full_ = nullptr;
  QPushButton* stop_ = nullptr;
  std::array<QPushButton*, 14> step_buttons_{};
  QLabel* session_label_ = nullptr;
  QLabel* camera_label_ = nullptr;
  QLabel* robot_label_ = nullptr;
  QLabel* phase_label_ = nullptr;
  QProgressBar* progress_ = nullptr;
  QLabel* color_view_ = nullptr;
  QLabel* depth_view_ = nullptr;
  QLabel* pi_view_ = nullptr;
  QPlainTextEdit* log_ = nullptr;
  QTimer* refresh_timer_ = nullptr;
};

}  // namespace srf_recycling_ws::datamaker
