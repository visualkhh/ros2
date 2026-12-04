#pragma once

// data-maker 창: 미리보기 3개(D435 color · depth · Pi) + 스텝 설정 + 진행/로그.

#include <QMainWindow>
#include <QSet>

#include <array>
#include <vector>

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
class QKeyEvent;
class QFocusEvent;
class QEvent;

namespace srf_recycling_ws::datamaker {

class MainWindow final : public QMainWindow {
  Q_OBJECT

 public:
  MainWindow(DataMaker& maker, const Options& options, QWidget* parent = nullptr);

  // CLI --auto-start: 10 스텝 전체 자동 (시험용)
  void start_auto();

 protected:
  bool eventFilter(QObject* watched, QEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;
  void changeEvent(QEvent* event) override;

 private:
  void send_jog();
  void choose_output();
  void select_joint(int joint);
  void toggle_pause();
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
  std::vector<QPushButton*> step_buttons_;
  QLabel* session_label_ = nullptr;
  QLabel* camera_label_ = nullptr;
  QLabel* robot_label_ = nullptr;
  QLabel* phase_label_ = nullptr;
  QProgressBar* progress_ = nullptr;
  QLabel* color_title_ = nullptr;
  QLabel* depth_title_ = nullptr;
  QLabel* pi_title_ = nullptr;
  QLabel* color_view_ = nullptr;
  QLabel* depth_view_ = nullptr;
  QLabel* pi_view_ = nullptr;
  QPlainTextEdit* log_ = nullptr;
  QTimer* refresh_timer_ = nullptr;
  QPushButton* pause_ = nullptr;
  QDoubleSpinBox* jog_speed_ = nullptr;
  QDoubleSpinBox* jog_turn_ = nullptr;
  QTimer* jog_timer_ = nullptr;
  std::array<int, 5> arm_hold_{};          // 관절별 누르는 방향 (-1/0/1), 4 = 그리퍼
  int arm_selected_ = 0;                   // 1~5 키로 고른 관절, ↑/↓ 로 움직인다
  std::array<QLabel*, 5> arm_angle_{};
  std::array<QLabel*, 5> arm_name_{};
  std::array<std::array<QDoubleSpinBox*, 4>, DataMaker::kPoseCount> pose_spin_{};
  std::array<QPushButton*, DataMaker::kPoseCount> pose_go_{};
  QDoubleSpinBox* arm_speed_ = nullptr;
  QSet<int> jog_keys_;  // 눌린 W/A/S/D 키 (버튼은 같은 키로 흉내낸다)
};

}  // namespace srf_recycling_ws::datamaker
