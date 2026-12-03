#pragma once

// 데이터 수집기 본체: 로봇(실기/시뮬레이터)에 SRF로 붙어서
//   D435 color + depth, Pi camera color 를 저장하면서 정해진 스텝으로 로봇을 움직인다.
//
// 스텝 (기본값):
//   1. stow 자세에서 joint4 만 들어 카메라를 정면 아래로 하고 0 → 1.5 m 전진, 50장
//   2. 로봇 몸통(바퀴) 좌 60° 회전, 50장  (Pi 카메라 파노라마)
//   3. 로봇 몸통 우 60° 회전, 50장
//   4. stow 자세에서 joint1 좌 60°, 50장
//   5. stow 자세에서 joint1 우 60°, 50장
//   6. joint2·joint3 을 들어 올리며 100장
//   7. 올린 자세에서 좌 60°, 50장
//   8. 올린 자세에서 우 60°, 50장
//   9. joint2~4 로 물건을 보는 자세에서 좌 60°, 50장
//  10. 물건 보는 자세에서 우 60°, 50장
//  11. 더 아래(가까운 바닥) 물체를 보는 자세에서 좌 60°, 50장
//  12. 낮은 물체 보는 자세에서 우 60°, 50장
//  13. joint2·joint3 을 앞으로 내밀어 앞쪽 아래 물체를 보는 자세에서 좌 60°, 50장
//  14. 앞쪽 아래 물체 보는 자세에서 우 60°, 50장
//
// 저장은 이 앱이 도는 컴퓨터의 파일로 한다 (로봇에 SSH로 들어가 실행하면 로봇 쪽에 저장된다).
// 영상은 로봇 토픽에서 받는다: camera/color/image_raw, camera/depth/image_rect_raw, pi_camera/image_raw.

#include <QImage>
#include <QObject>
#include <QString>

#include <array>
#include <chrono>
#include <cstdint>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/msgs.hpp"

class QTimer;

namespace srf {
class Context;
class Node;
}  // namespace srf

namespace srf_recycling_ws::datamaker {

struct Options {
  std::string robot = "127.0.0.1:9000";  // HOST[:PORT]. 비우면 로컬(같은 프로세스)만
  std::string output_dir = "artifacts/data-maker";
  std::string session;  // 비우면 session_YYYYmmdd_HHMMSS

  std::string color_topic = "camera/color/image_raw";
  std::string depth_topic = "camera/depth/image_rect_raw";
  std::string pi_topic = "pi_camera/image_raw";
  std::string odom_topic = "odom";
  std::string joints_topic = "joint_states";
  std::string cmd_topic = "cmd_vel_teleop";
  std::string arm_topic = "arm_joint_command";

  int forward_count = 50;
  double forward_distance = 1.5;  // m
  int arm_count = 100;
  int yaw_count = 50;
  double yaw_deg = 60.0;
  double base_speed = 0.05;       // m/s
  double settle_sec = 0.2;        // 한 장 찍기 전 정지 대기
  bool pi_required = true;
  bool auto_start = false;
  bool exit_when_done = false;
};

// 관절 4개(+그리퍼) 명령. stow/올리기/물건 보기 자세.
struct ArmPose {
  std::array<double, 4> joints{};
  double gripper = 0.0;
};

class DataMaker final : public QObject {
  Q_OBJECT

 public:
  DataMaker(srf::Context& context, Options options, QObject* parent = nullptr);
  ~DataMaker() override;

  DataMaker(const DataMaker&) = delete;
  DataMaker& operator=(const DataMaker&) = delete;

  void set_options(const Options& options);
  [[nodiscard]] const Options& options() const { return options_; }

  // 세션을 열고 로봇을 stow 로 접은 뒤, 수동 스텝 버튼을 기다린다.
  void start_manual();
  // 세션을 열고 10 스텝을 연속 실행한다 (CLI/시험).
  void start_full();
  // 수동 스텝 하나만 실행한다. 세션이 없으면 먼저 세션을 연다.
  void run_phase(int index);
  void stop();

  [[nodiscard]] bool running() const { return running_; }
  [[nodiscard]] bool ready_for_step() const { return ready_; }
  [[nodiscard]] QString session_dir() const;
  [[nodiscard]] QString camera_summary() const;
  [[nodiscard]] QString robot_summary() const;

  [[nodiscard]] std::optional<QImage> color_preview() const;
  [[nodiscard]] std::optional<QImage> depth_preview() const;
  [[nodiscard]] std::optional<QImage> pi_preview() const;

 signals:
  void log_message(const QString& text);
  void phase_status(const QString& phase, int step, int total, int overall, int overall_total);
  void ready_changed(bool ready);
  void finished(bool ok, const QString& message);

 private:
  using Clock = std::chrono::steady_clock;

  enum class State {
    Idle,
    Connecting,  // 로봇 연결·카메라·서비스 준비
    Smooth,      // 큰 관절 이동 (stow, 좌우 복귀, 물건 보기 자세)
    MoveBase,
    SettleBase,
    RotateBase,   // 로봇 몸통 회전
    SettleRotate,
    WaitJoints,   // 스텝 목표 관절 도달 대기
    Ready,       // 수동 세션: 다음 스텝 버튼을 기다린다
    Done,
  };

  enum class AfterSmooth { StartPhase, Ready, Finish };

  struct Phase {
    std::string dir;    // 저장 폴더 이름 (01_forward …)
    QString title;      // 화면 표시
    int count = 0;
  };

  void tick();
  void start_session(bool manual);
  void connect_robot();
  void switch_controller(bool manual);
  void set_torque(bool on);

  void begin_session();
  void close_session(bool ok, const QString& message);
  void start_phase(int index);
  void phase_done();
  void next_step();
  void begin_smooth(const ArmPose& target, AfterSmooth after);
  void begin_prepose_phase(int index, const ArmPose& pose);
  void command_arm(const ArmPose& pose);
  void command_twist(double linear, double angular);
  void command_base(double linear);
  void command_stop();

  [[nodiscard]] bool frames_ready(QString& error) const;
  [[nodiscard]] bool capture(QString& error);
  [[nodiscard]] bool joints_near(const std::array<double, 4>& target, double tolerance) const;
  [[nodiscard]] ArmPose current_pose() const;
  [[nodiscard]] double path_distance() const;
  [[nodiscard]] double base_yaw() const;
  [[nodiscard]] bool odom_fresh(double max_age) const;

  void fail(const QString& message);
  void emit_log(const QString& message);

  [[nodiscard]] static std::array<double, 4> interpolate(const std::array<double, 4>& from,
                                                          const std::array<double, 4>& to, double ratio);
  [[nodiscard]] static QString now_text();

  srf::Context& context_;
  Options options_;
  std::unique_ptr<srf::Node> node_;
  QTimer* timer_ = nullptr;

  mutable std::mutex mutex_;
  srf::msgs::Image color_;
  srf::msgs::Image depth_;
  srf::msgs::Image pi_;
  Clock::time_point color_at_{};
  Clock::time_point depth_at_{};
  Clock::time_point pi_at_{};
  bool have_color_ = false;
  bool have_depth_ = false;
  bool have_pi_ = false;
  srf::msgs::Odometry odom_;
  Clock::time_point odom_at_{};
  bool have_odom_ = false;
  std::map<std::string, double> joints_;
  Clock::time_point joints_at_{};
  bool have_joints_ = false;
  double path_ = 0.0;
  double yaw_ = 0.0;
  double last_odom_x_ = 0.0;
  double last_odom_y_ = 0.0;
  double last_odom_yaw_ = 0.0;
  bool have_last_odom_ = false;
  double odom_linear_ = 0.0;

  bool running_ = false;
  bool manual_session_ = false;
  bool ready_ = false;
  bool single_phase_ = false;
  int manual_phase_ = -1;
  int pending_phase_ = -1;
  State state_ = State::Idle;
  Clock::time_point state_since_{};
  Clock::time_point connect_since_{};
  int connect_attempts_ = 0;

  std::vector<Phase> phases_;
  int phase_ = 0;
  int step_ = 0;
  int overall_done_ = 0;
  int overall_total_ = 0;
  int captured_ = 0;

  ArmPose stow_;
  ArmPose drive_;
  ArmPose arm_up_;
  ArmPose look_;
  ArmPose low_;
  ArmPose front_;
  double gripper_ = 0.0;
  std::array<double, 4> command_joints_{};
  ArmPose active_pose_;  // 현재 스텝에서 목표로 삼는 팔 자세 (yaw 제외)
  ArmPose smooth_target_;
  AfterSmooth after_smooth_ = AfterSmooth::StartPhase;
  int next_phase_ = 0;
  std::array<double, 4> step_target_{};
  Clock::time_point last_arm_command_{};

  double base_target_ = 0.0;
  double settle_path_ = 0.0;
  double stall_path_ = 0.0;
  Clock::time_point stall_since_{};

  double base_target_yaw_ = 0.0;
  double settle_yaw_ = 0.0;
  double stall_yaw_ = 0.0;
  bool base_capture_ = true;

  std::string session_path_;
  std::ofstream frames_;
  std::ofstream result_;
};

}  // namespace srf_recycling_ws::datamaker
