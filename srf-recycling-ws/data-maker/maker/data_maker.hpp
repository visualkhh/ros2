#pragma once

// 데이터 수집기 본체: 로봇(실기/시뮬레이터)에 SRF로 붙어서
//   D435 color + depth, Pi camera color 를 저장하면서 정해진 스텝으로 로봇을 움직인다.
//
// 스텝 (기본값):
// 자동 순서: 1(전진 1.5 m) → 4~14(팔만 움직임, Pi 사진은 저장 안 함) → 15(추가 전진 0.5 m) → 2·3(몸통 좌/우 회전).
//   1. stow 자세에서 joint4 만 들어 카메라를 정면 아래로 하고 0 → 1.5 m 전진, 50장
//   2. 로봇 몸통(바퀴) 좌 60° 회전, 50장  (Pi 카메라 파노라마)
//   3. 로봇 몸통 우 60° 회전, 50장
//   4. stow 자세에서 joint1 좌 60°, 50장
//   5. stow 자세에서 joint1 우 60°, 50장
//   6. joint2·joint3 을 들어 올리며 10장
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

  int forward_count = 5;
  double forward_distance = 1.5;  // m, 1단계 전진
  double approach_distance = 0.5;  // m, 팔 스텝이 끝난 뒤 몸통 좌/우 회전 전에 더 가는 거리
  int arm_count = 5;
  int yaw_count = 5;
  double yaw_deg = 30.0;
  double base_speed = 0.12;       // m/s
  double settle_sec = 0.6;        // 한 장 찍기 전 정지 대기 (흔들림 방지)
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
  // 수동 주행 (스텝이 돌고 있지 않을 때만, 수동 세션 준비 대기는 허용). 0,0 이면 정지.
  // twist_mux 의 timeout 때문에 움직이는 동안 ~10 Hz 로 계속 불러야 한다.
  void jog(double linear, double angular);
  // 자동/스텝 진행 중 일시정지: 상태 기계를 멈추고 jog 로 방향을 잡은 뒤 resume 하면 이어서 한다.
  // 그 사이 움직인 만큼 전진·회전 목표를 옮겨서, 남은 거리/각도는 그대로다 (팔은 건드리지 않는다).
  void pause();
  void resume();
  [[nodiscard]] bool paused() const { return paused_; }
  // 수동 팔 조작: joint(0~3 = j1~j4, 4 = 그리퍼)를 delta(rad, 그리퍼는 m)만큼 옮긴다. 눌린 동안 ~10 Hz 로 부른다.
  // 수동 세션이 준비 대기(Ready)일 때만 된다 (그때 arm_command_controller 가 켜져 있다). 안 되면 false.
  bool jog_arm(int joint, double delta);
  [[nodiscard]] ArmPose arm_pose() const { return current_pose(); }

  // 이름 붙은 팔 자세 5개 (각도는 度). 기본값은 코드에, 수정한 값은 <저장 폴더>/poses.json 에 저장된다.
  //   stow=접은 자세(종료) · front=주행/정면(전체 자동 중 기본) · middle=조금 위에서 내려다봄 · low=더 내려다봄 · top=높이 든 자세
  //   footer=바로 앞 바닥을 내려다봄 (그립핑 직전 자세)
  //   front-lookdown · low-lookdown · middle-lookdown · top-lookdown = 각 자세에서 j4 만 숙여 아래를 바라봄
  static constexpr int kPoseCount = 14;
  [[nodiscard]] static const char* pose_name(int index);
  [[nodiscard]] std::array<double, 4> pose_joints(int index) const;  // rad
  void set_pose(int index, const std::array<double, 4>& joints);     // rad. 저장까지 한다 (자동/스텝 중이면 무시)
  // 수동 세션이 준비 대기(Ready)일 때 그 자세로 천천히 이동한다. 안 되면 false. 못 도달해도 세션을 끝내지 않는다.
  bool go_pose(int index);
  // 서보 Hardware Error(LED 깜박임) 해제: 엔진의 arm/reset 서비스(OpenCR 펌웨어 AR)로 DYNAMIXEL 을 reboot 한다.
  // target = "joint1".."joint4" | "gripper" | "all". 자동/스텝 중이면 무시 (일시정지·대기·정지 상태에서만).
  bool reset_joint(const std::string& target);

  [[nodiscard]] int phase_count() const { return static_cast<int>(phases_.size()); }
  [[nodiscard]] QString phase_title(int index) const { return phases_[static_cast<std::size_t>(index)].title; }

  [[nodiscard]] bool running() const { return running_; }
  [[nodiscard]] bool ready_for_step() const { return ready_; }
  // 자세 이동은 대기 중이거나 직전 자세 이동이 아직 진행 중일 때도 받는다 (새 명령이 이전 궤적을 현재 위치에서 끊고 다시 시작).
  [[nodiscard]] bool can_go_pose() const {
    return running_ && (state_ == State::Ready || (state_ == State::Smooth && after_smooth_ == AfterSmooth::Ready));
  }
  [[nodiscard]] QString session_dir() const;
  [[nodiscard]] QString camera_summary() const;
  [[nodiscard]] QString robot_summary() const;

  [[nodiscard]] std::optional<QImage> color_preview() const;
  [[nodiscard]] std::optional<QImage> depth_preview() const;
  [[nodiscard]] std::optional<QImage> pi_preview() const;
  [[nodiscard]] QString color_resolution() const;
  [[nodiscard]] QString depth_resolution() const;
  [[nodiscard]] QString pi_resolution() const;
  // 0=D435 color, 1=depth, 2=Pi, 3=odom: "2.0 fps · 마지막 15:59:36 (0.4 s 전)" — 멈췄는지 알 수 있게 한다
  [[nodiscard]] QString stream_info(int stream) const;

 signals:
  void log_message(const QString& text);
  void phase_status(const QString& phase, int step, int total, int overall, int overall_total);
  void ready_changed(bool ready);
  void paused_changed(bool paused);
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

  enum class Kind { Forward, BaseTurn, ArmSweep };
  struct Phase {
    std::string dir;    // 저장 폴더 이름 (01_forward …)
    QString title;      // 화면 표시
    int count = 0;
    Kind kind = Kind::ArmSweep;
    int pose = 0;          // ArmSweep: 이름 붙은 팔 자세 번호 (pose_name)
    int sign = 1;          // ArmSweep·BaseTurn: +1 좌, -1 우
    double distance = 0.0; // Forward: 이 스텝에서 가는 거리 (m)
    bool capture = true;   // false 면 사진 없이 움직이기만 한다
  };
  void build_phases();
  [[nodiscard]] bool forward_phase(int phase) const { return phases_[static_cast<std::size_t>(phase)].kind == Kind::Forward; }
  [[nodiscard]] bool turn_phase(int phase) const { return phases_[static_cast<std::size_t>(phase)].kind == Kind::BaseTurn; }
  // 몸통이 움직이는 스텝(전진·몸통 회전)만 Pi 카메라를 저장한다. 팔만 움직일 때는 Pi 화면이 똑같다.
  [[nodiscard]] bool pi_phase(int phase) const { return !phases_.empty() && phases_[static_cast<std::size_t>(phase)].kind != Kind::ArmSweep; }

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
  void command_twist(double linear, double angular);  // 자동 명령 + 수동 jog 를 더해서 보낸다
  void publish_twist(double linear, double angular);
  void command_base(double linear);
  void command_stop();

  [[nodiscard]] bool frames_ready(QString& error) const;
  enum class CaptureResult { Ok, Waiting, Failed };
  [[nodiscard]] bool capture(QString& error);
  CaptureResult capture_or_wait(QString& error);
  void update_arm_bias(const std::array<double, 4>& target);
  [[nodiscard]] bool joints_near(const std::array<double, 4>& target, double tolerance) const;
  [[nodiscard]] bool joints_near(const std::array<double, 4>& target,
                                 const std::array<double, 4>& tolerance) const;
  [[nodiscard]] ArmPose current_pose() const;
  [[nodiscard]] double path_distance() const;
  [[nodiscard]] double base_yaw() const;
  [[nodiscard]] bool odom_fresh(double max_age) const;

  void load_poses(std::array<bool, kPoseCount>& from_file);
  void make_lookdown_defaults(const std::array<bool, kPoseCount>& from_file);
  void save_poses();
  ArmPose& named_pose(int index);
  [[nodiscard]] const ArmPose& named_pose(int index) const;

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
  struct StreamStat {
    unsigned long count = 0;
    unsigned long window_count = 0;
    Clock::time_point window_at{};
    double fps = 0.0;
    std::chrono::system_clock::time_point wall{};
  };
  mutable std::array<StreamStat, 4> stream_stat_{};  // D435 color, depth, Pi, odom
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
  std::map<std::string, double> joint_effort_;    // 팔 관절 전류(effort)
  std::map<std::string, double> joint_velocity_;
  Clock::time_point joints_at_{};
  bool have_joints_ = false;
  double path_ = 0.0;
  double yaw_ = 0.0;
  double last_odom_x_ = 0.0;
  double last_odom_y_ = 0.0;
  double last_odom_yaw_ = 0.0;
  bool have_last_odom_ = false;
  double odom_linear_ = 0.0;

  // 수동 주행은 스텝과 동시에 돈다: 자동 명령에 더하고, 움직인 만큼 목표를 옮겨 남은 거리·각도를 지킨다.
  double jog_linear_ = 0.0;
  double jog_angular_ = 0.0;
  Clock::time_point jog_at_{};
  double manual_path_ = 0.0;  // 이 스텝 그룹에서 수동으로 더한 전진 거리 (phase 0)
  double manual_yaw_ = 0.0;   // 수동으로 돌린 각도 (phase 1·2)
  bool paused_ = false;
  double pause_path_ = 0.0;
  double pause_yaw_ = 0.0;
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

  std::string poses_path_;
  bool smooth_soft_ = false;  // 자세 이동 시간 초과를 실패로 보지 않는다 (go_pose)
  ArmPose footer_;
  std::array<ArmPose, 8> lookdown_;  // 6~9 *-lookdown, 10~13 *-forward-lookdown (front, low, middle, top 순서)
  ArmPose stow_;
  ArmPose drive_;
  ArmPose arm_up_;
  ArmPose look_;
  ArmPose low_;
  ArmPose front_;
  double gripper_ = 0.0;
  std::array<double, 4> command_joints_{};
  // D435 를 손목에 달아서 joint3 이 중력으로 처진다. 목표와 실제의 차이를
  // 적분해 명령에 더하면 실제 자세가 목표에 도달한다.
  std::array<double, 4> arm_bias_{};
  double bias_gain_ = 0.6;  // 오차 부호가 뒤집힐 때마다 절반으로 줄인다 (불감대 왕복 감쇠)
  double bias_last_error_ = 0.0;
  double bias_last_actual_ = std::nan("");
  Clock::time_point bias_still_since_{};
  ArmPose active_pose_;  // 현재 스텝에서 목표로 삼는 팔 자세 (yaw 제외)
  ArmPose smooth_target_;
  ArmPose arm_jog_pose_;
  Clock::time_point arm_jog_at_{};
  AfterSmooth after_smooth_ = AfterSmooth::StartPhase;
  int next_phase_ = 0;
  std::array<double, 4> step_target_{};
  Clock::time_point last_arm_command_{};

  double base_target_ = 0.0;
  double settle_path_ = 0.0;
  double stall_path_ = 0.0;
  Clock::time_point stall_since_{};
  Clock::time_point capture_wait_since_{};
  bool capture_waiting_ = false;
  Clock::time_point settle_begin_{};
  Clock::time_point arrived_since_{};
  bool arrived_ = false;

  double base_target_yaw_ = 0.0;
  double settle_yaw_ = 0.0;
  double stall_yaw_ = 0.0;
  bool base_capture_ = true;

  std::string session_path_;
  std::ofstream frames_;
  std::ofstream result_;
};

}  // namespace srf_recycling_ws::datamaker
