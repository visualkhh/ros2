#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <vector>

#include "opencr_srf/opencr_device.hpp"
#include "srf/msgs.hpp"
#include "srf/simulator/robot.hpp"
#include "srf/simulator/world.hpp"

namespace srf_recycling_ws::sim {

class UrdfRobotVisualizer;
class ArmCollision;

// srf_recycling_ws 실기 모델: TurtleBot3 Waffle Pi 차동 구동 + OpenMANIPULATOR-X 4DOF/gripper.
// generic 시뮬레이터 로봇(TurtleBot)을 상속하지 않고 SimulatorRobot을 직접 구현한다.
class WafflePiArm final : public srf::simulator::SimulatorRobot {
 public:
  // srdf_path까지 주면 팔 충돌(자기 몸·카메라 마운트·바닥)을 검사해 닿는 관절은 멈춘다 (실기 서보처럼).
  explicit WafflePiArm(bool noisy = false, std::optional<std::uint32_t> seed = std::nullopt,
                       std::string urdf_path = {}, std::string srdf_path = {});
  ~WafflePiArm() override;

  [[nodiscard]] std::string kind() const override { return "waffle_pi_arm"; }

  void set_command(const srf::msgs::Twist& command);
  [[nodiscard]] srf::msgs::Twist command() const;
  void tick(double time, double dt) override;
  void sync(const srf::simulator::Physics& physics) override;
  [[nodiscard]] srf::simulator::RobotState state() const override;

  [[nodiscard]] std::map<std::string, double> joint_positions() const;
  [[nodiscard]] double left_position() const;
  [[nodiscard]] double right_position() const;
  [[nodiscard]] double left_velocity() const;
  [[nodiscard]] double right_velocity() const;
  [[nodiscard]] srf::msgs::Pose2D scan_pose() const;

  void set_scan_callback(std::function<void(const srf::msgs::LaserScan&)> callback);
  void set_imu_callback(std::function<void(const srf::msgs::Imu&)> callback);
  // 시뮬레이터 카메라가 월드 레이캐스트를 같은 시뮬레이션 스레드에서 하도록
  // pose가 갱신된 뒤 호출한다.
  void set_camera_callback(std::function<void(double)> callback);

  // 수동 조작(패널)과 MoveIt/컨트롤러 명령의 우선순위를 전환한다.
  void set_manual_arm(bool manual);
  [[nodiscard]] bool manual_arm() const;
  void set_arm_target(const std::array<double, 5>& target);            // 수동
  void set_controller_arm_target(const std::array<double, 5>& target); // SimulatorOpenCr write_arm
  [[nodiscard]] opencr_srf::ArmStatus arm_status() const;
  // 그리퍼가 물체를 쥐고 있나 (진실값: 시범 조교·채점용).
  [[nodiscard]] bool holding() const { return held_ != nullptr; }
  // 그리퍼 끝(end_effector, 손가락 사이)의 월드 위치 x, y, z — 호출 버튼 누르기 판정용
  [[nodiscard]] std::array<double, 3> tcp_world() const;
  // 쥔 물체·상판 물체를 놓는다 (월드 물체를 지우기 전에 — randomize).
  void release_all();
  // 마지막 tick에서 팔을 막은 충돌 ("link5↔camera_link, ..."), 안 막혔으면 빈 문자열.
  [[nodiscard]] std::string arm_blocked_by() const;
  [[nodiscard]] std::string noise_summary() const;

  static constexpr std::array<double, 5> kHome{0.5, -1.75, 1.35, 0.8, 0.0};
  static constexpr std::array<double, 5> kStow{0.0, -1.75, 1.3440, 0.9023, 0.0};

  static constexpr double kWheelRadius = 0.033;
  // 모터 (실물 값): 바퀴 XM430-W210, 팔 XM430-W350, 그리퍼 손가락 힘 한도
  static constexpr double kWheelStallTorque = 3.0;  // N·m
  static constexpr double kArmStallTorque = 4.1;    // N·m
  static constexpr double kArmKp = 30.0, kArmKv = 1.0;  // 위치 제어 (N·m/rad, N·m·s/rad)
  // 팔 관절 프로파일 (firmware/opencr/turtlebot_opencr/arm_config.h ARM_PROFILE_VELOCITY 60 · ARM_PROFILE_ACCELERATION 20):
  //   모터가 목표까지 사다리꼴 속도로 간다 — 60 × 0.229 rpm, 20 × 214.577 rev/min²
  static constexpr double kArmProfileVelocity = 60 * 0.229 * 2.0 * 3.14159265358979323846 / 60.0;        // ≈ 1.439 rad/s
  static constexpr double kArmProfileAccel = 20 * 214.577 * 2.0 * 3.14159265358979323846 / 3600.0;      // ≈ 7.490 rad/s²
  static constexpr double kGripForce = 10.0;        // N — 손가락마다 (닫다가 물체에 닿으면 이 힘으로 누르고 멈춘다)
  static constexpr double kGripKp = 1500.0, kGripKv = 5.0;
  static constexpr double kMaxJawOpening = 0.070;  // 그리퍼 손가락 최대 벌어짐 (m)
  static constexpr double kMinJawOpening = 0.020;  // 다 닫혔을 때 (관절 0) — OpenMANIPULATOR-X 그리퍼 20~75 mm, 관절 0.019 에서 최대
  static constexpr double kWheelSeparation = 0.288;
  // 바닥 퍽과의 물리 충돌은 실제 차체 상자(URDF base 0.266 x 0.266)의 내접원만 쓴다.
  // 0.22는 팔을 편 Nav2 footprint라 시뮬 물리에서 쓰면 퍽이 허공에서 밀린다.
  static constexpr double kBodyRadius = 0.133;
  static constexpr double kBodyHeight = 0.141;
  static constexpr double kLidarMountX = -0.024;
  static constexpr double kLidarMountHeight = 0.122;
  static constexpr int kScanBeams = 360;
  static constexpr double kScanPeriod = 0.1;
  static constexpr double kScanRangeMin = 0.12;
  static constexpr double kScanRangeMax = 3.5;
  static constexpr double kImuPeriod = 0.01;
  static constexpr double kCameraPeriod = 1.0 / 30.0;  // 30Hz (실기 D435: color 640x360@30 · depth 640x360@30, 2026-12-10)

 private:
  struct Noise {
    double sigma = 0.0;
    double bias = 0.0;
    double scale = 0.0;

    [[nodiscard]] double apply(double value, std::mt19937& rng) const {
      if (sigma == 0.0 && bias == 0.0 && scale == 0.0) {
        return value;
      }
      std::normal_distribution<double> normal(0.0, 1.0);
      return value * (1.0 + scale) + bias + normal(rng) * sigma;
    }

    [[nodiscard]] double variance() const { return sigma * sigma + bias * bias; }
  };

  void attach_physics(srf::simulator::Physics& physics);  // URDF → MuJoCo 몸 + 모터 (처음 tick 에서 한 번)
  void sample_scan(double time);
  void sample_imu(double time, double imu_dt);
  static void step_towards(std::array<double, 5>& position,
                           const std::array<double, 5>& target, double dt);
  // position → next 로 옮기되 새로 닿는 자세는 건너뛴다 (arm_mutex_ 잡은 채로).
  void move_arm(std::array<double, 5>& position, const std::array<double, 5>& next);

  mutable std::mutex command_mutex_;
  mutable std::mutex state_mutex_;
  srf::msgs::Twist command_;
  bool noisy_ = false;
  std::mt19937 rng_;
  Noise left_slip_{0.012, 0.0, -0.015};
  Noise right_slip_{0.012, 0.0, 0.018};

  double left_position_ = 0.0;
  double right_position_ = 0.0;
  double left_velocity_ = 0.0;
  double right_velocity_ = 0.0;
  double imu_accum_ = 0.0;
  double scan_accum_ = 0.0;
  double camera_accum_ = 0.0;
  double last_linear_velocity_ = 0.0;
  double last_angular_velocity_ = 0.0;
  double last_imu_linear_velocity_ = 0.0;

  std::function<void(const srf::msgs::LaserScan&)> scan_callback_;
  std::function<void(const srf::msgs::Imu&)> imu_callback_;
  std::function<void(double)> camera_callback_;
  std::vector<float> truth_scan_ranges_;
  srf::msgs::Pose2D truth_scan_pose_;

  std::unique_ptr<UrdfRobotVisualizer> visualizer_;
  std::unique_ptr<ArmCollision> collision_;
  std::string blocked_by_;
  std::array<double, 5> arm_velocity_{};        // 마지막 tick 관절 속도 (rad/s, 그리퍼 m/s)
  mutable std::mutex arm_mutex_;
  bool manual_ = true;
  std::array<double, 5> manual_position_{};
  std::array<double, 5> manual_target_{};
  std::array<double, 5> controller_position_{};
  std::array<double, 5> controller_target_{};

  std::array<double, 5> measured_{};  // 물리에서 잰 관절 (명령 아님)
  std::array<double, 4> profile_q_{}, profile_v_{};  // joint1~4 프로파일 목표 (모터에 주는 값) · 그 속도 — tick 에서만
  bool profiled_ = false;  // 처음 물리 tick 에 잰 관절로 시작했나
  std::array<double, 5> effort_{};    // 모터가 낸 힘 (N·m, 그리퍼 N)
  srf::simulator::WorldObject* held_ = nullptr;  // 두 손가락이 다 닿은 물체 (물리 접촉)
  std::atomic<bool> gripping_{false};            // held_ != nullptr — 다른 스레드 (status) 가 읽는다
  std::string urdf_path_;
  bool attached_ = false;
  mjSpec* robot_spec_ = nullptr;  // URDF 에서 읽은 spec (월드 spec 에 붙인 원본)
};

}  // namespace srf_recycling_ws::sim
