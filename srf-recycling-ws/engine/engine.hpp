#pragma once

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include "srf/context.hpp"

namespace srf::control {
class ControlManager;
class ControllerManager;
}
namespace srf::sensor {
class SensorManager;
}
namespace srf::nodes {
class Cartographer;
class Ekf;
class ResourceMonitor;  // 장비 CPU·RAM·GPU → diagnostics
class FrontierExplorer;
class MapCatalog;
class MapMarker;
class MapSaver;
class MapServer;
class RobotStatePublisher;
class TwistMux;
class JointStateMux;
class ArmServo;
class VelocitySmoother;
class CollisionMonitor;
}
namespace srf::moveit {
class MoveGroup;
class MoveItPlanner;
class MoveItExecutor;
}
namespace srf::nodes::nav2 {
class BehaviorServer;
class BtNavigator;
class ControllerServer;
class Costmap2DROS;
class PlannerServer;
}

namespace opencr_srf {
class OpenCrDevice;
class OpenCrControl;
class OpenCrImu;
}  // namespace opencr_srf
namespace lds03_srf {
class LdsDevice;
class Lds03Sensor;
}  // namespace lds03_srf
namespace realsense_srf {
class RealSenseCamera;
class RealSenseSensor;
}  // namespace realsense_srf

namespace srf_recycling_ws {

class RobotStatus;
class MissionManager;
class DepthProcessor;
class ObjectDetector;
class VlaPilot;
class NavCellPlanner;

struct EngineOptions {
  std::string urdf_path;
  std::string maps_dir;
  // 영속 (다시 켜도 이어진다)
  std::string schedule_dir;    // <dir>/schedule.yaml (작업 목록) + <dir>/<이름>.log (회차 기록). 빈 문자열 = 저장 안 함
  std::string map_state_file;  // 마지막 지도·위치 (maps/map.json). 빈 문자열 = 저장 안 함
  std::string aim_offset = "offset/real_vla_gripper_offset.json";  // artifacts/configs/ 의 그리퍼 조준 offset (시뮬레이터는 sim_)
  std::string detect_ignore_realsense = "detector/real_realsense_ignore.json";  // artifacts/configs/ 의 카메라별 검출 거르기 (클래스별 넓이 · 버림, 시뮬레이터는 sim_)
  std::string gripper_mask = "detector/real_realsense_gripper_ignore_mask.json";  // artifacts/configs/ 의 손목 RealSense 그리퍼 무시 영역 (시뮬레이터는 따로 잰 것)
  std::string map_restore = "map_and_pose";  // 켤 때: map_and_pose (실기) | map (시뮬레이터: 위치는 출발 마커) | off
  std::string startup_map;     // 켤 때 이 지도를 강제 (--map). 빈 문자열 = 마지막 지도
  std::string default_map;     // 마지막 지도가 없을 때
  bool slam = false;
  bool enable_moveit = true;
  bool enable_map = true;
  bool enable_nav2 = true;   // Nav2/costmap/planner/controller/explorer
  bool enable_collision_monitor = true;  // 텔레옵/주행 cmd_vel 충돌 감시
  bool enable_arm = true;
  bool enable_status = true;
  bool enable_resource_monitor = true;  // 이 장비의 CPU·RAM·GPU 등을 diagnostics 로 (노드 resource_monitor)
  double resource_period = 1.0;
  bool enable_robot_state_publisher = true;
  bool enable_camera = true;
  // 검출기 서버 (tools/detect_server.py: 물체·회수통 bbox + AprilTag) — 미션 (2v) 이 쓴다
  std::string detect_url = "http://127.0.0.1:8768/detect";
  double detect_timeout = 5.0;
  // 시뮬레이터가 실기 검출에 맞추려고 쓴다 (실기는 0 — ObjectDetector::Options 의 같은 이름 참고)
  double detect_min_latency = 0.0;
  double detect_item_drop_rate = 0.0;
  double detect_item_flip_rate = 0.0;
  double wheel_radius = 0.033;
  double wheel_separation = 0.287;

  std::string scan_topic = "scan";
  std::string scan_frame = "base_scan";
  double scan_period = 0.1;
  std::string imu_topic = "imu";
  std::string imu_frame = "imu_link";
  double imu_period = 0.02;
  std::string camera_color_topic = "camera/color/image_raw";
  std::string camera_depth_topic = "camera/depth/image_rect_raw";
  std::string camera_color_frame = "camera_color_optical_frame";
  std::string camera_depth_frame = "camera_depth_optical_frame";
  // 픽셀 → 3D. 실기 D435 기본, 시뮬레이터는 렌더 화각을 넣는다.
  double camera_color_hfov_deg = 70.36;  // 실기 D435 공장 보정값 (detector::CameraModel 과 같다)
  double camera_depth_hfov_deg = 89.90;
  double camera_depth_vfov_deg = 58.63;
  double camera_period = 1.0 / 60.0;        // 새 프레임 확인 주기 — 스트림 (기본 30 fps) 보다 빨라야 프레임을 안 놓친다. 발행은 새 프레임마다
  double camera_depth_period = 1.0 / 30.0;  // depth 30Hz (640x360)
  double control_read_period = 0.02;
  double control_write_period = 0.02;
  double control_period = 0.01;
};

// 실기/시뮬레이터 공통 엔진.
// 외부에서 Hardware(OpenCR/LDS/RealSense)를 주입하면
// Control/Sensor/nav2/MoveIt/로봇 상태를 조립한다.
class Engine {
 public:
  Engine(srf::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice* lidar,
         EngineOptions options, realsense_srf::RealSenseCamera* camera = nullptr);
  ~Engine();

  Engine(const Engine&) = delete;
  Engine& operator=(const Engine&) = delete;

  bool start();
  void stop();
  void log_status();

  // OpenCR/LDS/RealSense가 모두 연결됐는지. 선택 하드웨어(NULL/비활성)는 통과한다.
  [[nodiscard]] bool is_connected() const;
  // 링크만 연결/해제한다. 센서/컨트롤 루프는 계속 돈다 (수동 펌웨어 업로드 등).
  void connect_hardware();
  void disconnect_hardware();

  [[nodiscard]] opencr_srf::OpenCrDevice& opencr() { return opencr_; }
  [[nodiscard]] lds03_srf::LdsDevice* lidar() { return lidar_; }

  // 시뮬레이터 속도 governor용: 센서/제어가 주기를 놓친 횟수와 SLAM 스캔 지연(시뮬레이션 초).
  [[nodiscard]] std::uint64_t sensor_missed() const;
  [[nodiscard]] std::uint64_t control_missed() const;
  [[nodiscard]] double slam_lag() const;

 private:

  srf::Context& context_;
  opencr_srf::OpenCrDevice& opencr_;
  lds03_srf::LdsDevice* lidar_;
  realsense_srf::RealSenseCamera* camera_;
  EngineOptions options_;
  std::string urdf_;

  std::unique_ptr<opencr_srf::OpenCrControl> control_;
  std::unique_ptr<opencr_srf::OpenCrImu> imu_;
  std::unique_ptr<lds03_srf::Lds03Sensor> lds_sensor_;
  std::unique_ptr<realsense_srf::RealSenseSensor> camera_sensor_;
  std::unique_ptr<RobotStatus> status_;
  std::unique_ptr<DepthProcessor> depth_processor_;  // 손목 RealSense 깊이 가공 (camera/depth/image_rect_raw/process)
  std::unique_ptr<ObjectDetector> object_detector_;  // 카메라 영상 → 검출기 서버 → object_detector/seen
  std::unique_ptr<NavCellPlanner> nav_cell_planner_;  // 셀·게이트 → 웨이포인트 → navigate_through_poses
  std::unique_ptr<VlaPilot> vla_pilot_;  // VLA 집기 (action vla_pick — 정책 pick.vla.enabled 일 때 미션이 부른다)
  std::unique_ptr<MissionManager> mission_manager_;  // 분리수거 미션 (viz 분리수거 탭 명령)
  std::unique_ptr<srf::nodes::ResourceMonitor> resource_monitor_;
  std::unique_ptr<srf::sensor::SensorManager> sensors_;
  std::unique_ptr<srf::control::ControlManager> controls_;
  std::unique_ptr<srf::control::ControllerManager> controller_manager_;
  std::unique_ptr<srf::nodes::Ekf> ekf_;
  std::unique_ptr<srf::moveit::MoveItPlanner> moveit_planner_;
  std::unique_ptr<srf::moveit::MoveItExecutor> moveit_executor_;
  std::unique_ptr<srf::moveit::MoveGroup> move_group_;

  std::unique_ptr<srf::nodes::Cartographer> cartographer_;
  std::unique_ptr<srf::nodes::MapServer> map_server_;
  std::unique_ptr<srf::nodes::MapSaver> map_saver_;
  std::unique_ptr<srf::nodes::MapMarker> map_marker_;
  std::unique_ptr<srf::nodes::MapCatalog> map_catalog_;
  std::unique_ptr<srf::nodes::RobotStatePublisher> robot_state_;

  std::unique_ptr<srf::nodes::nav2::Costmap2DROS> global_costmap_;
  std::unique_ptr<srf::nodes::nav2::Costmap2DROS> local_costmap_;
  std::unique_ptr<srf::nodes::nav2::PlannerServer> planner_;
  std::unique_ptr<srf::nodes::nav2::ControllerServer> controller_;
  std::unique_ptr<srf::nodes::nav2::BehaviorServer> behavior_;
  std::unique_ptr<srf::nodes::nav2::BtNavigator> bt_navigator_;
  std::unique_ptr<srf::nodes::FrontierExplorer> explorer_;
  std::unique_ptr<srf::nodes::TwistMux> mux_;
  std::unique_ptr<srf::nodes::JointStateMux> joint_mux_;  // 팔 관절 명령: MoveIt (JTC 토픽) · 손 조작 → arm_joint_command
  std::unique_ptr<srf::nodes::ArmServo> arm_servo_;  // 바뀌는 목표를 부드럽게 따라간다 → joint_state_mux (40)
  std::unique_ptr<srf::nodes::VelocitySmoother> smoother_;
  std::unique_ptr<srf::nodes::CollisionMonitor> collision_;

  bool started_ = false;
  std::chrono::steady_clock::time_point last_status_{};
};

}  // namespace srf_recycling_ws
