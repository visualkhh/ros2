#include "engine.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf/control/control_manager.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/nodes/cartographer.hpp"
#include "srf/nodes/collision_monitor.hpp"
#include "srf/nodes/ekf.hpp"
#include "srf/nodes/map/map_catalog.hpp"
#include "srf/nodes/map/map_saver.hpp"
#include "srf/nodes/explore/frontier_explorer.hpp"
#include "srf/nodes/scheduler/scheduler.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/nodes/map/map_server.hpp"
#include "srf/nodes/moveit/move_group.hpp"
#include "srf/nodes/moveit/moveit_executor.hpp"
#include "srf/nodes/moveit/moveit_planner.hpp"
#include "srf/nodes/nav2/behavior_server.hpp"
#include "srf/nodes/nav2/bt_navigator.hpp"
#include "srf/nodes/nav2/controller_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/nodes/nav2/planner_server.hpp"
#include "srf/nodes/robot_state_publisher.hpp"
#include "srf/nodes/twist_mux.hpp"
#include "srf/nodes/velocity_smoother.hpp"
#include "srf/msgs.hpp"
#include "srf/qos.hpp"
#include "srf/sensor/sensor_manager.hpp"
#include "srf/urdf.hpp"

#include "controls/opencr/opencr_control.hpp"
#include "hardwares/lds03/lds_device.hpp"
#include "hardwares/opencr/opencr_device.hpp"
#include "nodes/recycler/recycler.hpp"
#include "nodes/scan_object_filter/scan_object_filter.hpp"
#include "nodes/robot_status/robot_status.hpp"
#include "srf/nodes/resource_monitor.hpp"
#include "sensors/lds03/lds03_sensor.hpp"
#include "sensors/opencr/opencr_imu.hpp"
#include "sensors/realsense/realsense_sensor.hpp"

#include "hardwares/realsense/realsense_camera.hpp"
#include "hardwares/picamera/pi_camera.hpp"
#include "sensors/picamera/pi_camera_sensor.hpp"

#ifdef SRF_RECYCLING_WS_ENABLE_RL_NAV
#include "nodes/rl_nav/rl_nav_controller.hpp"
#endif

namespace srf_recycling_ws {

namespace {

std::string read_text(const std::string& path) {
  std::ifstream stream(path);
  if (!stream) {
    return {};
  }
  std::ostringstream buffer;
  buffer << stream.rdbuf();
  return buffer.str();
}

std::vector<bool> ekf_config(std::initializer_list<int> enabled) {
  std::vector<bool> config(15, false);
  for (const int index : enabled) {
    if (index >= 0 && index < 15) {
      config[static_cast<std::size_t>(index)] = true;
    }
  }
  return config;
}

}  // namespace

Engine::Engine(srf::Context& context, OpenCrDevice& opencr, LdsDevice* lidar,
               EngineOptions options, RealSenseCamera* camera, PiCamera* pi_camera)
    : context_(context), opencr_(opencr), lidar_(lidar), camera_(camera), pi_camera_(pi_camera),
      options_(std::move(options)), urdf_(read_text(options_.urdf_path)) {
  if (urdf_.empty()) {
    throw std::runtime_error("Engine: URDF를 읽지 못했다: " + options_.urdf_path);
  }

  opencr_.start();
  if (lidar_ != nullptr) {
    lidar_->start();
  }
  if (camera_ != nullptr && options_.enable_camera) {
    camera_->start();
  }
  if (pi_camera_ != nullptr) {
    pi_camera_->start();
    pi_camera_sensor_ = std::make_unique<PiCameraSensor>(context_, *pi_camera_, options_.pi_camera_topic);
  }

  control_ = std::make_unique<OpenCrControl>(opencr_, options_.wheel_radius, options_.wheel_separation);
  imu_ = std::make_unique<OpenCrImu>(context_, opencr_, options_.imu_topic, options_.imu_frame);
  if (lidar_ != nullptr) {
    lds_sensor_ = std::make_unique<Lds03Sensor>(context_, *lidar_, options_.scan_topic,
                                                options_.scan_frame);
  }
  if (camera_ != nullptr && options_.enable_camera) {
    camera_sensor_ = std::make_unique<RealSenseSensor>(
        context_, *camera_, options_.camera_color_topic, options_.camera_depth_topic,
        options_.camera_color_frame, options_.camera_depth_frame, "diagnostics",
        options_.camera_depth_period);
  }
  if (options_.enable_status) {
    status_ = std::make_unique<RobotStatus>(context_, opencr_, lidar_);
  }
  if (options_.enable_resource_monitor) {
    resource_monitor_ = std::make_unique<srf::nodes::ResourceMonitor>(context_, "diagnostics", options_.resource_period);
  }
  // 분리수거 미션: 명령 ("캔 분리수거해") → 서치 · lock on · 정렬 · pick · 회수통 · place (documents/strategy-1v.md)
  if (options_.enable_recycler && options_.enable_moveit && options_.enable_arm) {
    Recycler::Options recycler;
    recycler.detect_url = options_.detect_url;
    recycler.detect_timeout = options_.detect_timeout;
    recycler.vla_url = options_.enable_vla ? options_.vla_url : std::string();  // 비면 recycler 가 VLA 를 건너뛴다
    recycler.color_topic = options_.camera_color_topic;
    recycler.depth_topic = options_.camera_depth_topic;
    recycler.camera_frame = options_.camera_color_frame;
    recycler.camera.color_hfov_deg = options_.camera_color_hfov_deg;
    recycler.camera.depth_hfov_deg = options_.camera_depth_hfov_deg;
    recycler.camera.depth_vfov_deg = options_.camera_depth_vfov_deg;
    recycler_ = std::make_unique<Recycler>(context_, std::move(recycler));
    // 원본 scan → (recycler 기억 = map_marker 휘발성 마커 owner=recycler 의 물체 둘레를 지움) → scan_localcostmap: Nav2 로컬 costmap 만 쓴다 (충돌 감시·recycler 는 원본)
    scan_object_filter_ = std::make_unique<ScanObjectFilter>(context_);
  }

  std::vector<std::string> controller_plugins{"joint_state_broadcaster", "diff_drive_controller"};
  if (options_.enable_arm) {
    controller_plugins.push_back("joint_trajectory_controller");
    controller_plugins.push_back("arm_command_controller");
  }
  std::map<std::string, srf::ParamValue> controller_params{
      {"update_rate", 100.0},
      {"controller_plugins", controller_plugins},
      {"joint_state_broadcaster.type",
       std::string("joint_state_broadcaster/JointStateBroadcaster")},
      {"joint_trajectory_controller.type",
       std::string("joint_trajectory_controller/JointTrajectoryController")},
      {"joint_trajectory_controller.joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
      {"joint_trajectory_controller.goal_time_tolerance", 0.5},
      {"diff_drive_controller.type", std::string("diff_drive_controller/DiffDriveController")},
      {"diff_drive_controller.wheel_separation", options_.wheel_separation},
      {"diff_drive_controller.wheel_radius", options_.wheel_radius},
      {"diff_drive_controller.left_wheel", std::string("wheel_left_joint")},
      {"diff_drive_controller.right_wheel", std::string("wheel_right_joint")},
      {"diff_drive_controller.cmd_vel_topic", std::string("cmd_vel")},
      {"diff_drive_controller.odom_topic", std::string("odom")},
      {"diff_drive_controller.odom_frame", std::string("odom")},
      {"diff_drive_controller.base_frame", std::string("base_footprint")},
      {"diff_drive_controller.publish_tf", false},
      {"diff_drive_controller.command_timeout", 0.5},
      {"diff_drive_controller.odom_publish_rate", 50.0},
      {"arm_command_controller.type",
       std::string("forward_command_controller/ForwardCommandController")},
      {"arm_command_controller.joints",
       std::vector<std::string>{"joint1", "joint2", "joint3", "joint4", "gripper_left_joint"}},
      {"arm_command_controller.command_topic", std::string("arm_joint_command")},
      {"arm_command_controller.auto_activate", false}};
  if (!options_.enable_arm) {
    controller_params.erase("joint_trajectory_controller.type");
    controller_params.erase("joint_trajectory_controller.joints");
    controller_params.erase("joint_trajectory_controller.goal_time_tolerance");
    controller_params.erase("arm_command_controller.type");
    controller_params.erase("arm_command_controller.joints");
    controller_params.erase("arm_command_controller.command_topic");
    controller_params.erase("arm_command_controller.auto_activate");
  }
  controller_manager_ = std::make_unique<srf::control::ControllerManager>(
      context_, "controller_manager", controller_params, *control_);

  ekf_ = std::make_unique<srf::nodes::Ekf>(
      context_, "ekf_filter_node",
      std::map<std::string, srf::ParamValue>{
          // robot_localization 표준: 바퀴는 직진·회전 속도, IMU 는 회전 속도 (자이로).
          // 바퀴 각도(5)를 그대로 믿으면 미끄러짐으로 방향이 계속 틀어진다 — 벽이 먼 곳(스캔 매칭 거절)에서 Nav 가 빗나갔다.
          {"odom0", std::string("odom")},
          {"odom0_config", ekf_config({6, 11})},
          {"imu0", std::string("imu")},
          {"imu0_config", ekf_config({11})},
          {"frequency", 50.0},
          {"publish_tf", true}});

  if (options_.enable_robot_state_publisher) {
    robot_state_ = std::make_unique<srf::nodes::RobotStatePublisher>(
        context_, "robot_state_publisher",
        std::map<std::string, srf::ParamValue>{{"robot_description", urdf_}});
  }

  if (options_.enable_moveit) {
    const std::map<std::string, srf::ParamValue> moveit_parameters{
        {"base_link", std::string("base_link")},
        {"tip_link", std::string("end_effector_link")},
        {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
        {"lower_limits", std::vector<double>{-2.827433388230814, -1.790707812546182, -0.9424777960769379, -1.790707812546182}},
        {"upper_limits", std::vector<double>{2.827433388230814, 1.5707963267948966, 1.382300767579509, 2.0420352248333655}},
        {"gripper_limits", std::vector<double>{-0.010, 0.019}},  // URDF gripper_left_joint 범위 (-0.010 = 끝까지 닫기)
        {"max_joint_speed", 0.35},
        {"max_joint_accel", 1.0},
        {"cartesian_speed", 0.08},
        {"cartesian_accel", 0.25},
        {"sample_time", 0.05},
        {"kinematics.plugin", std::string("srf_moveit/ArmChainKinematics")},
        {"planner.plugin", std::string("srf_moveit/CartesianPlanner")},
        {"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
        {"controller_manager.action",
         std::string("joint_trajectory_controller/follow_joint_trajectory")}};
    // nav2처럼 planning(planner)과 실행(executor)을 별도 노드로 나눈다.
    moveit_planner_ = std::make_unique<srf::moveit::MoveItPlanner>(
        context_, "moveit_planner", moveit_parameters);
    moveit_executor_ = std::make_unique<srf::moveit::MoveItExecutor>(
        context_, "moveit_executor", moveit_parameters);
    move_group_ = std::make_unique<srf::moveit::MoveGroup>(
        context_, "move_group", moveit_parameters);
  }

  if (options_.enable_map) {
    cartographer_ = std::make_unique<srf::nodes::Cartographer>(
        context_, "cartographer_node",
        std::map<std::string, srf::ParamValue>{
            {"mode", std::string(options_.slam ? "mapping" : "idle")},
            {"match_every", std::int64_t{1}},
            {"num_matching_points", std::int64_t{40}},
            {"linear_search_window", 0.25},
            {"angular_search_window", 15.0 * std::numbers::pi / 180.0},
            // 예상 위치에서 벗어난 만큼 점수를 깎는다. odom이 정확한데도 스캔 매칭이
            // 사람/물품에 끌려 map→odom을 끌고 가지 않게 강하게 둔다 (1.0 → 4.0).
            {"translation_delta_cost_weight", 4.0},
            {"rotation_delta_cost_weight", 4.0},
            {"map_publish_period_sec", 2.0},
            {"tf_publish_period_sec", 0.02},
            {"tf_smoothing", 0.35}});
    map_server_ = std::make_unique<srf::nodes::MapServer>(
        context_, "map_server",
        std::map<std::string, srf::ParamValue>{{"maps_directory", options_.maps_dir}});
    map_saver_ = std::make_unique<srf::nodes::MapSaver>(
        context_, "map_saver",
        std::map<std::string, srf::ParamValue>{{"maps_directory", options_.maps_dir}});
    // 지도 마커·구역: 지도 폴더의 markers.yaml을 map_catalog가 같이 불러오고 저장한다
    map_marker_ = std::make_unique<srf::nodes::MapMarker>(context_, "map_marker");
    map_catalog_ = std::make_unique<srf::nodes::MapCatalog>(
        context_, "map_catalog",
        std::map<std::string, srf::ParamValue>{
            {"maps_directory", options_.maps_dir},
            {"map_server", std::string("map_server")},
            {"map_saver", std::string("map_saver")},
            {"list_period", 1.0},
            // 영속: 마지막 지도·위치 (SLAM 으로 새로 만들 때는 이어 받지 않는다)
            {"state_file", options_.map_state_file},
            {"restore", options_.slam ? std::string("off") : options_.map_restore},
            {"startup_map", options_.startup_map},
            {"default_map", options_.default_map}});
  }

  if (options_.enable_nav2) {
  // 로봇 몸 (Nav2 footprint, base_footprint 기준): URDF base_link 충돌 상자 0.266 x 0.266 m 가 중심 x = -0.064 에 있다 —
  // 원점(바퀴 축)이 앞쪽이라 뒤로 0.197, 앞으로 0.069. 원(robot_radius)으로는 회전·후진 때 뒤 꼭짓점(반경 0.24 m)이 벽·상자에 닿는다.
  // 주면 Nav2 처럼 robot_radius 는 안 쓰고, inscribed(0.069) 로 팽창하고 controller·spin·backup 이 자세마다 몸 다각형으로 충돌을 본다.
  const std::string footprint = "[[0.069, 0.133], [0.069, -0.133], [-0.197, -0.133], [-0.197, 0.133]]";
  global_costmap_ = std::make_unique<srf::nodes::nav2::Costmap2DROS>(
      context_, "global_costmap",
      std::map<std::string, srf::ParamValue>{
          {"global_frame", std::string("map")},
          {"robot_base_frame", std::string("base_footprint")},
          // keepout_filter·speed_filter: 지도 마커의 keepout·speed 구역 (Nav2 costmap filter 대응)
          {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
          {"resolution", 0.05},
          // 미로(2.4 x 2.0 m)가 작아 예전 값(반경 0.22 · 팽창 0.55)이면 통로가 다 막혔다. footprint 가 있으면 막힌 띠는 inscribed(0.069 m)뿐이다
          {"robot_radius", 0.11},  // footprint 가 있으면 안 쓴다 (Nav2 와 같이)
          {"footprint", footprint},
          // 최소값으로 (사용자 지시 2026-12-06): 팽창 0.1 m · 감쇠 1 — 막힌 띠는 footprint inscribed(0.069) 뿐, 그 밖 0.1 m 만 비용
          {"inflation_radius", 0.1},
          {"cost_scaling_factor", 1.0}});
  local_costmap_ = std::make_unique<srf::nodes::nav2::Costmap2DROS>(
      context_, "local_costmap",
      std::map<std::string, srf::ParamValue>{
          {"global_frame", std::string("odom")},
          {"robot_base_frame", std::string("base_footprint")},
          // 로컬 costmap 은 라이다 장애물만 본다 (벽·상자·사람). 지도 마커의 keepout/speed 구역은 전역 costmap (계획) 에만 적용한다.
          {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}},
          {"rolling_window", true},
          {"width", 1.0},  // 최소값으로 (사용자 지시 2026-12-06): 몸 둘레 1 x 1 m 만 본다
          {"height", 1.0},
          {"resolution", 0.05},
          {"update_frequency", 10.0},
          {"observation_sources", std::vector<std::string>{"scan"}},
          // recycler 가 기억한 박스·물품 둘레 점을 지운 스캔 (scan_object_filter) — 물체가 없을 때의 길을 낸다. 박스는 recycler 가 원본 scan 으로 보고 민다
          {"scan.topic", std::string(recycler_ ? "scan_localcostmap" : "scan")},
          {"obstacle_max_range", 2.5},
          {"raytrace_max_range", 3.0},
          // 라이다로 본 박스·사람은 controller 가 몸 다각형(footprint)으로 피한다 — 원 반경을 키우지 않아도 된다
          {"robot_radius", 0.11},  // footprint 가 있으면 안 쓴다 (Nav2 와 같이)
          {"footprint", footprint},
          {"inflation_radius", 0.1},  // 최소값으로 (사용자 지시 2026-12-06)
          {"cost_scaling_factor", 1.0}});

  planner_ = std::make_unique<srf::nodes::nav2::PlannerServer>(
      context_, *global_costmap_, "planner_server",
      std::map<std::string, srf::ParamValue>{
          {"planner_plugins", std::vector<std::string>{"GridBased", "Theta", "Smac2D",
                                                       "SmacHybrid"}},
          {"GridBased.plugin", std::string("nav2_navfn_planner::NavfnPlanner")},
          {"Theta.plugin", std::string("nav2_theta_star_planner::ThetaStarPlanner")},
          {"Smac2D.plugin", std::string("nav2_smac_planner::SmacPlanner2D")},
          {"SmacHybrid.plugin", std::string("nav2_smac_planner::SmacPlannerHybrid")},
          {"SmacHybrid.minimum_turning_radius", 0.2}});

  srf::nodes::nav2::ControllerRegistry controller_registry =
      srf::nodes::nav2::builtin_controllers();
  std::string follow_plugin =
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController";
#ifdef SRF_RECYCLING_WS_ENABLE_RL_NAV
  if (options_.enable_rl) {
    controller_registry.add("rl_nav_controller::RlNavController",
                            [] { return std::make_unique<srf_recycling_ws::RlNavController>(); });
    follow_plugin = "rl_nav_controller::RlNavController";
  }
#endif
  controller_ = std::make_unique<srf::nodes::nav2::ControllerServer>(
      context_, *local_costmap_, "controller_server",
      std::map<std::string, srf::ParamValue>{
          {"controller_plugins", std::vector<std::string>{"FollowPath"}},
          {"FollowPath.plugin", follow_plugin},
          {"FollowPath.desired_linear_vel", 0.26},  // 로봇 최대 선속도(0.26)까지 — 1배속에서 너무 느리다는 사용자 지시 (2026-12-06)
          {"FollowPath.lookahead_dist", 0.35},
          {"FollowPath.use_collision_detection", true},
          {"FollowPath.rotate_to_heading_min_angle", 0.35},
          {"cmd_vel_topic", std::string("cmd_vel_nav")},
          {"controller_frequency", 50.0},
          {"general_goal_checker.xy_goal_tolerance", 0.20},
          {"general_goal_checker.yaw_goal_tolerance", 0.35},
          {"max_linear_accel", 0.0},
          {"max_angular_accel", 0.0}},
      controller_registry);
  // local_costmap 을 주면 spin·backup 도 footprint 로 돌/물러날 자리를 보고, 닿으면 멈추고 실패한다
  behavior_ = std::make_unique<srf::nodes::nav2::BehaviorServer>(
      context_, *local_costmap_, "behavior_server", std::map<std::string, srf::ParamValue>{{"cmd_vel_topic", std::string("cmd_vel_nav")}});
  bt_navigator_ = std::make_unique<srf::nodes::nav2::BtNavigator>(
      context_, "bt_navigator",
      std::map<std::string, srf::ParamValue>{{"replanning_period", 1.0},
                                               {"number_of_recoveries", std::int64_t{3}},
                                               {"recovery_backup", true}});
  // 탐사: SLAM 지도의 프론티어를 따라 돈다 (viz 등에서 부른다)
  explorer_ = std::make_unique<srf::nodes::FrontierExplorer>(
      context_, "explore", std::map<std::string, srf::ParamValue>{{"robot_base_frame", std::string("base_footprint")}});
  }  // enable_nav2

  // 스케줄: 정해진 시각에 recycle 로 문장을 보낸다 ("캔 분리수거해" 를 매일 9시에)
  if (recycler_) {
    scheduler_ = std::make_unique<srf::nodes::Scheduler>(
        context_, "scheduler",
        std::map<std::string, srf::ParamValue>{{"directory", options_.schedule_dir},
                                               {"default_action", std::string("recycle")}});
  }
  std::vector<std::string> mux_topics{"teleop"};
  if (options_.enable_nav2) mux_topics.push_back("navigation");
  if (recycler_) mux_topics.push_back("recycle");
  mux_ = std::make_unique<srf::nodes::TwistMux>(
      context_, "twist_mux",
      std::map<std::string, srf::ParamValue>{
          {"cmd_vel_out", std::string("cmd_vel_mux")},
          {"topics", mux_topics},
          {"navigation.topic", std::string("cmd_vel_nav")},
          {"navigation.priority", std::int64_t{10}},
          {"navigation.timeout", 0.3},
          {"recycle.topic", std::string("cmd_vel_recycle")},
          {"recycle.priority", std::int64_t{50}},
          {"recycle.timeout", 0.5},
          {"teleop.topic", std::string("cmd_vel_teleop")},
          {"teleop.priority", std::int64_t{100}},
          {"teleop.timeout", 0.5}});
  smoother_ = std::make_unique<srf::nodes::VelocitySmoother>(
      context_, "velocity_smoother",
      std::map<std::string, srf::ParamValue>{
          {"cmd_vel_in_topic", std::string("cmd_vel_mux")},
          {"cmd_vel_out_topic", options_.enable_collision_monitor ? std::string("cmd_vel_smoothed")
                                                                  : std::string("cmd_vel")},
          {"max_linear_accel", 0.5},
          {"max_angular_accel", 2.0},
          {"max_linear_speed", 0.26},
          {"max_angular_speed", 1.82},
          {"frequency", 100.0},
          {"input_timeout", 0.5}});
  if (options_.enable_collision_monitor) {
  collision_ = std::make_unique<srf::nodes::CollisionMonitor>(
      context_, "collision_monitor",
      std::map<std::string, srf::ParamValue>{
          {"cmd_vel_in_topic", std::string("cmd_vel_smoothed")},
          {"cmd_vel_out_topic", std::string("cmd_vel")},
          {"scan.topic", std::string("scan")},
          {"PolygonSlow.slowdown_ratio", 0.6},
          {"ignore_collision_during_teleop", true},
          // recycler 의 마지막 접근 (집기·넣기): 일부러 물체·회수통 바로 앞까지 간다 (≤0.05 m/s, recycler 가 라이다 10 cm 에서 선다).
          // 충돌 감시는 라이다 앞쪽 폴리곤이라 목표를 장애물로 보고 세운다 → 이 토픽 명령이 오는 동안은 끈다.
          {"ignore_topics", std::vector<std::string>{"cmd_vel_recycle"}}});
  }

  sensors_ = std::make_unique<srf::sensor::SensorManager>();
  sensors_->set_time_source(&context_.time_source());
  (void)sensors_->add(*imu_, "opencr_imu", options_.imu_period);
  if (lds_sensor_) {
    (void)sensors_->add(*lds_sensor_, "lds03_scan", options_.scan_period);
  }
  if (camera_sensor_) {
    (void)sensors_->add(*camera_sensor_, "realsense", options_.camera_period);
  }
  if (pi_camera_sensor_) {
    (void)sensors_->add(*pi_camera_sensor_, "pi_camera", options_.pi_camera_period);
  }
  controls_ = std::make_unique<srf::control::ControlManager>();
  controls_->set_time_source(&context_.time_source());
  (void)controls_->add(*control_, "opencr_control", options_.control_read_period,
                       options_.control_write_period);
  controls_->set_control_hook(
      [this](double time, double period) { controller_manager_->update(time, period); },
      options_.control_period);
}

Engine::~Engine() {
  stop();
  // start()가 실패해 started_가 false여도 카메라 스트림은 정리한다.
  if (camera_ != nullptr) {
    camera_->stop();
  }
  if (pi_camera_ != nullptr) {
    pi_camera_->stop();
  }
}

bool Engine::start() {
  if (started_) {
    return false;
  }
  (void)sensors_->start();
  if (!controls_->start()) {
    sensors_->stop();
    return false;
  }
  started_ = true;
  // 연결은 reader 스레드가 비동기로 연다. 시작 시 한 번 상태를 찍어 두고,
  // 이후에는 RobotStatus diagnostics가 1초마다 갱신한다.
  const bool opencr_ok = opencr_.is_connected();
  const char* lidar_state = lidar_ == nullptr ? "off" : (lidar_->is_connected() ? "yes" : "no");
  const char* camera_state = camera_ == nullptr ? "off"
                              : (!options_.enable_camera ? "off" : (camera_->is_connected() ? "yes" : "no"));
  std::fprintf(stderr, "[srf_recycling_ws] hardware: %s (opencr=%s lidar=%s camera=%s)\n",
               is_connected() ? "connected" : "waiting", opencr_ok ? "yes" : "no",
               lidar_state, camera_state);
  return true;
}

std::uint64_t Engine::sensor_missed() const { return sensors_ ? sensors_->missed() : 0; }

std::uint64_t Engine::control_missed() const { return controls_ ? controls_->missed() : 0; }

double Engine::slam_lag() const { return cartographer_ ? cartographer_->scan_lag() : 0.0; }

bool Engine::is_connected() const {
  if (!opencr_.is_connected()) {
    return false;
  }
  if (lidar_ != nullptr && !lidar_->is_connected()) {
    return false;
  }
  if (camera_ != nullptr && options_.enable_camera && !camera_->is_connected()) {
    return false;
  }
  return true;
}

void Engine::connect_hardware() {
  if (!opencr_.is_connected()) {
    opencr_.connect();
  }
  if (lidar_ != nullptr && !lidar_->is_connected()) {
    lidar_->connect();
  }
  if (camera_ != nullptr && options_.enable_camera && !camera_->is_connected()) {
    camera_->connect();
  }
}

void Engine::disconnect_hardware() {
  if (opencr_.is_connected()) {
    opencr_.disconnect();
  }
  if (lidar_ != nullptr && lidar_->is_connected()) {
    lidar_->disconnect();
  }
  if (camera_ != nullptr && options_.enable_camera && camera_->is_connected()) {
    camera_->disconnect();
  }
}

void Engine::stop() {
  if (!started_) {
    return;
  }
  if (recycler_) {
    recycler_->emergency_stop();
  }
  controls_->stop();
  sensors_->stop();
  if (lidar_ != nullptr) {
    lidar_->stop();
  }
  if (camera_ != nullptr) {
    camera_->stop();
  }
  if (pi_camera_ != nullptr) {
    pi_camera_->stop();
  }
  opencr_.stop();
  started_ = false;
}

void Engine::log_status() {
  const auto now = std::chrono::steady_clock::now();
  if (last_status_.time_since_epoch().count() != 0 &&
      now - last_status_ < std::chrono::seconds(5)) {
    return;
  }
  last_status_ = now;
  if (cartographer_) {
    const auto map_odom = cartographer_->map_to_odom();
    std::printf("[srf_recycling_ws] slam: mode=%s scans=%d rejected=%d localized=%s cells=%zu "
                "map_odom=%.3f,%.3f,%.1fdeg\n",
                cartographer_->mode().c_str(), cartographer_->scans(), cartographer_->rejected(),
                cartographer_->localized() ? "yes" : "no", cartographer_->map_cells(), map_odom[0], map_odom[1],
                map_odom[2] * 180.0 / 3.141592653589793);
    std::fflush(stdout);
  }
  if (ekf_) {  // EKF 가 측정을 버리면(늦음·거절) odom TF 가 멈춘다 — 위치 추정 문제를 가려내려고
    std::printf("[srf_recycling_ws] ekf: late=%llu rejected=%llu\n", static_cast<unsigned long long>(ekf_->late()),
                static_cast<unsigned long long>(ekf_->rejected()));
    std::fflush(stdout);
  }
}

}  // namespace srf_recycling_ws
