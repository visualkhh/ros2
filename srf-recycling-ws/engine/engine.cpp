#include "engine.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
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
#include "srf/util/env.hpp"
#ifndef SRF_RECYCLING_WS_CALIBRATION_DIR
#define SRF_RECYCLING_WS_CALIBRATION_DIR "artifacts/configs"
#endif
#include "srf/control/controller_manager.hpp"
#include "srf/nodes/cartographer.hpp"
#include "srf/nodes/collision_monitor.hpp"
#include "srf/nodes/ekf.hpp"
#include "srf/nodes/map/map_catalog.hpp"
#include "srf/nodes/map/map_saver.hpp"
#include "srf/nodes/explore/frontier_explorer.hpp"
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
#include "srf/nodes/joint_state_mux.hpp"
#include "srf/nodes/arm_servo.hpp"
#include "srf/nodes/velocity_smoother.hpp"
#include "srf/msgs.hpp"
#include "srf/qos.hpp"
#include "srf/sensor/sensor_manager.hpp"
#include "srf/urdf.hpp"

#include "opencr_srf/opencr_control.hpp"
#include "opencr_srf/opencr_node.hpp"
#include "lds03_srf/lds_device.hpp"
#include "opencr_srf/opencr_device.hpp"
#include "nodes/status/robot_status.hpp"
#include "nodes/mission/mission_manager.hpp"
#include "nodes/detect/depth_processor.hpp"
#include "nodes/detect/object_detector.hpp"
#include "nodes/nav/nav_cell_planner.hpp"
#include "nodes/vla/vla_pilot.hpp"
#include "srf/nodes/resource_monitor.hpp"
#include "lds03_srf/lds03_node.hpp"
#include "realsense_srf/realsense_node.hpp"

#include "realsense_srf/realsense_camera.hpp"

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

Engine::Engine(srf::Context& context, opencr_srf::OpenCrDevice& opencr, lds03_srf::LdsDevice* lidar,
               EngineOptions options, realsense_srf::RealSenseCamera* camera)
    : context_(context), opencr_(opencr), lidar_(lidar), camera_(camera),
      options_(std::move(options)), urdf_(read_text(options_.urdf_path)) {
  if (urdf_.empty()) {
    throw std::runtime_error("Engine: URDF를 읽지 못했다: " + options_.urdf_path);
  }

  // 하드웨어 드라이버 노드: 만들면 장치를 켜고 자기 Sensor · Control 을 context 의 매니저에 붙인다 (실기 · 시뮬 대역 같은 노드)
  opencr_node_ = std::make_unique<opencr_srf::OpenCrNode>(
      context_, opencr_, "opencr",
      std::map<std::string, srf::ParamValue>{{"wheel_radius", options_.wheel_radius},
                                             {"wheel_separation", options_.wheel_separation},
                                             {"control_read_period", options_.control_read_period},
                                             {"control_write_period", options_.control_write_period},
                                             {"imu_topic", options_.imu_topic},
                                             {"imu_frame", options_.imu_frame},
                                             {"imu_period", options_.imu_period}});
  if (lidar_ != nullptr) {
    lds_node_ = std::make_unique<lds03_srf::Lds03Node>(
        context_, *lidar_, "lds03",
        std::map<std::string, srf::ParamValue>{{"topic", options_.scan_topic},
                                               {"frame_id", options_.scan_frame},
                                               {"period", options_.scan_period}});
  }
  if (camera_ != nullptr && options_.enable_camera) {
    realsense_node_ = std::make_unique<realsense_srf::RealSenseNode>(
        context_, *camera_, "realsense",
        std::map<std::string, srf::ParamValue>{{"color_topic", options_.camera_color_topic},
                                               {"depth_topic", options_.camera_depth_topic},
                                               {"color_frame", options_.camera_color_frame},
                                               {"depth_frame", options_.camera_depth_frame},
                                               {"period", options_.camera_period},
                                               {"depth_period", options_.camera_depth_period}});
  }
  if (options_.enable_status) {
    status_ = std::make_unique<RobotStatus>(context_, opencr_, lidar_);
  }
  if (options_.enable_resource_monitor) {
    resource_monitor_ = std::make_unique<srf::nodes::ResourceMonitor>(context_, "diagnostics", options_.resource_period);
  }
  // 가공 깊이 (depth_processor) 는 컬러 크기 · 컬러 화각 — 받는 쪽 카메라 모델의 깊이 화각 = 컬러 화각 (세로는 16:9 에서), 깊이 · 컬러 자세 = 고친 프레임
  const double vfov_color = 2.0 * std::atan(std::tan(options_.camera_color_hfov_deg * M_PI / 360.0) * 9.0 / 16.0) * 360.0 / (2.0 * M_PI);
  const detector::CameraModel processed{options_.camera_color_hfov_deg, options_.camera_color_hfov_deg, vfov_color};
  if (options_.enable_camera) {
    {  // 손목 RealSense 깊이 가공 — 거르기 · 바닥 맞춤 · 컬러 정렬을 한곳에서 (사용자 2026-12-14)
      const std::filesystem::path calibration = srf::env::get("SRF_RECYCLING_WS_CALIBRATION_DIR", SRF_RECYCLING_WS_CALIBRATION_DIR);
      DepthProcessor::Options dp;
      dp.color_topic = options_.camera_color_topic;
      dp.depth_topic = options_.camera_depth_topic;
      dp.color_frame = options_.camera_color_frame;
      dp.depth_frame = options_.camera_depth_frame;
      dp.ignore_path = (calibration / options_.detect_ignore_realsense).string();
      dp.gripper_mask_path = (calibration / options_.gripper_mask).string();
      dp.camera = {options_.camera_color_hfov_deg, options_.camera_depth_hfov_deg, options_.camera_depth_vfov_deg};
      depth_processor_ = std::make_unique<DepthProcessor>(context_, std::move(dp));
    }
    ObjectDetector::Options detector;
    detector.detect_url = options_.detect_url;
    detector.detect_timeout = options_.detect_timeout;
    detector.min_latency = options_.detect_min_latency;
    detector.item_drop_rate = options_.detect_item_drop_rate;
    detector.item_flip_rate = options_.detect_item_flip_rate;
    detector.color_topic = options_.camera_color_topic;
    detector.depth_topic = DepthProcessor::kTopic;
    detector.camera_frame = DepthProcessor::kFrame;
    detector.depth_frame = DepthProcessor::kFrame;
    detector.camera.color_hfov_deg = options_.camera_color_hfov_deg;
    const std::filesystem::path calibration = srf::env::get("SRF_RECYCLING_WS_CALIBRATION_DIR", SRF_RECYCLING_WS_CALIBRATION_DIR);
    detector.gripper_mask_path = (calibration / options_.gripper_mask).string();
    detector.ignore_path_realsense = (calibration / options_.detect_ignore_realsense).string();
    detector.camera = processed;
    object_detector_ = std::make_unique<ObjectDetector>(context_, std::move(detector));
    vla_pilot_ = std::make_unique<VlaPilot>(context_, (std::filesystem::path(srf::env::get("SRF_RECYCLING_WS_CALIBRATION_DIR", SRF_RECYCLING_WS_CALIBRATION_DIR)) / options_.aim_offset).string());  // 영상만 들고 있다가 미션이 vla_pick 을 부를 때만 서버에 묻는다
  }
  mission_manager_ = std::make_unique<MissionManager>(context_, options_.aim_offset,
                                                     processed);  // 분리수거 미션 (documents/strategy-2v.md)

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
      {"joint_trajectory_controller.command_topic", std::string("arm_joint_command_moveit")},  // → joint_state_mux → arm_command_controller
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
      {"arm_command_controller.auto_activate", true}};  // 늘 켠다 — 누가 팔을 움직일지는 joint_state_mux 우선순위 (MoveIt 10 · 손 조작 100)
  if (!options_.enable_arm) {
    controller_params.erase("joint_trajectory_controller.type");
    controller_params.erase("joint_trajectory_controller.joints");
    controller_params.erase("joint_trajectory_controller.goal_time_tolerance");
    controller_params.erase("joint_trajectory_controller.command_topic");
    controller_params.erase("arm_command_controller.type");
    controller_params.erase("arm_command_controller.joints");
    controller_params.erase("arm_command_controller.command_topic");
    controller_params.erase("arm_command_controller.auto_activate");
  }
  // 팔 관절 한계 (MoveIt 과 arm_servo 가 같이 쓴다)
  const std::vector<double> arm_lower_limits(kArmLower.begin(), kArmLower.end());  // 네 관절 모두 ±180° (mission_policy.hpp — ROBOTIS ±0.57π 등 → 사용자 2026-12-10 "다 풀어봐")
  const std::vector<double> arm_upper_limits(kArmUpper.begin(), kArmUpper.end());
  if (options_.enable_arm) {
    joint_mux_ = std::make_unique<srf::nodes::JointStateMux>(context_, "joint_state_mux");  // 기본: moveit 10 · servo 40 · mission 50 · teleop 100 → arm_joint_command
    arm_servo_ = std::make_unique<srf::nodes::ArmServo>(
        context_, "arm_servo",
        std::map<std::string, srf::ParamValue>{{"lower_limits", arm_lower_limits}, {"upper_limits", arm_upper_limits}});
  }
  controller_manager_ = std::make_unique<srf::control::ControllerManager>(
      context_, "controller_manager", controller_params, opencr_node_->control());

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
    std::map<std::string, srf::ParamValue> moveit_parameters{
        {"base_link", std::string("base_link")},
        {"tip_link", std::string("end_effector_link")},
        {"joint_names", std::vector<std::string>{"joint1", "joint2", "joint3", "joint4"}},
        {"lower_limits", arm_lower_limits},
        {"upper_limits", arm_upper_limits},
        {"gripper_limits", std::vector<double>{-0.010, 0.019}},
        {"min_tcp_z", -0.005},  // base_link 기준 — base_link 가 바닥 위 1 cm 라 기본 0.02 는 바닥 위 3 cm 아래 (바닥 물체 쓸기·집기) 를 거부했다. 바닥 위 5 mm 까지  // URDF gripper_left_joint 범위 (-0.010 = 끝까지 닫기)
        {"max_joint_speed", 0.35},
        {"max_joint_accel", 1.0},
        {"cartesian_speed", 0.08},
        {"cartesian_accel", 0.25},
        {"sample_time", 0.05},
        {"kinematics.plugin", std::string("srf_moveit/ArmChainKinematics")},
        {"planner.plugin", std::string("srf_moveit/CartesianPlanner")},
        {"controller_manager.plugin", std::string("srf_moveit/SimpleControllerManager")},
        {"controller_manager.action",
         std::string("joint_trajectory_controller/follow_joint_trajectory")},
        {"controller_manager.manual_controller", std::string("")}};  // 손 조작 컨트롤러를 끄지 않는다 (joint_state_mux 가 고른다)
    {  // 이름 붙은 팔 자세 (stow · cruise · home …) — artifacts/configs/poses/manipulator.json 을 moveit_planner 에 (preset 이름으로 찾는다)
      std::string error;
      std::vector<std::string> names;
      for (const auto& pose : load_arm_poses(error)) {
        names.push_back(pose.name);
        moveit_parameters["poses." + pose.name] = std::vector<double>(pose.joints.begin(), pose.joints.end());
      }
      if (!error.empty()) std::fprintf(stderr, "[engine] 팔 자세: %s\n", error.c_str());
      moveit_parameters["pose_names"] = names;
    }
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
          // 지도만 (사용자 2026-12-13): 라이다 장애물 층은 뺀다 — 길을 막은 상자는 피하지 않고 drive() 가 붙어서 팔로 치운다 (blocker → clear_aside)
          {"plugins", std::vector<std::string>{"static_layer", "keepout_filter", "inflation_layer", "speed_filter"}},
          {"observation_sources", std::vector<std::string>{"scan"}},
          {"scan.topic", options_.scan_topic},
          {"resolution", 0.05},
          // 미로(2.4 x 2.0 m)가 작아 예전 값(반경 0.22 · 팽창 0.55)이면 통로가 다 막혔다. footprint 가 있으면 막힌 띠는 inscribed(0.069 m)뿐이다
          {"robot_radius", 0.11},  // footprint 가 있으면 안 쓴다 (Nav2 와 같이)
          {"footprint", footprint},
          // 막힌 띠는 footprint inscribed(0.069) 뿐 (좁은 통로도 지난다). 최소값으로 (사용자 지시 2026-12-09, local 과 같게)
          //   주의: 2026-12-07 에 0.25 · 4.0 으로 키웠던 까닭 — 0.1 이면 경로가 벽에 붙어 제자리 회전 때 몸 뒤 모서리 (반경 0.24 m) 가 벽 끝 기둥에 닿았다
          {"inflation_radius", 0.1},
          {"cost_scaling_factor", 1.0}});
  local_costmap_ = std::make_unique<srf::nodes::nav2::Costmap2DROS>(
      context_, "local_costmap",
      std::map<std::string, srf::ParamValue>{
          {"global_frame", std::string("odom")},
          {"robot_base_frame", std::string("base_footprint")},
          // 라이다 장애물 층을 끈다 (사용자 2026-12-13): 쥐고 넣으러 갈 때 바로 앞 상자에 RPP 가 첫 걸음부터 "앞 경로가 벽에 닿는다" 로 거부해
          //   물러나다 상자 앞에 내려놓았다. 길을 막은 상자는 drive() 가 붙어서 팔로 치운다 (blocker → clear_aside). 돌아가는 길은 global costmap 의 obstacle_layer 로 planner 가 낸다
          {"plugins", std::vector<std::string>{"inflation_layer"}},
          {"observation_sources", std::vector<std::string>{"scan"}},
          {"scan.topic", options_.scan_topic},
          {"rolling_window", true},
          {"width", 1.0},  // 최소값으로 (사용자 지시 2026-12-06): 몸 둘레 1 x 1 m 만 본다
          {"height", 1.0},
          {"resolution", 0.05},
          {"update_frequency", 10.0},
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
  // RPP (2026-12-08 실기): MPPI 로 두 판 돌려 보니 제자리 한 바퀴 넘게 5번 (RPP 판 0번) · 넣은 수도 같거나 적어 되돌렸다
  std::string follow_plugin =
      "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController";
  controller_ = std::make_unique<srf::nodes::nav2::ControllerServer>(
      context_, *local_costmap_, "controller_server",
      std::map<std::string, srf::ParamValue>{
          {"controller_plugins", std::vector<std::string>{"FollowPath"}},
          {"FollowPath.plugin", follow_plugin},
          {"FollowPath.desired_linear_vel", 0.26},  // 로봇 최대 선속도(0.26)까지 — 1배속에서 너무 느리다는 사용자 지시 (2026-12-06)
          {"FollowPath.lookahead_dist", 0.35},
          {"FollowPath.use_collision_detection", true},
          {"FollowPath.rotate_to_heading_min_angle", 0.35},
          // 제자리 회전은 천천히 (기본 1.8 rad/s): 실기 (2026-12-08) 빠르게 돌면 카펫에서 바퀴가 미끄러지고 스캔 매칭이 따라가지 못해
          //   위치가 틀어지고 → 틀어진 위치로 또 돌아 gate 둘레에서 26 바퀴를 돌았다 (사용자: "localization 의 쥐약은 회전")
          {"FollowPath.rotate_to_heading_angular_vel", 0.6},
          {"FollowPath.max_angular_accel", 1.0},
          // 덜 느려지게 (사용자 지시 2026-12-07 "빠르게 다니고"): 굽은 길 감속은 반경 0.3 m 아래만 · 목표 앞 감속은 0.3 m 부터
          {"FollowPath.regulated_linear_scaling_min_radius", 0.3},
          {"FollowPath.regulated_linear_scaling_min_speed", 0.10},
          {"FollowPath.approach_velocity_scaling_dist", 0.3},
          {"FollowPath.min_approach_linear_velocity", 0.08},
          {"cmd_vel_topic", std::string("cmd_vel_nav")},
          {"controller_frequency", 50.0},
          // 가는 길의 물체를 mission_manager 가 팔로 치우는 동안 (~10 s) 경로를 끊지 않게 (취소 없이 mux 로 바닥만 잠깐 가져간다)
          {"progress_checker.movement_time_allowance", 60.0},  // 30 s 는 두 번 치우면 넘었다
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
  nav_cell_planner_ = std::make_unique<NavCellPlanner>(context_);  // 셀 사이 이동 (bt_navigator 의 navigate_through_poses)
  }  // enable_nav2

  std::vector<std::string> mux_topics{"teleop"};
  if (options_.enable_nav2) mux_topics.push_back("navigation");
  if (mission_manager_) mux_topics.push_back("recycle");  // mission_manager 가 막은 물체에 붙는 걸음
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
          {"max_angular_speed", 1.0},  // 모든 회전 상한 (Nav2 · 미션 turn 1.6 포함) — 빠른 회전이 localization 을 깼다 (실기 2026-12-08)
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
          // 미로 (칸 0.75 m) 에서 기본 정지 다각형 (몸 중심 앞 0.30 m = 몸 앞 23 cm) 은 모퉁이마다 벽을 잡아 RPP 가 0.13 m/s 로 밀어도 0 이 되어
          //   60 초 갇혔다 (2026-12-07, bag 으로 확인) → 몸 (앞 0.069, 폭 ±0.133) 앞 6 cm 만 세우고, 감속은 몸 앞 20 cm
          {"PolygonStop.points", std::vector<double>{0.13, 0.14, 0.13, -0.14, 0.0, -0.14, 0.0, 0.14}},
          {"PolygonSlow.points", std::vector<double>{0.27, 0.17, 0.27, -0.17, 0.0, -0.17, 0.0, 0.17}},
          // 회전이 답답하다 (사용자 지시 2026-12-07): 미로는 늘 벽이 가까워 감속 다각형이 제자리 회전을 1.6 → 0.96 rad/s 로 줄였다
          {"slowdown_rotation", false},
          {"rotation_escape_ratio", 1.0},  // 정지 다각형 안이라도 몸 둘레가 rotation_clearance 만큼 비면 제 속도로 돈다
          {"ignore_collision_during_teleop", true},
          // mission_manager 가 길을 막은 물체에 붙는 걸음 (3 cm/s, 라이다로 0.19 m 에서 선다): 충돌 감시는 대상을 장애물로 보고 세운다 → 이 토픽 동안은 끈다
          {"ignore_topics", std::vector<std::string>{"cmd_vel_recycle"}}});
  }

  // 센서 · 제어는 드라이버 노드가 context 의 매니저에 이미 붙였다. 컨트롤러 갱신만 제어 루프에 건다
  context_.controls().set_control_hook(
      [this](double time, double period) { controller_manager_->update(time, period); },
      options_.control_period);
}

Engine::~Engine() {
  stop();
  // start()가 실패해 started_가 false여도 카메라 스트림은 정리한다.
  if (camera_ != nullptr) {
    camera_->stop();
  }
}

bool Engine::start() {
  if (started_) {
    return false;
  }
  (void)context_.sensors().start();
  if (!context_.controls().start()) {
    context_.sensors().stop();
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

std::uint64_t Engine::sensor_missed() const { return context_.sensors().missed(); }

std::uint64_t Engine::control_missed() const { return context_.controls().missed(); }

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
  context_.controls().stop();
  context_.sensors().stop();
  if (lidar_ != nullptr) {
    lidar_->stop();
  }
  if (camera_ != nullptr) {
    camera_->stop();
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
