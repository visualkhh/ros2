#include <filesystem>
#include <arpa/inet.h>
#include <ifaddrs.h>
#include <netinet/in.h>
#include <sys/types.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <numbers>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "srf/util/args.hpp"
#include "srf/util/env.hpp"
#include "srf/bag/recorder.hpp"
#include "srf/context.hpp"
#ifdef SRF_RECYCLING_WS_WITH_ROS2
#include "srf/bridges/ros2/ros2_bridge.hpp"
#endif
#include "srf/msgs.hpp"
#include "srf/nodes/moveit/move_group.hpp"
#include "srf/qos.hpp"
#include "srf/nodes/cartographer.hpp"
#include "srf/nodes/collision_monitor.hpp"
#include "srf/nodes/ekf.hpp"
#include "srf/nodes/map/map_catalog.hpp"
#include "srf/nodes/map/map_saver.hpp"
#include "srf/nodes/map/map_server.hpp"
#include "srf/nodes/nav2/behavior_server.hpp"
#include "srf/nodes/nav2/bt_navigator.hpp"
#include "srf/nodes/nav2/controller_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/nodes/nav2/planner_server.hpp"
#include "srf/nodes/robot_state_publisher.hpp"
#include "srf/nodes/twist_mux.hpp"
#include "srf/nodes/velocity_smoother.hpp"
#include "srf/control/controller_manager.hpp"
#include "srf/time/time.hpp"

#include "engine.hpp"
#include "run.hpp"
#include "hardwares/lds03/lds03_device.hpp"
#include "hardwares/opencr/opencr_serial.hpp"
#ifdef SRF_RECYCLING_WS_HAS_REALSENSE
#include "hardwares/realsense/realsense_device.hpp"
#endif
#include "hardwares/picamera/pi_camera.hpp"

#ifdef SRF_RECYCLING_WS_ENABLE_RL_NAV
#include "nodes/rl_nav/rl_nav_controller.hpp"
#endif

#ifndef SRF_RECYCLING_WS_URDF_PATH
#define SRF_RECYCLING_WS_URDF_PATH "engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
#endif
#ifndef SRF_RECYCLING_WS_MAPS_DIR
#define SRF_RECYCLING_WS_MAPS_DIR "maps"
#endif

namespace {

std::atomic<bool> g_stop{false};

constexpr double kWheelRadius = 0.033;       // m
constexpr double kWheelSeparation = 0.287;   // m (실측)
constexpr double kMaxWheel = 7.8;            // rad/s
constexpr double kLidarMountX = 0.060;       // m, base_link 기준


void request_stop(int) { g_stop.store(true); }

std::vector<std::string> local_addresses() {
  std::vector<std::string> result;
  ifaddrs* addresses = nullptr;
  if (::getifaddrs(&addresses) != 0) {
    return result;
  }
  for (ifaddrs* item = addresses; item != nullptr; item = item->ifa_next) {
    if (item->ifa_addr == nullptr || item->ifa_addr->sa_family != AF_INET) {
      continue;
    }
    const auto* address = reinterpret_cast<const sockaddr_in*>(item->ifa_addr);
    const std::uint32_t host = ntohl(address->sin_addr.s_addr);
    if ((host >> 24) == 127) {
      continue;
    }
    char text[INET_ADDRSTRLEN];
    if (::inet_ntop(AF_INET, &address->sin_addr, text, sizeof(text)) != nullptr) {
      result.emplace_back(text);
    }
  }
  ::freeifaddrs(addresses);
  return result;
}

void usage() {
  std::cout << "usage: srf_recycling_ws_real [--opencr PORT] [--lidar PORT] [--port PORT] [--urdf PATH] [--maps DIR] [--map NAME (기본: 마지막 지도)]\n"
               "                  [--scan-topic NAME] [--scan-rate HZ] [--imu-topic NAME] [--imu-rate HZ]\n"
               "                  [--camera-serial SERIAL] [--camera-rate HZ] [--camera-depth-rate HZ]\n"
               "                  [--camera-width PX] [--camera-height PX] [--camera-color-width PX] [--camera-color-height PX] [--camera-fps N]\n"
               "                  [--camera-quality N] [--camera-color-decimation N] [--camera-depth-decimation N]\n"
               "                  [--no-pi-camera] [--pi-camera-width PX] [--pi-camera-height PX] [--pi-camera-fps N]\n"
               "                  [--executor-threads N]\n"
               "                  [--no-lidar] [--no-camera] [--slam] [--profile full|data-maker]\n"
               "                  [--disable NAMES] [--enable NAMES] [--ros2] [--ros2-namespace NS]\n"
               "  --profile: full(기본) | data-maker(라이다·지도·Nav2·MoveIt·AI off)\n"
               "  --disable/--enable: 쉼표 목록. lidar, camera, pi_camera, slam, map, nav2,\n"
               "                      collision, moveit, rl, llm, vlm, vla, coordinator, pick,\n"
               "                      nav_behavior, ai_context, grasp_detector, arm, status,\n"
               "                      resource_monitor, robot_state_publisher\n"
               "  --no-pi-camera: Pi CSI 카메라를 끈다 (기본은 켬: rpicam-apps 로 토픽 pi_camera/image_raw, 400x300@15 (4:3, IMX219 센서 전체 화각). 카메라·rpicam-vid 가 없으면 한 번 알리고 계속 다시 시도한다)\n"
               "  --slam: SLAM(mapping)을 켠다 (없으면 idle). 원격 viz는 --fixed-frame map\n"
               "  --ros2: ROS 2 브리지를 프로세스 안에서 켠다 (SRF_RECYCLING_WS_WITH_ROS2=ON 빌드만).\n"
               "          ROS /cmd_vel은 cmd_vel_teleop으로 들어가 twist_mux·collision_monitor를 거친다\n"
               "  --ros2-namespace: ROS 2 쪽 토픽 접두어 (예: /pak → /pak/scan)\n"
               "  --record PATH: 로봇 프로세스 안에서 모든 토픽을 MCAP 파일에 녹화 (srf bag info/play로 본다)\n"
               "  --token TOKEN: 같은 토큰을 가진 피어만 붙게 한다 (env SRF_RECYCLING_WS_TOKEN, 비우면 인증 없음)\n"
               "  --no-announce: UDP 9099로 위치를 알리지 않는다 (srf discover / --robot auto에 안 보임)\n"
               "  --camera-rate: color Image 발행 주기 (기본 10Hz)\n"
               "  --camera-depth-rate: depth Image 발행 주기 (기본 10Hz)\n"
               "  --camera-width/height: D435 depth stream 크기 (기본 424x240), --camera-color-width/height: color stream 크기 (기본 424x240), --camera-fps: 두 stream 공통 (기본 15. 424x240 은 6/15/30/60/90)\n"
               "  --camera-color-decimation: color 를 더 줄이는 배율 (기본 1: 424x240 그대로 JPEG)\n"
               "  --camera-depth-decimation: depth 축소 배율 (기본 2 -> 424x240 이면 212x120)\n"
               "env: OPENCR_PORT (/dev/opencr), LIDAR_PORT (auto), SRF_RECYCLING_WS_SERVER_PORT (9000), SRF_RECYCLING_WS_MAPS_DIR,\n"
               "     SRF_RECYCLING_WS_SCAN_TOPIC (scan), SRF_RECYCLING_WS_IMU_TOPIC (imu), SRF_RECYCLING_WS_CAMERA (1), SRF_RECYCLING_WS_CAMERA_SERIAL,\n"
               "     SRF_RECYCLING_WS_CAMERA_RATE (5), SRF_RECYCLING_WS_CAMERA_DEPTH_RATE (2), SRF_RECYCLING_WS_EXECUTOR_THREADS (10),\n"
               "     SRF_RECYCLING_WS_GRASP_DETECTOR (1), SRF_RECYCLING_WS_OLLAMA_URL, SRF_RECYCLING_WS_OLLAMA_MODEL,\n"
               "     SRF_RECYCLING_WS_VLA_URL (http://127.0.0.1:8765/act), SRF_RECYCLING_WS_VLM_URL (http://127.0.0.1:8766/query), SRF_RECYCLING_WS_DETECT_URL (http://127.0.0.1:8768/detect, 물체 검출기)\n";
}

}  // namespace

namespace srf_recycling_ws {

int run_engine(int argc, char** argv, const std::string& default_profile) {
  const srf::Args args(argc, argv);
  if (args.help()) {
    usage();
    return 0;
  }
  std::string profile = args.get("--profile", srf::env::get("SRF_RECYCLING_WS_PROFILE", default_profile));
  if (profile.empty()) profile = default_profile;
  if (profile != "full" && profile != "data-maker") {
    std::cerr << "[srf_recycling_ws] 모르는 profile: " << profile << " (full|data-maker)\n";
    return 2;
  }
  const bool data_maker = profile == "data-maker";
  const auto parse_names = [](const std::string& text) {
    std::set<std::string> names;
    std::istringstream stream(text);
    std::string name;
    while (std::getline(stream, name, ',')) {
      const auto begin = name.find_first_not_of(" \t\r\n");
      if (begin == std::string::npos) continue;
      const auto end = name.find_last_not_of(" \t\r\n");
      names.insert(name.substr(begin, end - begin + 1));
    }
    return names;
  };
  const auto disabled = parse_names(args.get("--disable", srf::env::get("SRF_RECYCLING_WS_DISABLE", "")));
  const auto enabled = parse_names(args.get("--enable", srf::env::get("SRF_RECYCLING_WS_ENABLE", "")));
  std::printf("[srf_recycling_ws] profile=%s disable=%s enable=%s\n", profile.c_str(),
              args.get("--disable", srf::env::get("SRF_RECYCLING_WS_DISABLE", "")).c_str(),
              args.get("--enable", srf::env::get("SRF_RECYCLING_WS_ENABLE", "")).c_str());
  // 인자 > 환경 변수 > 기본값
  std::string opencr_port;
  std::string lidar_port;
  std::string urdf_path;
  std::string maps_dir;
  std::string startup_map;
  int server_port = 9000;
  bool enable_lidar = true;
  bool enable_camera = true;
  bool enable_pi_camera = true;
  int pi_camera_width = 400;
  int pi_camera_height = 300;
  int pi_camera_fps = 15;
  bool slam = false;
  bool enable_ros2 = false;
  std::string record_path;
  std::string token;
  bool announce = true;
  std::string ros2_namespace;
  std::string scan_topic;
  std::string imu_topic;
  std::string camera_serial;
  double scan_rate = 10.0;
  double imu_rate = 50.0;
  double camera_rate = 10.0;
  double camera_depth_rate = 10.0;
  int camera_width = 424;
  int camera_height = 240;
  int camera_color_width = 424;
  int camera_color_height = 240;
  int camera_fps = 15;  // D435 color·depth 424x240 모두 6/15/30/60/90 Hz 가 있다. 발행은 color 10 Hz · depth 10 Hz
  [[maybe_unused]] int camera_quality = 70;
  int camera_color_decimation = 1;
  int camera_depth_decimation = 2;  // 424x240 → 212x120 으로 보낸다 (VLA 는 depth 를 212x120 기준 32x24 격자로 쓴다: ml/vla/data.py · tools/vla_server.py 가 큰 영상을 같은 방식으로 줄인다)
  int executor_threads = 10;
  try {
    opencr_port = args.get("--opencr", srf::env::get("OPENCR_PORT", "/dev/opencr"));
    lidar_port = args.get("--lidar", srf::env::get("LIDAR_PORT", ""));
    urdf_path = args.get("--urdf", SRF_RECYCLING_WS_URDF_PATH);
    maps_dir = args.get("--maps", srf::env::get("SRF_RECYCLING_WS_MAPS_DIR", SRF_RECYCLING_WS_MAPS_DIR));
    startup_map = args.get("--map", std::string());  // 없으면 마지막 지도 (maps/map.json)
    server_port = args.get("--port", srf::env::get("SRF_RECYCLING_WS_SERVER_PORT", 9000));
    enable_lidar = !args.flag("--no-lidar");
    enable_camera = srf::env::flag("SRF_RECYCLING_WS_CAMERA", true) && !args.flag("--no-camera");
    enable_pi_camera = srf::env::flag("SRF_RECYCLING_WS_PI_CAMERA", true) && !args.flag("--no-pi-camera");
    pi_camera_width = args.get("--pi-camera-width", pi_camera_width);
    pi_camera_height = args.get("--pi-camera-height", pi_camera_height);
    pi_camera_fps = args.get("--pi-camera-fps", pi_camera_fps);
    slam = args.flag("--slam");
    if (data_maker) {
      // 데이터 수집: 라이다·지도·SLAM 없이 주행·매니플레이터·카메라만.
      // 카메라는 --no-camera / --no-pi-camera / SRF_RECYCLING_WS_CAMERA=0 을 존중한다.
      enable_lidar = false;
      slam = false;
    }
    const auto set_local = [&](const std::string& name, bool& value) {
      if (disabled.count(name) != 0) value = false;
      if (enabled.count(name) != 0) value = true;
    };
    set_local("lidar", enable_lidar);
    set_local("camera", enable_camera);
    set_local("pi_camera", enable_pi_camera);
    set_local("slam", slam);
    enable_ros2 = srf::env::flag("SRF_RECYCLING_WS_ROS2", false) || args.flag("--ros2");
    record_path = args.get("--record", "");
    token = args.get("--token", srf::env::get("SRF_RECYCLING_WS_TOKEN", ""));
    announce = srf::env::flag("SRF_RECYCLING_WS_ANNOUNCE", true) && !args.flag("--no-announce");
    ros2_namespace = args.get("--ros2-namespace", srf::env::get("SRF_RECYCLING_WS_ROS2_NAMESPACE", ""));
    scan_topic = args.get("--scan-topic", srf::env::get("SRF_RECYCLING_WS_SCAN_TOPIC", "scan"));
    imu_topic = args.get("--imu-topic", srf::env::get("SRF_RECYCLING_WS_IMU_TOPIC", "imu"));
    camera_serial = args.get("--camera-serial", srf::env::get("SRF_RECYCLING_WS_CAMERA_SERIAL", ""));
    scan_rate = args.get("--scan-rate", scan_rate);
    imu_rate = args.get("--imu-rate", imu_rate);
    camera_rate = args.get("--camera-rate", srf::env::get("SRF_RECYCLING_WS_CAMERA_RATE", camera_rate));
    camera_depth_rate = args.get("--camera-depth-rate", srf::env::get("SRF_RECYCLING_WS_CAMERA_DEPTH_RATE", camera_depth_rate));
    camera_width = args.get("--camera-width", camera_width);
    camera_height = args.get("--camera-height", camera_height);
    camera_color_width = args.get("--camera-color-width", camera_color_width);
    camera_color_height = args.get("--camera-color-height", camera_color_height);
    camera_fps = args.get("--camera-fps", camera_fps);
    camera_quality = args.get("--camera-quality", camera_quality);
    camera_color_decimation = args.get("--camera-color-decimation", camera_color_decimation);
    camera_depth_decimation = args.get("--camera-depth-decimation", camera_depth_decimation);
    executor_threads = args.get("--executor-threads", srf::env::get("SRF_RECYCLING_WS_EXECUTOR_THREADS", executor_threads));
  } catch (const std::invalid_argument& error) {
    std::cerr << "[srf_recycling_ws] " << error.what() << "\n";
    usage();
    return 2;
  }
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "unknown argument: " << list.front() << "\n";
      usage();
      return 2;
    }
  }
  if (executor_threads < 0 || executor_threads > 64) {
    std::cerr << "[srf_recycling_ws] executor-threads는 0..64 범위여야 한다\n";
    return 2;
  }
  if (!(scan_rate > 0.0) || !(imu_rate > 0.0) ||
      (enable_camera &&
       (!(camera_rate > 0.0) || !(camera_depth_rate > 0.0) || camera_width <= 0 ||
        camera_height <= 0 || camera_color_width <= 0 || camera_color_height <= 0 || camera_fps <= 0 || camera_color_decimation <= 0 ||
        camera_depth_decimation <= 0))) {
    std::cerr << "[srf_recycling_ws] scan/imu/camera rate·해상도·decimation은 0보다 커야 한다\n";
    return 2;
  }

  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  srf::Context::Options options;
  options.name = "srf_recycling_ws";
  options.executor_threads = static_cast<std::size_t>(executor_threads);
  options.time_source = std::make_shared<srf::SystemTimeSource>();
  if (server_port > 0) {
    options.network.name = "srf_recycling_ws";
    options.network.host = "0.0.0.0";
    options.network.port = static_cast<std::uint16_t>(server_port);
    // Viz의 텔레옵은 cmd_vel로 오지만 로봇에서는 cmd_vel_teleop으로 받아야 한다.
    options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
    options.network.token = token;  // 비우면 인증 없음
    options.network.announce = announce;
    // 느린 Wi-Fi: 카메라 큰 프레임이 odom/명령을 막지 않게 조각내고 송신 버퍼를 제한한다.
    options.network.fragment_threshold = 32 * 1024;
    options.network.socket_send_buffer = 128 * 1024;
  }
  srf::Context context(options);

  // bag 녹화: 노드(Engine)보다 먼저 시작해 생성 중 latched 토픽도 담는다.
  std::unique_ptr<srf::bag::Recorder> recorder;
  if (!record_path.empty()) {
    srf::bag::RecorderOptions record_options;
    record_options.path = record_path;
    recorder = std::make_unique<srf::bag::Recorder>(std::move(record_options));
    recorder->start(context);
  }

  // ROS 2 브리지: 노드(Engine)보다 먼저 시작해 생성 중 latched 토픽(map, tf_static)도 넘긴다.
#ifdef SRF_RECYCLING_WS_WITH_ROS2
  std::unique_ptr<srf::ros2::Ros2Bridge> ros2_bridge;
  if (enable_ros2) {
    srf::ros2::Ros2BridgeOptions bridge_options;
    bridge_options.ros_namespace = ros2_namespace;
    for (auto& route : bridge_options.topics) {
      if (route.topic == "cmd_vel") {
        // 이 로봇의 SRF cmd_vel은 collision_monitor를 거친 최종 출력이다. ROS 명령은 teleop 입력으로 받는다.
        route.ros_topic = ros2_namespace + "/cmd_vel";
        route.topic = "cmd_vel_teleop";
      }
    }
    ros2_bridge = std::make_unique<srf::ros2::Ros2Bridge>(std::move(bridge_options));
    ros2_bridge->start(context);
    std::printf("[srf_recycling_ws] ROS 2 bridge: on (namespace '%s')\n", ros2_namespace.c_str());
  }
#else
  if (enable_ros2) {
    std::cerr << "[srf_recycling_ws] --ros2: ROS 2 브리지 없이 빌드됨 (SRF_RECYCLING_WS_WITH_ROS2=ON으로 빌드)\n";
    return 2;
  }
#endif

  if (const auto* peer = context.peer_network()) {
    const int port = static_cast<int>(peer->port());
    std::printf("[srf_recycling_ws] peer listen: 0.0.0.0:%d\n", port);
    const auto addresses = local_addresses();
    if (addresses.empty()) {
      std::printf("[srf_recycling_ws] peer: <pi-ip>:%d\n", port);
    } else {
      for (const auto& address : addresses) {
        std::printf("[srf_recycling_ws] peer: %s:%d\n", address.c_str(), port);
      }
    }
    std::printf("[srf_recycling_ws] Viz: --server <ip>:%d\n", port);
    std::fflush(stdout);
  }

  srf_recycling_ws::OpenCrSerial opencr(kWheelRadius, kWheelSeparation, std::move(opencr_port), 115200,
                                0.02, 0.5, -1.0, -1.0, kMaxWheel);
  std::unique_ptr<srf_recycling_ws::Lds03Device> lidar;
  if (enable_lidar) {
    lidar = std::make_unique<srf_recycling_ws::Lds03Device>(std::move(lidar_port), kLidarMountX, true,
                                                    true);
  }
  srf_recycling_ws::RealSenseCamera* camera = nullptr;
#ifdef SRF_RECYCLING_WS_HAS_REALSENSE
  std::unique_ptr<srf_recycling_ws::RealSenseDevice> camera_owner;
  if (enable_camera) {
    srf_recycling_ws::RealSenseDevice::Options camera_options;
    camera_options.serial = camera_serial;
    camera_options.width = camera_width;
    camera_options.height = camera_height;
    camera_options.color_width = camera_color_width;
    camera_options.color_height = camera_color_height;
    camera_options.fps = camera_fps;
    camera_options.jpeg_quality = camera_quality;
    camera_options.color_decimation = camera_color_decimation;
    camera_options.depth_decimation = camera_depth_decimation;
    camera_owner = std::make_unique<srf_recycling_ws::RealSenseDevice>(std::move(camera_options));
    camera = camera_owner.get();
  }
#else
  if (enable_camera) {
    std::fprintf(stderr, "[srf_recycling_ws] RealSense 없이 빌드됨 — camera를 끈다 (librealsense2 필요)\n");
    enable_camera = false;
  }
#endif

  std::unique_ptr<srf_recycling_ws::RpicamCamera> pi_camera;
  if (enable_pi_camera) {
    srf_recycling_ws::RpicamCamera::Options pi_options;
    pi_options.width = pi_camera_width;
    pi_options.height = pi_camera_height;
    pi_options.fps = pi_camera_fps;
    pi_options.command = srf::env::get("SRF_RECYCLING_WS_PI_CAMERA_COMMAND", pi_options.command);
    pi_camera = std::make_unique<srf_recycling_ws::RpicamCamera>(std::move(pi_options));
  }

  srf_recycling_ws::EngineOptions engine_options;
  engine_options.urdf_path = urdf_path;
  engine_options.maps_dir = maps_dir;
  // 영속: 스케줄 (artifacts/schedule/), 마지막 지도·위치 (maps/map.json) — 다시 켜면 그 지도·그 자리에서 이어서
  engine_options.schedule_dir =
      srf::env::get("SRF_RECYCLING_WS_SCHEDULE_DIR", (std::filesystem::path(maps_dir) / ".." / "schedule").lexically_normal().string());
  engine_options.map_state_file = (std::filesystem::path(maps_dir) / "map.json").lexically_normal().string();
  engine_options.map_restore = "map_and_pose";
  engine_options.startup_map = startup_map;
  engine_options.slam = slam;
  engine_options.enable_moveit = true;
  engine_options.enable_map = true;
  engine_options.enable_rl = true;
  engine_options.enable_arm = true;
  engine_options.enable_status = true;
  engine_options.scan_topic = scan_topic;
  engine_options.scan_frame = "base_scan";
  engine_options.scan_period = 1.0 / scan_rate;
  engine_options.imu_topic = imu_topic;
  engine_options.imu_frame = "imu_link";
  engine_options.imu_period = 1.0 / imu_rate;
  engine_options.enable_camera = enable_camera;
  engine_options.camera_period = 1.0 / camera_rate;
  engine_options.camera_depth_period = 1.0 / camera_depth_rate;
  // 실기 D435 인식: color/depth에서 물체를 찾아 pick에 넘긴다.
  // 카메라가 없거나 인식만 끄고 싶으면 SRF_RECYCLING_WS_GRASP_DETECTOR=0.
  engine_options.enable_grasp_detector = srf::env::flag("SRF_RECYCLING_WS_GRASP_DETECTOR", true);
  // 사이드카/LLM은 Pi 밖(PC/GPU 서버)에서 돌릴 수 있다.
  engine_options.llm_ollama_url =
      srf::env::get("SRF_RECYCLING_WS_OLLAMA_URL", engine_options.llm_ollama_url);
  engine_options.llm_model = srf::env::get("SRF_RECYCLING_WS_OLLAMA_MODEL", engine_options.llm_model);
  engine_options.llm_include_image = srf::env::flag("SRF_RECYCLING_WS_LLM_IMAGE", true);
  engine_options.llm_timeout = std::max(1.0, srf::env::get("SRF_RECYCLING_WS_LLM_TIMEOUT", engine_options.llm_timeout));
  engine_options.vla_url = srf::env::get("SRF_RECYCLING_WS_VLA_URL", engine_options.vla_url);
  engine_options.vlm_url = srf::env::get("SRF_RECYCLING_WS_VLM_URL", engine_options.vlm_url);
  engine_options.detect_url = srf::env::get("SRF_RECYCLING_WS_DETECT_URL", engine_options.detect_url);
  engine_options.vlm_camera = srf::env::get("SRF_RECYCLING_WS_VLM_CAMERA", engine_options.vlm_camera);  // pi | d435
  engine_options.vla_replan_steps = static_cast<std::size_t>(
      std::max(0, srf::env::get("SRF_RECYCLING_WS_VLA_REPLAN_STEPS", static_cast<int>(engine_options.vla_replan_steps))));
  if (data_maker) {
    // data-maker/engine: 엔진 라이브러리의 노드 조합만 바꾼다.
    engine_options.enable_moveit = false;
    engine_options.enable_map = false;
    engine_options.enable_nav2 = false;
    engine_options.enable_collision_monitor = false;
    engine_options.enable_rl = false;
    engine_options.enable_llm = false;
    engine_options.enable_coordinator = false;
    engine_options.enable_vla = false;
    engine_options.enable_vlm = false;
    engine_options.enable_pick = false;
    engine_options.enable_nav_behavior = false;
    engine_options.enable_ai_context = false;
    engine_options.enable_grasp_detector = false;
    engine_options.enable_resource_monitor = false;
    engine_options.enable_status = true;
    engine_options.enable_arm = true;
    engine_options.enable_camera = enable_camera;
    engine_options.enable_robot_state_publisher = true;
    engine_options.slam = false;
    engine_options.map_restore = "off";
    std::printf("[srf_recycling_ws] data-maker engine: lidar/map/nav2/moveit/AI off; base+arm+cameras on\n");
  }
  const auto set_option = [&](const std::string& name, bool& value) {
    if (disabled.count(name) != 0) value = false;
    if (enabled.count(name) != 0) value = true;
  };
  set_option("moveit", engine_options.enable_moveit);
  set_option("map", engine_options.enable_map);
  set_option("nav2", engine_options.enable_nav2);
  set_option("collision", engine_options.enable_collision_monitor);
  set_option("rl", engine_options.enable_rl);
  set_option("llm", engine_options.enable_llm);
  set_option("vlm", engine_options.enable_vlm);
  set_option("vla", engine_options.enable_vla);
  set_option("coordinator", engine_options.enable_coordinator);
  set_option("pick", engine_options.enable_pick);
  set_option("nav_behavior", engine_options.enable_nav_behavior);
  set_option("ai_context", engine_options.enable_ai_context);
  set_option("grasp_detector", engine_options.enable_grasp_detector);
  set_option("arm", engine_options.enable_arm);
  set_option("camera", engine_options.enable_camera);
  set_option("status", engine_options.enable_status);
  set_option("resource_monitor", engine_options.enable_resource_monitor);
  set_option("robot_state_publisher", engine_options.enable_robot_state_publisher);
  engine_options.slam = slam;
  engine_options.control_read_period = 0.02;
  engine_options.control_write_period = 0.02;
  engine_options.control_period = 0.01;

  srf_recycling_ws::Engine engine(context, opencr, lidar.get(), engine_options, camera, pi_camera.get());
  if (!engine.start()) {
    std::cerr << "[srf_recycling_ws] 엔진 시작 실패\n";
    return 1;
  }
  std::printf("[srf_recycling_ws] sensors: scan=%s %.1fHz, imu=%s %.1fHz\n", scan_topic.c_str(),
              scan_rate, imu_topic.c_str(), imu_rate);
  if (camera) {
    std::printf("[srf_recycling_ws] camera: color=%s %.1fHz %dx%d, depth=%s %.1fHz %dx%d\n",
                engine_options.camera_color_topic.c_str(), camera_rate,
                camera_color_width / std::max(1, camera_color_decimation),
                camera_color_height / std::max(1, camera_color_decimation),
                engine_options.camera_depth_topic.c_str(), camera_depth_rate,
                camera_width / std::max(1, camera_depth_decimation),
                camera_height / std::max(1, camera_depth_decimation));
  } else {
    std::printf("[srf_recycling_ws] camera: off\n");
  }
  std::printf("[srf_recycling_ws] pi camera: %s\n", pi_camera ? engine_options.pi_camera_topic.c_str() : "off");
  std::printf("[srf_recycling_ws] executor threads: %d\n", executor_threads);
  std::printf("[srf_recycling_ws] SLAM: %s\n", slam ? "mapping" : "idle");
  std::printf("[srf_recycling_ws] maps: %s\n", maps_dir.c_str());
  std::printf("[srf_recycling_ws] 실행. Ctrl+C로 정지한다.\n");
  std::fflush(stdout);
  constexpr auto kPeriod = std::chrono::milliseconds(10);
  auto next = std::chrono::steady_clock::now();
  while (!g_stop.load()) {
    engine.log_status();
    next += kPeriod;
    std::this_thread::sleep_until(next);
    const auto now = std::chrono::steady_clock::now();
    if (now - next > std::chrono::milliseconds(250)) {
      next = now;
    }
  }

  std::printf("[srf_recycling_ws] 정지 중...\n");
  std::fflush(stdout);
#ifdef SRF_RECYCLING_WS_WITH_ROS2
  if (ros2_bridge) {
    ros2_bridge->shutdown();  // 노드보다 먼저 멈춘다
  }
#endif
  engine.stop();
  if (recorder) {
    recorder->shutdown();  // 쌓인 것을 다 쓰고 파일을 닫는다
  }
  context.shutdown();
  std::printf("[srf_recycling_ws] 종료\n");
  return 0;
}

}  // namespace srf_recycling_ws
