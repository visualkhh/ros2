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
class FrontierExplorer;
class MapCatalog;
class MapMarker;
class MapSaver;
class MapServer;
class RobotStatePublisher;
class TwistMux;
class VelocitySmoother;
class CollisionMonitor;
}
namespace srf::moveit {
class MoveGroup;
}
namespace srf::nodes::nav2 {
class BehaviorServer;
class BtNavigator;
class ControllerServer;
class Costmap2DROS;
class PlannerServer;
}

namespace srf_recycling_ws {

class OpenCrDevice;
class LdsDevice;
class RealSenseCamera;
class OpenCrControl;
class OpenCrImu;
class Lds03Sensor;
class RealSenseSensor;
class RobotStatus;
class Llm;
class Coordinator;
class PromptInput;
class VlaNode;
class VlmNode;
class PickPlaceNode;
class NavBehaviorNode;
class GraspDetectorNode;
class AiContextNode;

struct EngineOptions {
  std::string urdf_path;
  std::string maps_dir;
  bool slam = false;
  bool enable_moveit = true;
  bool enable_map = true;
  bool enable_rl = true;
  bool enable_arm = true;
  bool enable_status = true;
  bool enable_robot_state_publisher = true;
  bool enable_camera = true;
  bool enable_llm = true;
  // prompt_input + coordinator (사람 지시 → 여러 노드를 불러 계획·실행)
  bool enable_coordinator = true;
  // llm 노드가 직접 호출하는 Ollama 서버. 원격 서버는 SRF_RECYCLING_WS_OLLAMA_URL로 덮어쓴다.
  std::string llm_ollama_url = "http://127.0.0.1:11434";
  std::string llm_model = "gemma3:12b";
  // llm: Ollama가 intent를 결정(규칙은 실패/unsupported fallback)
  // hybrid: Ollama 호출 + 알려진 규칙 명령은 규칙 결과 우선
  // rule: 규칙 우선, 규칙에 없을 때만 Ollama
  std::string llm_mode = "llm";
  // LLM 라우터 프롬프트에도 최신 color 이미지를 포함할지.
  bool llm_include_image = true;
  double llm_timeout = 30.0;
  bool enable_vla = true;
  bool enable_vlm = true;
  bool enable_pick = true;
  bool enable_nav_behavior = true;
  // 실기 D435 color/depth에서 물체를 찾아 pick_objects_topic으로 발행한다.
  // 시뮬레이터는 자체 world publisher가 있으므로 false로 둔다.
  bool enable_grasp_detector = false;
  // LLM/VLA/VLM이 행동 전에 참고할 현재 상태 스냅샷 (RobotStatus의 canonical 토픽 조합).
  bool enable_ai_context = true;
  std::string vla_url = "http://127.0.0.1:8765/act";  // ml/vla/serve.py
  std::string vlm_url = "http://127.0.0.1:8766/query";  // ml/vlm/serve.py
  std::string vla_model = "srf-recycling-vla";
  std::string vlm_model = "SmolVLM2-256M (ml/vlm 미세조정)";
  std::string pick_objects_topic = "sim_graspable";
  std::string pick_grasp_info_topic = "grasp_info";
  std::string nav_costmap_topic = "global_costmap/costmap";
  std::string nav_scan_topic = "scan";
  double vla_period = 0.25;
  double vla_timeout = 120.0;
  // 0이면 한 청크(8 스텝)를 끝까지 실행. >0이면 N스텝마다 최신 관측으로 재계획.
  std::size_t vla_replan_steps = 4;
  double vlm_timeout = 60.0;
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
  // 픽셀 → 3D (vlm/select). 실기 D435 기본, 시뮬레이터는 렌더 화각을 넣는다.
  double camera_color_hfov_deg = 69.0;
  double camera_depth_hfov_deg = 87.0;
  double camera_depth_vfov_deg = 58.0;
  double camera_period = 0.2;        // color 5Hz
  double camera_depth_period = 0.5;  // depth 2Hz (160x120)
  double control_read_period = 0.02;
  double control_write_period = 0.02;
  double control_period = 0.01;
};

// 실기/시뮬레이터 공통 엔진.
// 외부에서 Hardware(OpenCR/LDS/RealSense)를 주입하면
// Control/Sensor/nav2/MoveIt/로봇 상태를 조립한다.
class Engine {
 public:
  Engine(srf::Context& context, OpenCrDevice& opencr, LdsDevice* lidar,
         EngineOptions options, RealSenseCamera* camera = nullptr);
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

  [[nodiscard]] OpenCrDevice& opencr() { return opencr_; }
  [[nodiscard]] LdsDevice* lidar() { return lidar_; }

 private:
  void publish_ai_info();

  srf::Context& context_;
  OpenCrDevice& opencr_;
  LdsDevice* lidar_;
  RealSenseCamera* camera_;
  EngineOptions options_;
  std::string urdf_;

  std::unique_ptr<OpenCrControl> control_;
  std::unique_ptr<OpenCrImu> imu_;
  std::unique_ptr<Lds03Sensor> lds_sensor_;
  std::unique_ptr<RealSenseSensor> camera_sensor_;
  std::unique_ptr<RobotStatus> status_;
  std::unique_ptr<Llm> llm_;
  std::unique_ptr<Coordinator> coordinator_;
  std::unique_ptr<PromptInput> prompt_input_;
  std::unique_ptr<VlaNode> vla_;
  std::unique_ptr<VlmNode> vlm_;
  std::unique_ptr<PickPlaceNode> pick_;
  std::unique_ptr<NavBehaviorNode> nav_behavior_;
  std::unique_ptr<GraspDetectorNode> grasp_detector_;
  std::unique_ptr<AiContextNode> ai_context_;
  std::unique_ptr<srf::sensor::SensorManager> sensors_;
  std::unique_ptr<srf::control::ControlManager> controls_;
  std::unique_ptr<srf::control::ControllerManager> controller_manager_;
  std::unique_ptr<srf::nodes::Ekf> ekf_;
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
  std::unique_ptr<srf::nodes::VelocitySmoother> smoother_;
  std::unique_ptr<srf::nodes::CollisionMonitor> collision_;

  bool started_ = false;
  std::chrono::steady_clock::time_point last_status_{};
};

}  // namespace srf_recycling_ws
