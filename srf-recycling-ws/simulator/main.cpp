#include <algorithm>
#include <filesystem>
#include <QApplication>
#include <QEvent>
#include <QLabel>
#include <QPixmap>
#include <QTimer>

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <exception>
#include <map>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>

#include "srf/util/args.hpp"
#include "srf/util/env.hpp"
#include "srf/util/json.hpp"
#include "srf/context.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/nav2_srv.hpp"
#include "srf/node.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/simulator/runner.hpp"
#include "srf/simulator/simulator.hpp"
#include "srf/simulator/snapshot.hpp"
#include "srf/time/time.hpp"

#include "panels/arm_panel.hpp"
#include "panels/camera_panel.hpp"
#include "engine.hpp"
#include "robot/waffle_pi_arm.hpp"
#include "hardwares/lds03/simulator_lds.hpp"
#include "hardwares/opencr/simulator_opencr.hpp"
#include "hardwares/realsense/simulator_realsense.hpp"
#include "world/recycling_world.hpp"
#include "view/recycling_view.hpp"

#ifndef SRF_RECYCLING_WS_URDF_PATH
#define SRF_RECYCLING_WS_URDF_PATH "engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
#endif
#ifndef SRF_RECYCLING_WS_MAPS_DIR
#define SRF_RECYCLING_WS_MAPS_DIR "artifacts/maps"
#endif

namespace {

std::atomic<bool> g_stop{false};
void request_stop(int) { g_stop.store(true); }
// 앱 종료 요청 (macOS Cmd+Q · Dock 종료 → QEvent::Quit): 메인 루프는 exec() 가 아니라 processEvents() 라 Qt 의 quit 이 루프를 못 끝냈다
//   — 창만 사라지고 프로세스가 "응답 없음" 으로 남았다 (사용자 2026-12-13)
struct QuitFilter : QObject {
  bool eventFilter(QObject*, QEvent* event) override {
    if (event->type() == QEvent::Quit) g_stop.store(true);
    return false;
  }
};

// 재활용 월드 진실값. 시뮬레이션 스레드(listener)가 0.5초마다 만들고 메인 스레드는 복사만 한다.
struct TruthCache {
  std::mutex mutex;
  std::string json;
  srf::msgs::Path items;
  double next_time = 0.0;
  double next_log = 0.0;  // 다음 [truth] 로그 시각 (SIM_DEBUG_GRASP)
  std::map<long long, std::string> states;  // 물품 id → 마지막 상태 ([sim] 로그는 바뀔 때만)
};

// 벽시계 HH:MM:SS.mmm — 엔진 로그 (SRF_LOG_TIME) 와 같은 시계로 맞춰 본다
std::string wall_stamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  localtime_r(&t, &tm);
  char stamp[24];
  std::snprintf(stamp, sizeof stamp, "%02d:%02d:%02d.%03d", tm.tm_hour, tm.tm_min, tm.tm_sec,
                static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000));
  return stamp;
}

// 상판 빈 자리. 시뮬레이션 스레드(listener)가 갱신하고 서비스는 이 값만 읽는다.
struct DeckFreeSpot {
  std::atomic<bool> valid{false};
  std::atomic<double> x{0.05};
  std::atomic<double> y{0.0};
};

// 고정물(LDS/팔 베이스)과 이미 올려둔 payload를 피해 상판 위 빈 자리를 고른다.
// D435는 상판보다 낮아서 상판 공간을 차지하지 않는다. 로봇은 상판을 볼 수 없으므로
// 카메라 대신 로봇 모델+payload로 계산한다.
std::optional<std::pair<double, double>> find_deck_free(
    const srf::simulator::World& world,
    const srf_recycling_ws::sim::WafflePiArm& robot) {
  constexpr double kPuckRadius = 0.02;
  constexpr double kMargin = 0.015;
  constexpr double kMinArmReach = 0.09;   // 팔 베이스에서 너무 가까우면 IK 불가
  constexpr double kMaxArmReach = 0.32;
  constexpr double kLdsRadius = 0.034;    // LDS 박스 반대각
  const double robot_x = robot.pose.x;
  const double robot_y = robot.pose.y;
  const double robot_yaw = robot.pose.theta;
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  const std::array<double, 11> xs{0.05, 0.04, 0.03, 0.02, 0.01, 0.0,
                                  -0.01, -0.02, -0.03, -0.04, -0.05};
  const std::array<double, 7> ys{0.0, 0.04, -0.04, 0.08, -0.08, 0.10, -0.10};
  for (double bx : xs) {
    for (double by : ys) {
      const double arm_distance = std::hypot(bx + 0.092, by);
      if (arm_distance < kMinArmReach + kPuckRadius + kMargin ||
          arm_distance > kMaxArmReach) {
        continue;
      }
      if (std::hypot(bx + 0.024, by) < kLdsRadius + kPuckRadius + kMargin) {
        continue;
      }
      bool free = true;
      for (const auto& object : world.objects()) {
        if (!object || !object->on_robot) {
          continue;
        }
        const double dx = object->pose.x - robot_x;
        const double dy = object->pose.y - robot_y;
        const double local_x = c * dx + s * dy;
        const double local_y = -s * dx + c * dy;
        if (std::hypot(bx - local_x, by - local_y) <
            object->radius + kPuckRadius + kMargin) {
          free = false;
          break;
        }
      }
      if (free) {
        return std::make_pair(bx, by);
      }
    }
  }
  return std::nullopt;
}

}  // namespace

int main(int argc, char** argv) {
  const srf::Args args(argc, argv);
  if (args.help()) {
    std::cout << "usage: srf_recycling_ws_simulator [--port 9000] [--duration SEC] [--seed N]\n"
                 "         [--scene normal|multi|ambiguous|absent] [--target can|pet|paper] [--items N]\n"
                 "         [--lying-ratio 0~1] [--obstacles N]\n"
                 "         [--bin-capacity 5]\n"
                 "         [--camera 640x360] [--no-noise] [--slam] [--screenshot PATH] [--headless]\n"
                 "         [--camera-mount-deg 롤,피치,요]   (손목 RealSense 장착 오차 — 렌더만, 실기처럼 1~1.4°)\n"
                 "         [--speed 1.0]   (실시간 배속: 0=일시정지, 2=두 배. 창의 << | > >> 로도 바꾼다)\n"
                 "         [--map NAME | --no-map]   (기본: 마지막 지도, 없으면 recycling_facility. 지도 마커·구역·시작 위치도)\n"
                 "  재배치: recycling/reset 서비스 (String JSON {\"seed\":7,\"scene\":\"multi\",\"target\":\"can\",\"items\":5,\"obstacles\":2})\n"
                 "  진실값: recycling/truth 토픽 (String JSON, 2Hz)\n";
    return 0;
  }
  // --headless: 창 없이 돈다 (서버·CI·데이터 생성). 시뮬레이션·카메라·네트워크·토픽은 그대로라 viz web으로 본다.
  std::array<double, 3> camera_mount_deg{0.0, 0.0, 0.0};  // --camera-mount-deg 롤,피치,요 (도)
  const bool headless = args.flag("--headless");
  if (headless) {
    qputenv("QT_QPA_PLATFORM", "offscreen");
    qputenv("SRF_RECYCLING_WS_VIEW", "cpu");  // 창이 없으면 GPU 컨텍스트를 만들지 않는다
  }
  QApplication application(argc, argv);
  QuitFilter quit_filter;
  application.installEventFilter(&quit_filter);
  QObject::connect(&application, &QGuiApplication::lastWindowClosed, [] { g_stop.store(true); });  // 창을 닫으면 끝낸다

  int port = 9000;
  double duration = 0.0;
  srf_recycling_ws::sim::SceneConfig scene;
  std::uint32_t camera_width = 640;  // 실기 D435 color 640x360 (depth 도 640x360, 왼쪽 IR 자리에서 따로 그린다)
  std::uint32_t camera_height = 360;
  std::uint32_t seed = 42;
  double sim_speed = 1.0;  // --speed: 실시간 대비 배속 (0 = 일시정지)
  std::string screenshot;  // 6초 뒤 창을 저장하고 끝낸다 (문서·확인용)
  std::string map_name;  // --map 으로 정하면 그 지도, 없으면 마지막 지도 (없으면 recycling_facility), "-" = --no-map
  bool noisy = true;
  bool slam = false;
  try {
    port = args.get("--port", port);
    duration = args.get("--duration", duration);
    if (const auto text = args.value("--scene")) {
      const auto parsed = srf_recycling_ws::sim::parse_scene(*text);
      if (!parsed) {
        std::cerr << "--scene은 normal|multi|ambiguous|absent\n";
        return 2;
      }
      scene.scene = *parsed;
    }
    if (const auto text = args.value("--target")) scene.target = srf_recycling_ws::sim::parse_category(*text);
    scene.items = args.get("--items", scene.items);
    scene.lying_ratio = args.get("--lying-ratio", scene.lying_ratio);  // 누워 있을 확률 (0 = 전부 서 있다)
    scene.obstacles = args.get("--obstacles", scene.obstacles);        // 박스 수 (-1 = seed 로 1~3)
    scene.bin_capacity = args.get("--bin-capacity", scene.bin_capacity);
    if (const auto size = args.numbers("--camera", 'x')) {
      if (size->size() != 2 || (*size)[0] <= 0 || (*size)[1] <= 0) {
        std::cerr << "--camera 는 WxH (예: 640x360)\n";
        return 2;
      }
      camera_width = static_cast<std::uint32_t>((*size)[0]);
      camera_height = static_cast<std::uint32_t>((*size)[1]);
    }
    map_name = args.flag("--no-map") ? std::string("-") : args.get("--map", map_name);
    screenshot = args.get("--screenshot", screenshot);
    seed = args.get("--seed", seed);
    sim_speed = args.get("--speed", sim_speed);
    if (!(sim_speed >= 0.0)) {
      std::cerr << "--speed 는 0 이상이어야 한다 (0 = 일시정지)\n";
      return 2;
    }
    noisy = !args.flag("--no-noise");
    // 손목 RealSense 장착 오차 (렌더만, 도): 실기 카메라 각 · 롤이 모델 (URDF) 과 1 ~ 1.4° 달라 바닥 한쪽이 2 ~ 3 cm 떠 보였다 — 시뮬에서도 그렇게 (사용자 2026-12-14)
    if (const auto v = args.numbers("--camera-mount-deg"); v && v->size() == 3) camera_mount_deg = {(*v)[0], (*v)[1], (*v)[2]};
    slam = args.flag("--slam");
  } catch (const std::invalid_argument& error) {
    std::cerr << error.what() << "\n";
    return 2;
  }
  for (const auto& list : {args.unknown(), args.positional()}) {
    if (!list.empty()) {
      std::cerr << "알 수 없는 인자: " << list.front() << " (--help)\n";
      return 2;
    }
  }

  std::signal(SIGINT, request_stop);
  std::signal(SIGTERM, request_stop);

  srf::Context::Options context_options;
  context_options.name = "srf_recycling_ws_sim";
  context_options.executor_threads = 10;
  context_options.time_source = std::make_shared<srf::SimulatedTimeSource>();
  if (port > 0) {
    context_options.network.name = "srf_recycling_ws_sim";
    context_options.network.host = "0.0.0.0";
    context_options.network.port = static_cast<std::uint16_t>(port);
    context_options.network.receive_remap["cmd_vel"] = "cmd_vel_teleop";
  }
  std::unique_ptr<srf::Context> context_holder;
  try {
    context_holder = std::make_unique<srf::Context>(context_options);
  } catch (const std::exception& error) {
    std::cerr << "[srf_recycling_ws_sim] 시작 실패: " << error.what() << "\n";
    return 1;
  }
  srf::Context& context = *context_holder;
  srf::Node ui_node(context, "sim_ui");

  if (!screenshot.empty()) {
    // 창을 이미지로 저장할 때는 GPU 프레임버퍼 대신 CPU 렌더러를 쓴다 (문서·데이터와 같은 그림).
    qputenv("SRF_RECYCLING_WS_VIEW", "cpu");
  }

  scene.seed = seed;
  auto world = std::make_unique<srf_recycling_ws::sim::RecyclingWorld>();
  world->randomize(scene);
  auto robot_holder = std::make_unique<srf_recycling_ws::sim::WafflePiArm>(noisy, seed, SRF_RECYCLING_WS_URDF_PATH,
                                                                           SRF_RECYCLING_WS_SRDF_PATH);
  auto* robot_model = static_cast<srf_recycling_ws::sim::WafflePiArm*>(
      world->add(std::move(robot_holder), world->layout().robot_start));
  // MoveIt이 기본 제어자다. 패널에서 슬라이더를 움직이면 수동으로 전환된다.
  robot_model->set_manual_arm(false);

  srf::simulator::Simulator simulator(context, *world, *robot_model);

  srf_recycling_ws::sim::SimulatorOpenCr opencr(*robot_model, noisy, seed);
  srf_recycling_ws::sim::SimulatorLds lds(*robot_model, noisy, seed);
  srf_recycling_ws::sim::SimulatorRealSense camera(*robot_model, SRF_RECYCLING_WS_URDF_PATH, noisy, seed,
                                                   camera_width, camera_height);
  if (camera_mount_deg != std::array<double, 3>{0.0, 0.0, 0.0}) {
    const double k = 3.14159265358979323846 / 180.0;
    camera.set_mount_offset(srf_recycling_ws::sim::render::Pose::rpy({0.0, 0.0, 0.0}, {camera_mount_deg[0] * k, camera_mount_deg[1] * k, camera_mount_deg[2] * k}));
    std::cout << "[sim] 손목 RealSense 장착 오차 롤 " << camera_mount_deg[0] << "° · 피치 " << camera_mount_deg[1] << "° · 요 " << camera_mount_deg[2] << "°\n";
  }

  srf_recycling_ws::EngineOptions options;
  options.urdf_path = SRF_RECYCLING_WS_URDF_PATH;
  options.maps_dir = SRF_RECYCLING_WS_MAPS_DIR;
  options.gripper_mask = "detector/sim_realsense_gripper_ignore_mask.json";
  options.aim_offset = "offset/sim_vla_gripper_offset.json";
  options.detect_ignore_realsense = "detector/sim_realsense_ignore.json";
  // 영속: 스케줄 (artifacts/schedule/), 마지막 지도 (artifacts/maps/map.json).
  //   시뮬레이터는 켤 때마다 로봇이 출발점에 다시 놓이므로 지도만 이어 받고 위치는 출발 마커로 (restore=map).
  options.schedule_dir = (std::filesystem::path(SRF_RECYCLING_WS_MAPS_DIR) / ".." / "schedule").lexically_normal().string();
  options.map_state_file = (std::filesystem::path(SRF_RECYCLING_WS_MAPS_DIR) / "map.json").lexically_normal().string();
  options.map_restore = map_name == "-" ? "off" : "map";  // --no-map 이면 지도 없이
  options.startup_map = map_name == "-" ? std::string() : map_name;
  options.default_map = "recycling_facility";
  options.enable_moveit = true;
  // 맵 목록/로드/저장은 SLAM 여부와 무관하게 항상 쓸 수 있어야 한다.
  options.enable_map = true;
  options.slam = slam;
  options.enable_arm = true;
  options.enable_status = true;
  // 시뮬 카메라 화각: 엔진 기본값 (실기 D435 공장 보정값 color 70.36° · depth 89.90° × 58.63°) 그대로 — 렌더도 같은 값 (d435_depth.hpp)
  // 검출기 서버 (tools/detect_server.py): 실기 엔진과 같은 환경 변수
  options.detect_url = srf::env::get("SRF_RECYCLING_WS_DETECT_URL", options.detect_url);
  // 실기 검출에 맞춘다 (2026-12-08 실기 lock on 54번 vs 시뮬 87번): 실기는 WiFi 왕복 550 ms, lock on 중 대상을 본 장 43% (시뮬 61%),
  //   본 것 중 다른 물품 종류로 부른 장 14% (시뮬 6%) → 시뮬 검출 답을 0.55 s 늦추고 물품 30% 를 버리고 8% 를 다른 물품으로 바꾼다 (--no-noise 면 끔)
  if (noisy) {
    options.detect_min_latency = std::stod(srf::env::get("SRF_SIM_DETECT_LATENCY", "0.55"));
    options.detect_item_drop_rate = std::stod(srf::env::get("SRF_SIM_DETECT_DROP", "0.30"));
    options.detect_item_flip_rate = std::stod(srf::env::get("SRF_SIM_DETECT_FLIP", "0.08"));
  }
  options.enable_robot_state_publisher = true;
  options.enable_camera = true;
  options.wheel_radius = srf_recycling_ws::sim::WafflePiArm::kWheelRadius;
  options.wheel_separation = srf_recycling_ws::sim::WafflePiArm::kWheelSeparation;
  options.scan_topic = "scan";
  options.scan_frame = "base_scan";
  options.scan_period = 0.1;
  options.imu_topic = "imu";
  options.imu_frame = "imu_link";
  options.imu_period = 0.02;
  options.control_read_period = 0.02;
  options.control_write_period = 0.02;
  options.control_period = 0.01;

  srf_recycling_ws::Engine engine(context, opencr, &lds, options, &camera);
  // 상판 빈 자리는 시뮬레이션 스레드에서 매 스텝 계산해 두고, 서비스는 캐시만 읽는다.
  // (서비스 핸들러가 world.objects()를 직접 읽으면 시뮬레이션 스레드와 경쟁한다.)
  DeckFreeSpot deck_free;
  simulator.runner().add_listener(
      [&deck_free, robot_model](srf::simulator::World& current) {
        const auto spot = find_deck_free(current, *robot_model);
        if (spot) {
          deck_free.x.store(spot->first);
          deck_free.y.store(spot->second);
          deck_free.valid.store(true);
        } else {
          deck_free.valid.store(false);
        }
      });
  // 재활용 월드: 진실값(0.5초마다)과 재배치 서비스.
  TruthCache truth;
  simulator.runner().add_listener([&truth, &context](srf::simulator::World& current) {
    auto& recycling = static_cast<srf_recycling_ws::sim::RecyclingWorld&>(current);
    if (current.time() < truth.next_time) {
      return;
    }
    truth.next_time = current.time() + 0.5;
    srf::msgs::Path items;
    items.header = srf::msgs::Header{context.now(), "map"};  // 월드 좌표 = map 좌표 (odom 은 로봇 시작 위치가 원점이라 다르다 — "odom" 으로 내면 viz 가 map→odom 만큼 밀어서 그린다)
    for (const auto* item : recycling.items()) {
      srf::msgs::PoseStamped pose;
      pose.header = items.header;
      pose.pose.position = {item->pose.x, item->pose.y, item->z + item->height / 2.0};
      pose.pose.orientation = srf::tfmath::from_yaw(item->pose.theta);
      items.poses.push_back(pose);
    }
    std::string json = recycling.truth_json(current.time());
    // [sim] 물품 상태가 바뀔 때마다 (바닥 → 그리퍼 → 통/바닥/차체 위) 벽시계 시각과 함께 — 미션 로그와 나란히 본다
    if (const auto parsed = srf::Json::parse(json)) {
      const srf::Json& t = *parsed;
      for (const srf::Json& i : t["items"].as_array()) {
        const long long id = static_cast<long long>(i["id"].as_int());
        const std::string state = i["state"].as_string() + (i["bin"].is_string() ? "(" + i["bin"].as_string() + ")" : std::string()) +
                                  (i["dropped"].as_bool(false) ? " 떨어짐" : "");
        auto& last = truth.states[id];
        if (last == state) continue;
        std::fprintf(stderr, "%s [sim] t=%.1f %s#%lld %s → %s (%.3f,%.3f,%.3f) %s 놓은 횟수 %lld | 로봇 (%.2f,%.2f) %.0f°\n", wall_stamp().c_str(), current.time(),
                     i["category"].as_string().c_str(), id, last.empty() ? "처음" : last.c_str(), state.c_str(), i["x"].as_double(), i["y"].as_double(),
                     i["z"].as_double(), i["lying"].as_bool(false) ? "누움" : "섬", static_cast<long long>(i["releases"].as_int()), t["robot"]["x"].as_double(),
                     t["robot"]["y"].as_double(), t["robot"]["yaw"].as_double() * 57.2958);
        last = state;
      }
    }
    // 진단 (SIM_DEBUG_GRASP): 1 s 마다 진실값을 로그에 — recycler 로그 (로봇이 믿은 것) 와 시간 순서로 섞여 실제와 비교할 수 있다 (월드 = map 좌표)
    if (std::getenv("SIM_DEBUG_GRASP") != nullptr && current.time() >= truth.next_log) {
      truth.next_log = current.time() + 1.0;
      if (const auto parsed = srf::Json::parse(json)) {
        const srf::Json& t = *parsed;
        std::string line;
        char buffer[160];
        std::snprintf(buffer, sizeof buffer, "[truth] t=%.1f 로봇 (%.2f,%.2f) %.0f° |", current.time(), t["robot"]["x"].as_double(), t["robot"]["y"].as_double(),
                      t["robot"]["yaw"].as_double() * 57.2958);
        line = buffer;
        for (const srf::Json& i : t["items"].as_array()) {
          // 끝에 [누움 방향°] / [섬] — 정렬 (축 각도) 이 맞았나 recycler 로그와 비교한다
          std::snprintf(buffer, sizeof buffer, " %s#%lld %s (%.2f,%.2f,%.2f) [%s%.0f]", i["category"].as_string().c_str(), static_cast<long long>(i["id"].as_int()),
                        (i["state"].as_string() + (i["bin"].is_string() ? "(" + i["bin"].as_string() + ")" : std::string())).c_str(), i["x"].as_double(),
                        i["y"].as_double(), i["z"].as_double(), i["lying"].as_bool(false) ? "누움 " : "섬 ", i["yaw"].as_double() * 57.2958);
          line += buffer;
        }
        std::fprintf(stderr, "%s\n", line.c_str());
      }
    }
    std::lock_guard<std::mutex> lock(truth.mutex);
    truth.json = std::move(json);
    truth.items = std::move(items);
  });
  ui_node.create_service<srf::msgs::String, srf::msgs::String>(
      "recycling/reset", [&simulator, &truth, &ui_node, &context](const srf::msgs::String& request) {
        // {"seed":7,"scene":"multi","target":"can","items":5} — 빠진 값은 지금 값을 쓴다.
        const srf::Json request_json = srf::Json::parse(request.data).value_or(srf::Json::object());
        simulator.runner().post([request_json, &truth](srf::simulator::World& current) {
          auto& recycling = static_cast<srf_recycling_ws::sim::RecyclingWorld&>(current);
          auto config = recycling.scene();
          const srf::Json& r = request_json;
          if (r["seed"].is_number()) config.seed = static_cast<std::uint32_t>(r["seed"].as_int());
          if (r["scene"].is_string()) config.scene = srf_recycling_ws::sim::parse_scene(r["scene"].as_string()).value_or(config.scene);
          if (r["target"].is_string()) config.target = srf_recycling_ws::sim::parse_category(r["target"].as_string());
          config.items = static_cast<int>(r["items"].as_int(config.items));
          config.bin_capacity = static_cast<int>(r["bin_capacity"].as_int(config.bin_capacity));
          config.obstacles = static_cast<int>(r["obstacles"].as_int(config.obstacles));  // 박스 수 (-1 = seed 로 1~3개)
          recycling.randomize(config);
          // robot_home: 로봇도 출발 자리로 옮긴다 (시험마다 경기처럼 출발 칸에서 시작 — 지난 미션이 못 돌아온 자리에서 시작하면 다음 장면도 함께 망가졌다)
          if (r["robot_home"].as_bool(false) && recycling.physics() != nullptr) {
            const auto start = recycling.layout().robot_start;
            auto& physics = *recycling.physics();
            const int id = physics.body("base_footprint");
            if (id >= 0) {
              srf::simulator::Pose3D pose = physics.body_pose(id);
              pose.x = start.x;
              pose.y = start.y;
              pose.q = {std::cos(start.theta / 2.0), 0.0, 0.0, std::sin(start.theta / 2.0)};
              physics.place("base_footprint", pose);
            }
          }
          truth.next_time = 0.0;  // 다음 스텝에 진실값을 다시 만든다
        });
        if (request_json["robot_home"].as_bool(false)) {  // 옮긴 자리를 위치 추정에 알린다 (실기에서 사람이 출발 칸에 놓고 initialpose 를 주는 것과 같다)
          srf::msgs::PoseWithCovarianceStamped pose;
          pose.header = srf::msgs::Header{context.now(), "map"};
          const auto start = static_cast<srf_recycling_ws::sim::RecyclingWorld&>(simulator.world()).layout().robot_start;
          pose.pose.pose.position = srf::msgs::Point{start.x, start.y, 0.0};
          pose.pose.pose.orientation = srf::tfmath::from_yaw(start.theta);
          ui_node.publish<srf::msgs::PoseWithCovarianceStamped>("initialpose", pose);
        }
        return srf::msgs::String{R"({"ok":true})"};
      });
  ui_node.create_service<srf::msgs::String, srf::msgs::String>(
      "sim/deck_free", [&deck_free](const srf::msgs::String&) {
        if (!deck_free.valid.load()) {
          return srf::msgs::String{
              R"({"ok":false,"error":"상판에 빈 자리가 없다"})"};
        }
        srf::Json spot = srf::Json::object();
        spot["ok"] = true;
        spot["x"] = deck_free.x.load();
        spot["y"] = deck_free.y.load();
        spot["yaw"] = 0;
        return srf::msgs::String{spot.dump()};
      });
  auto* arm_panel = new srf_recycling_ws::sim::ArmPanel(*robot_model);
  auto* camera_panel = new srf_recycling_ws::sim::CameraPanel(camera);
  // 진실 화면: 카메라와 같은 장면 데이터를 그린다(GPU/CPU). 장면은 시뮬레이션 스레드가 실시간 60Hz로 복사해 둔다.
  srf_recycling_ws::sim::SharedScene shared_scene;
  // 사람이 장면을 손으로 고친다 (시뮬레이터 진실 화면에서 Ctrl+드래그 · GUI 스레드가 부르고 시뮬레이션 스레드에서 처리한다).
  // {"action":"move|lift|rotate|tip|remove|add","kind":"item|obstacle","id":3|"index":0,"x":..,"y":..,"z":..,"hold":true,"yaw":..,"category":"can"}
  shared_scene.edit = [&simulator, &truth](const std::string& text) {
    const srf::Json r = srf::Json::parse(text).value_or(srf::Json::object());
    simulator.runner().post([r, &truth](srf::simulator::World& current) {
      auto& world = static_cast<srf_recycling_ws::sim::RecyclingWorld&>(current);
      const std::string action = r["action"].as_string(), kind = r["kind"].as_string("item");
      const double x = r["x"].as_double(), y = r["y"].as_double();
      if (kind == "obstacle") {
        const int index = static_cast<int>(r["index"].as_int(-1));
        if (action == "rotate") world.rotate_obstacle(index, r["yaw"].as_double(0.0));
        else if (action == "move") world.move_obstacle(index, x, y);
        else if (action == "remove") world.remove_obstacle(index);
        else if (action == "add") world.add_obstacle(x, y, r["yaw"].as_double(0.0));
      } else {
        const int id = static_cast<int>(r["id"].as_int(0));
        if (action == "move") world.move_item(id, x, y);
        else if (action == "lift") world.lift_item(id, r["z"].as_double(), r["hold"].as_bool(true));
        else if (action == "rotate") world.rotate_item(id, r["yaw"].as_double());
        else if (action == "tip") world.tip_item(id, r["lying"].as_bool(true));
        else if (action == "remove") world.remove_item(id);
        else if (action == "add") {
          if (const auto category = srf_recycling_ws::sim::parse_category(r["category"].as_string("can"))) world.add_item(*category, x, y);
        }
      }
      truth.next_time = 0.0;  // 다음 스텝에 진실값을 다시 만든다
    });
  };
  // 같은 장면 편집을 서비스로도 (시험 스크립트가 로봇 앞에 물체를 정확히 놓는다): String JSON 위와 같은 형식
  ui_node.create_service<srf::msgs::String, srf::msgs::String>("sim/edit", [&shared_scene](const srf::msgs::String& request) {
    shared_scene.edit(request.data);
    return srf::msgs::String{R"({"ok":true})"};
  });
  simulator.runner().add_listener([&shared_scene, &camera, robot_model](srf::simulator::World& current) {
    // 장면 복사는 실시간 60Hz로 제한한다. 배속을 올려도 화면 스레드/뮤텍스가 과부하되지 않는다.
    const double wall =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    if (wall < shared_scene.next_wall) {
      return;
    }
    shared_scene.next_wall = wall + 1.0 / 60.0;
    std::vector<srf_recycling_ws::sim::render::Instance> instances;
    static_cast<srf_recycling_ws::sim::RecyclingWorld&>(current).add_render_instances(instances, true);
    const std::size_t robot_begin = instances.size();
    camera.robot_mesh().add_instances(robot_model->pose, robot_model->joint_positions(), instances);
    // truth 3D 뷰에서는 로봇 메시도 불투명하게 (아크릴/바퀴 투시 방지).
    for (std::size_t i = robot_begin; i < instances.size(); ++i) {
      instances[i].material.blend = srf_recycling_ws::sim::render::Blend::Opaque;
      instances[i].material.opacity = 1.0F;
    }
    std::lock_guard<std::mutex> lock(shared_scene.mutex);
    shared_scene.instances = std::move(instances);
  });
  auto* camera_view = new QLabel;
  camera_view->setMinimumSize(800, 600);
  camera_view->setAlignment(Qt::AlignCenter);
  camera_view->setStyleSheet("background:#000;color:#ddd;");
  auto* camera_timer = new QTimer(camera_view);
  camera_timer->setInterval(50);
  QObject::connect(camera_timer, &QTimer::timeout, camera_view, [&camera, camera_view] {
    if (const auto frame = camera.snapshot_color()) {
      if (frame->encoding == "rgb8" && frame->width > 0 && frame->height > 0) {
        const QImage source(reinterpret_cast<const uchar*>(frame->data.data()),
                            static_cast<int>(frame->width), static_cast<int>(frame->height),
                            static_cast<int>(frame->step), QImage::Format_RGB888);
        camera_view->setPixmap(QPixmap::fromImage(source.copy()).scaled(
            camera_view->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
      }
    }
  });
  camera_timer->start();

  std::atomic<double> target_speed{sim_speed};
  srf_recycling_ws::sim::RecyclingWindow window(shared_scene, simulator.snapshots(), ui_node, "cmd_vel_teleop",
                                                {camera_panel, arm_panel}, camera_view,
                                                [&simulator, &target_speed](double speed) {
                                                  target_speed.store(speed);
                                                  simulator.runner().set_speed(speed);
                                                },
                                                sim_speed);
  if (!headless) {
    // 켜질 때 포커스를 가져가지 않는다 — 터미널에 치던 스페이스가 시뮬 창으로 가 일시정지 (Space) 가 걸렸다 (2026-12-09)
    window.setAttribute(Qt::WA_ShowWithoutActivating);
    window.show();
  }
  simulator.start();
  simulator.runner().set_speed(sim_speed);
  if (!engine.start()) {
    std::cerr << "[srf_recycling_ws_sim] 로봇 시작 실패\n";
    simulator.stop();
    return 1;
  }
  // 지도: map_catalog 가 켜질 때 불러온다 (--map > 마지막 지도(maps/map.json) > recycling_facility).
  //   --slam 이면 지도를 새로 만든다 (이어 받지 않는다).
  //   지도에는 마커가 없다 → 출발 자세는 시뮬레이터가 아는 진짜 출발 자리로 initialpose (실기에서 사람이 2D Pose Estimate 를 찍는 것과 같다).
  //   지도를 불러온 뒤에 받도록 조금 기다렸다 보낸다.
  std::thread initial_pose([&ui_node, &context, start = world->layout().robot_start, slam] {
    if (slam) return;
    std::this_thread::sleep_for(std::chrono::seconds(3));
    srf::msgs::PoseWithCovarianceStamped pose;
    pose.header = srf::msgs::Header{context.now(), "map"};
    pose.pose.pose.position = srf::msgs::Point{start.x, start.y, 0.0};
    pose.pose.pose.orientation = srf::tfmath::from_yaw(start.theta);
    ui_node.publish<srf::msgs::PoseWithCovarianceStamped>("initialpose", pose);
    std::printf("[srf_recycling_ws_sim] initialpose = 출발 자리 (%.2f, %.2f, %.0f°)\n", start.x, start.y, start.theta * 180.0 / 3.141592653589793);
  });
  initial_pose.detach();
  std::printf("[srf_recycling_ws_sim] noise: body[%s] opencr[%s] lds[%s] camera[%s]\n",
              robot_model->noise_summary().c_str(), opencr.noise_summary().c_str(),
              lds.noise_summary().c_str(), camera.noise_summary().c_str());
  std::printf("[srf_recycling_ws_sim] world: recycling scene=%s target=%s items=%d seed=%u camera=%ux%u port=%d\n",
              srf_recycling_ws::sim::scene_name(scene.scene),
              scene.target ? srf_recycling_ws::sim::category_name(*scene.target) : "all", scene.items, seed,
              camera_width, camera_height, port);
  std::printf("[srf_recycling_ws_sim] 실행. Ctrl+C로 정지한다.\n");
  std::fflush(stdout);

  const auto start_time = std::chrono::steady_clock::now();
  auto last_sim_status = std::chrono::steady_clock::now();
  auto last_objects = last_sim_status;
  auto last_status_wall = last_sim_status;
  auto last_governor = start_time;
  std::uint64_t last_missed = engine.sensor_missed() + engine.control_missed();
  double effective_speed = sim_speed;
  double last_target_speed = sim_speed;
  double last_status_time = 0.0;
  while (!g_stop.load()) {
    application.processEvents();
    engine.log_status();
    const auto now = std::chrono::steady_clock::now();
    // 속도 governor: 목표 배속을 그대로 따르되, 센서/제어가 주기를 놓치거나 SLAM 스캔이
    // 밀리면(scan_lag) 실제 배속을 낮춘다. 시뮬레이션 시간 기준 동작(odom/localization)을
    // 1×와 같게 유지하는 것이 목적이다.
    if (now - last_governor >= std::chrono::milliseconds(500)) {
      last_governor = now;
      const double target = target_speed.load();
      if (std::abs(target - last_target_speed) > 1e-3) {
        last_target_speed = target;
        effective_speed = target;  // 사용자가 바꾼 목표는 먼저 반영하고, 뒤처지면 아래에서 낮춘다
      }
      const std::uint64_t missed = engine.sensor_missed() + engine.control_missed();
      const std::uint64_t missed_delta = missed - last_missed;
      last_missed = missed;
      const double lag = engine.slam_lag();
      if (target <= 0.0) {
        effective_speed = 0.0;
      } else {
        const bool behind = missed_delta > 4 || lag > 0.5;
        if (behind) {
          effective_speed = std::max(0.125, std::min(effective_speed, target) * 0.85);
        } else if (missed_delta == 0 && lag < 0.2) {
          effective_speed = std::min(target, std::max(effective_speed, 0.125) * 1.15);
        }
      }
      if (std::abs(effective_speed - simulator.runner().speed()) > 1e-3) {
        simulator.runner().set_speed(effective_speed);
        std::printf("[srf_recycling_ws_sim] governor: target=%.2fx effective=%.2fx missed+=%llu lag=%.2fs\n",
                    target, effective_speed, static_cast<unsigned long long>(missed_delta), lag);
        std::fflush(stdout);
      }
    }
    if (now - last_objects >= std::chrono::milliseconds(250)) {
      last_objects = now;
      srf::msgs::Path path;
      std::string truth_json;
      {
        std::lock_guard<std::mutex> lock(truth.mutex);
        path = truth.items;
        truth_json = truth.json;
      }
      if (!truth_json.empty()) {
        ui_node.publish<srf::msgs::String>("recycling/truth", srf::msgs::String{std::move(truth_json)});
      }
      ui_node.publish<srf::msgs::Path>("sim_graspable", std::move(path));
    }
    if (now - last_sim_status >= std::chrono::seconds(2)) {
      last_sim_status = now;
      if (auto snapshot = simulator.snapshots().latest()) {
        const double wall = std::chrono::duration<double>(now - last_status_wall).count();
        last_status_wall = now;
        const double real = wall > 0.0 ? (snapshot->time - last_status_time) / wall : 0.0;
        last_status_time = snapshot->time;
        std::printf("[srf_recycling_ws_sim] t=%.1fs speed=%.2fx real=%.2fx pose=%.2f,%.2f,%.1f° cmd=%.2f,%.2f\n",
                    snapshot->time, simulator.runner().speed(), real, snapshot->robot_pose.x, snapshot->robot_pose.y,
                    snapshot->robot_pose.theta * 180.0 / 3.141592653589793,
                    snapshot->command.linear.x, snapshot->command.angular.z);
        std::fflush(stdout);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if (!screenshot.empty() &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() >= 6.0) {
      window.grab().save(QString::fromStdString(screenshot));
      std::printf("[srf_recycling_ws_sim] screenshot → %s\n", screenshot.c_str());
      break;
    }
    if (duration > 0.0 &&
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count() >=
            duration) {
      break;
    }
  }

  std::printf("[srf_recycling_ws_sim] 정지 중...\n");
  std::fflush(stdout);
  window.close();  // 먼저 창을 닫는다 — 아래 정지 동안은 이벤트를 안 돌려 창이 "응답 없음" 으로 보였다
  application.processEvents();
  engine.stop();
  simulator.stop();
  context.shutdown();
  std::printf("[srf_recycling_ws_sim] 종료\n");
  return 0;
}
