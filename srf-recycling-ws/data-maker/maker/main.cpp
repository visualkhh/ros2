// data-maker: 재활용 로봇(실기/시뮬레이터)을 정해진 스텝으로 움직이며
// D435 color·depth 와 Pi camera color 를 파일로 저장한다.
//
//   srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out artifacts/data-maker
//
// 시뮬레이터에서:
//   ./build-mac/srf_recycling_ws_simulator --port 9000
//   ./build-mac/srf_recycling_ws_data_maker --robot 127.0.0.1:9000 --out /tmp/dm

#include <QApplication>
#include <QCoreApplication>
#include <QTimer>

#include <cstdio>
#include <cstdlib>
#include <exception>
#include <set>
#include <stdexcept>
#include <string>

#include "data_maker.hpp"
#include "main_window.hpp"
#include "srf/app.hpp"
#include "srf/context.hpp"
#include "srf/net/net_peer.hpp"
#include "srf/util/args.hpp"

namespace {

void print_usage(const char* program) {
  std::printf(
      "usage: %s [options]\n"
      "\n"
      "  --robot HOST[:PORT]      로봇 SRF 서버 (기본 127.0.0.1:9000, 비우면 로컬)\n"
      "  --out DIR                저장 폴더 (기본 artifacts/data-maker)\n"
      "  --session NAME           세션 폴더 이름 (비우면 session_YYYYmmdd_HHMMSS)\n"
      "  --forward-distance M     전진 거리 (기본 1.5)\n"
      "  --approach-distance M    팔 스텝 뒤 몸통 회전 전에 더 전진할 거리 (기본 0.5)\n"
      "  --forward-count N        전진 중 사진 수 (기본 5)\n"
      "  --arm-count N            팔 올리며 찍는 사진 수 (기본 5)\n"
      "  --yaw-deg DEG            좌/우 회전 각도 (기본 30)\n"
      "  --yaw-count N            좌/우 각각 사진 수 (기본 5)\n"
      "  --speed MPS              전진 속도 (기본 0.05)\n"
      "  --settle SEC             한 장 찍기 전 정지 대기 (기본 1.0)\n"
      "  --color-topic TOPIC      D435 color (기본 camera/color/image_raw)\n"
      "  --depth-topic TOPIC      D435 depth (기본 camera/depth/image_rect_raw)\n"
      "  --pi-topic TOPIC         Pi camera (기본 pi_camera/image_raw)\n"
      "  --no-pi                  Pi 카메라가 없어도 진행\n"
      "  --auto-start             창이 뜨면 바로 시작\n"
      "  --exit-when-done         끝나면 앱 종료 (CI/시뮬레이터 시험용)\n"
      "  --help                   이 도움말\n",
      program);
}

std::string server_host(const std::string& text) {
  const auto colon = text.rfind(':');
  return colon == std::string::npos ? text : text.substr(0, colon);
}

std::uint16_t server_port(const std::string& text) {
  const auto colon = text.rfind(':');
  if (colon == std::string::npos) {
    return 9000;
  }
  try {
    const int port = std::stoi(text.substr(colon + 1));
    if (port <= 0 || port > 65535) {
      throw std::invalid_argument("port");
    }
    return static_cast<std::uint16_t>(port);
  } catch (const std::exception&) {
    throw std::invalid_argument("--robot 포트가 잘못됐다: " + text);
  }
}

}  // namespace

int main(int argc, char** argv) {
  // QApplication 은 macOS 에서 -session 같은 Qt 옵션을 argv 에서 지운다.
  // 우리 인자(--session NAME 포함)를 먼저 읽고 나서 QApplication 을 만든다.
  srf_recycling_ws::datamaker::Options options;
  bool auto_start = false;
  bool exit_when_done = false;
  try {
    const srf::Args args(argc, argv, {"--no-pi", "--auto-start", "--exit-when-done", "--help"});
    if (args.help()) {
      print_usage(args.program().c_str());
      return 0;
    }

    options.robot = args.get("--robot", options.robot);
    options.output_dir = args.get("--out", options.output_dir);
    options.session = args.get("--session", options.session);
    options.forward_distance = args.get("--forward-distance", options.forward_distance);
    options.approach_distance = args.get("--approach-distance", options.approach_distance);
    options.forward_count = args.get("--forward-count", options.forward_count);
    options.arm_count = args.get("--arm-count", options.arm_count);
    options.yaw_deg = args.get("--yaw-deg", options.yaw_deg);
    options.yaw_count = args.get("--yaw-count", options.yaw_count);
    options.base_speed = args.get("--speed", options.base_speed);
    options.settle_sec = args.get("--settle", options.settle_sec);
    options.color_topic = args.get("--color-topic", options.color_topic);
    options.depth_topic = args.get("--depth-topic", options.depth_topic);
    options.pi_topic = args.get("--pi-topic", options.pi_topic);
    options.pi_required = !args.flag("--no-pi");
    options.auto_start = args.flag("--auto-start");
    options.exit_when_done = args.flag("--exit-when-done");
    if (!args.positional().empty()) {
      std::fprintf(stderr, "알 수 없는 위치 인자: %s\n", args.positional().front().c_str());
      return 2;
    }
    if (!args.unknown().empty()) {
      std::fprintf(stderr, "알 수 없는 인자: %s (--help)\n", args.unknown().front().c_str());
      return 2;
    }
    if (options.forward_count <= 0 || options.forward_distance <= 0.0 || options.arm_count <= 0 ||
        options.yaw_count <= 0) {
      std::fprintf(stderr, "사진 수와 거리는 0보다 커야 한다\n");
      return 2;
    }
    auto_start = options.auto_start;
    exit_when_done = options.exit_when_done;
  } catch (const std::exception& exception) {
    std::fprintf(stderr, "[data-maker] %s\n", exception.what());
    return 1;
  }

  QApplication application(argc, argv);
  QApplication::setApplicationName("srf_recycling_ws_data_maker");

  try {
    srf::net::PeerNetworkOptions network;
    network.name = "data_maker";
    network.rpc_timeout_sec = 3.0;
    network.fragment_threshold = 32 * 1024;
    network.socket_send_buffer = 128 * 1024;
    if (!options.robot.empty()) {
      network.add_server(server_host(options.robot), server_port(options.robot));
    }

    srf::Context::Options context_options;
    context_options.name = "data_maker";
    context_options.executor_threads = 3;
    context_options.network = std::move(network);

    srf::App app(nullptr, std::move(context_options));
    srf_recycling_ws::datamaker::DataMaker maker(app.context(), options);
    srf_recycling_ws::datamaker::MainWindow window(maker, options);
    window.show();

    QObject::connect(&maker, &srf_recycling_ws::datamaker::DataMaker::finished, &application,
                     [&application, exit_when_done](bool ok, const QString&) {
                       if (exit_when_done) {
                         QTimer::singleShot(300, &application, [ok] { QCoreApplication::exit(ok ? 0 : 1); });
                       }
                     });

    if (auto_start) {
      QTimer::singleShot(800, &window, [&window] { window.start_auto(); });
    }

    return QApplication::exec();
  } catch (const std::exception& exception) {
    std::fprintf(stderr, "[data-maker] %s\n", exception.what());
    return 1;
  }
}
