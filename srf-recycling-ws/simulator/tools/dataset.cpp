// 헤드리스 학습 데이터 생성기 (VLM 미세조정용): 장면·로봇 자세·카메라 각도·팔·조명·방해 요소를 무작위로 바꿔
// 로봇 카메라 RGB를 찍고, 정답을 자동으로 붙인다.
//   - 물품: 시뮬레이터 진실값 + 물체 번호 버퍼 → 보이는 상자, 보이는 윤곽(polygon), 가림 비율, 카메라 기준 3D 위치, 자세(누움·방향)
//   - 지도 마커(map_marker: 바구니·매트·접근 자세 …): 3D 상자 투영 + 깊이 비교 → 보이는 상자·비율
//   - 지도 구역(통로·감속·셀 …): 깊이 영상을 바닥으로 되돌려 구역에 속한 픽셀 → 영역 상자·비율
//   - 카메라 내부 파라미터·자세, 장면 설정, 진실 JSON
// 출력: <out>/images/000001.png (+ depth/000001.png), <out>/labels.jsonl (한 줄에 한 장)
//   srf_recycling_ws_dataset --out /tmp/ds --count 200 --seed 1
// 질문·답(VQA) 만들기와 학습은 ml/vlm이 labels.jsonl을 읽어서 한다.
#include <QGuiApplication>
#include <QImage>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "hardwares/realsense/align_depth.hpp"
#include "hardwares/realsense/d435_depth.hpp"
#include "render/scene_renderer.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/util/args.hpp"
#include "robot/arm_ik.hpp"
#include "world/recycling_world.hpp"

using namespace srf_recycling_ws::sim;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kPiCameraFov = 62.2 * kPi / 180.0;  // Pi 카메라 V2 (IMX219) 수평 화각 (차체 앞, 정면)

std::string esc(const std::string& s) {
  std::string out;
  for (const char c : s) {
    if (c == '"' || c == '\\') out += '\\';
    if (c == '\n') {
      out += "\\n";
      continue;
    }
    out += c;
  }
  return out;
}

std::string num(double v, int digits = 4) {
  char text[48];
  std::snprintf(text, sizeof(text), "%.*f", digits, v);
  return text;
}

struct Box2 {
  int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1;
  int pixels = 0;
  void add(int x, int y) {
    x0 = std::min(x0, x);
    y0 = std::min(y0, y);
    x1 = std::max(x1, x);
    y1 = std::max(y1, y);
    ++pixels;
  }
  [[nodiscard]] bool valid() const { return pixels > 0; }
  [[nodiscard]] std::string json() const {
    return valid() ? "[" + std::to_string(x0) + "," + std::to_string(y0) + "," + std::to_string(x1 + 1) + "," +
                         std::to_string(y1 + 1) + "]"
                   : "null";
  }
};

std::string kv_json(const std::vector<srf::msgs::KeyValue>& properties) {
  std::string out = "{";
  for (std::size_t i = 0; i < properties.size(); ++i) {
    out += (i ? "," : "") + std::string("\"") + esc(properties[i].key) + "\":\"" + esc(properties[i].value) + "\"";
  }
  return out + "}";
}

// 0~1000 (엔진 vlm.cpp norm_coord · vqa.py norm_box 와 같다: 0.5 올림)
int norm(int value, int size) { return static_cast<int>(std::floor(value * 1000.0 / size + 0.5)); }

// 열린 꺾은선 Douglas-Peucker (양 끝은 남긴다)
std::vector<std::array<int, 2>> simplify(const std::vector<std::array<int, 2>>& line, double eps) {
  std::vector<bool> keep(line.size(), false);
  keep.front() = keep.back() = true;
  std::vector<std::pair<std::size_t, std::size_t>> stack{{0, line.size() - 1}};
  while (!stack.empty()) {
    const auto [a, b] = stack.back();
    stack.pop_back();
    const double ax = line[a][0], ay = line[a][1], dx = line[b][0] - ax, dy = line[b][1] - ay;
    const double len = std::max(1e-9, std::hypot(dx, dy));
    double worst = -1.0;
    std::size_t at = a;
    for (std::size_t i = a + 1; i < b; ++i) {
      const double d = std::abs(dx * (line[i][1] - ay) - dy * (line[i][0] - ax)) / len;
      if (d > worst) worst = d, at = i;
    }
    if (worst > eps) {
      keep[at] = true;
      stack.push_back({a, at});
      stack.push_back({at, b});
    }
  }
  std::vector<std::array<int, 2>> out;
  for (std::size_t i = 0; i < line.size(); ++i)
    if (keep[i]) out.push_back(line[i]);
  return out;
}

// 물체 번호 버퍼에서 id 가 보이는 픽셀의 바깥 윤곽 (원본 픽셀 [[x,y],...], 8-이웃 Moore 추적 → Douglas-Peucker eps px). 안 보이면 null.
// eps 0.75: 45° 계단 (0.71 px) 만 지우고 모양은 남긴다 (1.0 이면 캔 · 종이팩이 상자처럼 뭉개졌다)
// shortcut: 가려져 여러 조각이면 가장 큰 조각만 (YOLO-seg 라벨은 한 줄에 다각형 하나) — 조각을 다 쓰려면 ultralytics merge_multi_segment 식으로 잇는다
std::string polygon_json(const std::vector<std::int32_t>& ids, int width, const Box2& box, int id, double eps = 0.75) {
  if (!box.valid()) return "null";
  const int bw = box.x1 - box.x0 + 1, bh = box.y1 - box.y0 + 1;
  static constexpr int dx[8] = {-1, -1, 0, 1, 1, 1, 0, -1};  // W NW N NE E SE S SW (화면 기준 시계 방향)
  static constexpr int dy[8] = {0, -1, -1, -1, 0, 1, 1, 1};
  const auto hit = [&](int x, int y) {
    return x >= 0 && y >= 0 && x < bw && y < bh && ids[static_cast<std::size_t>(box.y0 + y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(box.x0 + x)] == id;
  };
  // 상자 안 8-이웃 덩어리들 중 가장 큰 것
  std::vector<int> part(static_cast<std::size_t>(bw * bh), 0);
  int parts = 0, best = 0, best_size = 0;
  std::vector<int> queue;
  for (int s = 0; s < bw * bh; ++s) {
    if (part[static_cast<std::size_t>(s)] != 0 || !hit(s % bw, s / bw)) continue;
    part[static_cast<std::size_t>(s)] = ++parts;
    queue.assign(1, s);
    for (std::size_t q = 0; q < queue.size(); ++q) {
      const int x = queue[q] % bw, y = queue[q] / bw;
      for (int d = 0; d < 8; ++d) {
        const int nx = x + dx[d], ny = y + dy[d];
        if (hit(nx, ny) && part[static_cast<std::size_t>(ny * bw + nx)] == 0) {
          part[static_cast<std::size_t>(ny * bw + nx)] = parts;
          queue.push_back(ny * bw + nx);
        }
      }
    }
    if (static_cast<int>(queue.size()) > best_size) best = parts, best_size = static_cast<int>(queue.size());
  }
  const auto in = [&](int x, int y) { return x >= 0 && y >= 0 && x < bw && y < bh && part[static_cast<std::size_t>(y * bw + x)] == best; };
  int sx = 0, sy = 0;
  while (!in(sx, sy)) sx + 1 < bw ? ++sx : (sx = 0, ++sy);  // 래스터 첫 픽셀 → 왼쪽(W)은 비었다
  std::vector<std::array<int, 2>> contour{{sx, sy}};
  int px = sx, py = sy, back = 0, second_x = -1, second_y = -1;
  for (int step = 0; step < 4 * bw * bh + 8; ++step) {
    int k = 1;
    while (k <= 8 && !in(px + dx[(back + k) % 8], py + dy[(back + k) % 8])) ++k;
    if (k > 8) break;  // 외딴 한 픽셀
    const int d = (back + k) % 8, nx = px + dx[d], ny = py + dy[d];
    if (px == sx && py == sy && nx == second_x && ny == second_y) break;  // 처음과 같은 걸음 → 한 바퀴 돌았다
    if (step == 0) second_x = nx, second_y = ny;
    const int ex = px + dx[(d + 7) % 8] - nx, ey = py + dy[(d + 7) % 8] - ny;  // 직전에 본 빈 칸 (새 점의 이웃)
    for (back = 0; back < 8 && (dx[back] != ex || dy[back] != ey); ++back) {
    }
    px = nx, py = ny;
    contour.push_back({px, py});
  }
  if (contour.size() > 1) contour.pop_back();  // 마지막은 시작점으로 돌아온 것
  std::vector<std::array<int, 2>> poly = contour;
  if (contour.size() > 3) {  // 닫힌 윤곽: 시작점과 가장 먼 점에서 둘로 나눠 줄인다
    std::size_t far = 0;
    for (std::size_t i = 1; i < contour.size(); ++i)
      if (std::hypot(contour[i][0] - sx, contour[i][1] - sy) > std::hypot(contour[far][0] - sx, contour[far][1] - sy)) far = i;
    std::vector<std::array<int, 2>> a(contour.begin(), contour.begin() + static_cast<std::ptrdiff_t>(far) + 1);
    std::vector<std::array<int, 2>> b(contour.begin() + static_cast<std::ptrdiff_t>(far), contour.end());
    b.push_back(contour.front());
    poly = simplify(a, eps);
    const auto tail = simplify(b, eps);
    poly.insert(poly.end(), tail.begin() + 1, tail.end() - 1);
  }
  std::string out = "[";
  for (std::size_t i = 0; i < poly.size(); ++i)
    out += (i ? ",[" : "[") + std::to_string(box.x0 + poly[i][0]) + "," + std::to_string(box.y0 + poly[i][1]) + "]";
  return out + "]";
}

}  // namespace

int main(int argc, char** argv) {
  if (qEnvironmentVariableIsEmpty("QT_QPA_PLATFORM")) {
    qputenv("QT_QPA_PLATFORM", "offscreen");  // 항상 헤드리스 (라벨 글씨용 폰트만 쓴다)
  }
  QGuiApplication application(argc, argv);

  std::string out_dir = "dataset";
  int count = 100;
  std::uint32_t seed = 1;
  // 카메라: d435 = 손목 RealSense color (640x360, 16:9) · picam = 차체 앞 Pi 카메라 V2 (400x300, 정면 — 회수통·박스를 멀리서 본다)
  std::string sensor = "d435";
  bool save_depth = false;
  int min_pixels = 40;  // 이보다 적게 보이면 visible=false
  const srf::Args args(argc, argv);
  const auto print_usage = [&] {
    std::printf(
          "usage: %s [--out DIR] [--count N] [--seed N] [--sensor d435|picam] [--depth]\n"
          "  --depth: D435 깊이 depth/*.png (640x360, 실기처럼 왼쪽 IR 자리) + depth_aligned/*.png (color 에 맞춤) — 16비트 mm\n"
          "          [--min-pixels N]   (항상 헤드리스)\n"
          "  출력: DIR/images/*.png, DIR/labels.jsonl (물품·지도 마커·구역 정답, 카메라)\n",
          argv[0]);
  };
  if (args.help()) {
    print_usage();
    return 0;
  }
  try {
    out_dir = args.get("--out", out_dir);
    count = args.get("--count", count);
    seed = args.get("--seed", seed);
    save_depth = args.flag("--depth");
    min_pixels = args.get("--min-pixels", min_pixels);
    sensor = args.get("--sensor", sensor);
    if (sensor != "d435" && sensor != "picam") throw std::invalid_argument("--sensor 는 d435 | picam");
    (void)args.flag("--headless");  // 항상 헤드리스다 (옵션은 호환용)
  } catch (const std::invalid_argument& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 2;
  }
  if (!args.unknown().empty() || !args.positional().empty()) {
    print_usage();
    return 2;
  }
  std::filesystem::create_directories(std::filesystem::path(out_dir) / "images");
  if (save_depth) {
    std::filesystem::create_directories(std::filesystem::path(out_dir) / "depth");
    std::filesystem::create_directories(std::filesystem::path(out_dir) / "depth_aligned");
  }

  RecyclingWorld world;
  // 회수통·태그·구역의 정답 상자는 월드 배치(진실)에서 만든다 — 지도 파일의 마커는 쓰지 않는다 (지도에는 마커가 없다)
  const srf::msgs::MapMarkers markers = world.default_markers();
  render::RobotMesh robot_mesh(SRF_RECYCLING_WS_URDF_PATH);
  robot_mesh.hide_link("end_effector_link");  // 실물 카메라와 같게

  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const auto pick = [&](double p) { return u(rng) < p; };
  // 팔 자세: 접음·위로·앞으로 내림(그리퍼가 보인다)·옆 — 조금씩 흔든다
  const std::vector<std::array<double, 5>> arm_presets{
      // recycler 가 실제로 보는 자세 (engine/nodes/recycler/recycler.cpp kSearchPose 와 lock on 의 고개 범위)
      {0.0, -1.0, 0.3, 0.7, 0.019},    // 서치: 팔을 높이 들고 앞 바닥
      {0.6, -1.0, 0.3, 0.7, 0.019},    // 서치: 왼쪽
      {-0.6, -1.0, 0.3, 0.7, 0.019},   // 서치: 오른쪽
      {0.0, -1.0, 0.3, 1.2, 0.019},    // lock on: 더 숙임 (가까운 물체)
      {0.0, -1.0, 0.3, 1.7, 0.019},    // lock on: 거의 아래 (바로 앞 물체 · 정렬)
      {0.0, -1.0, 0.3, 0.3, 0.0},      // 회수통 태그: 고개를 듦 (물체를 쥔 채)
      {0.0, 0.9, -0.6, 1.0, 0.005},    // 집는 중 (그리퍼가 화면에)
  };

  std::ofstream labels(std::filesystem::path(out_dir) / "labels.jsonl");
  const auto started = std::chrono::steady_clock::now();
  int written = 0;
  for (int sample = 0; sample < count; ++sample) {
    // 1) 장면
    SceneConfig scene;
    const double r = u(rng);
    // 모호(hold) 사례가 드물어 30%로 올린다. 부재는 vqa.py 의 무작위 대상 질문에서도 충분히 나온다.
    scene.scene = r < 0.40 ? Scene::Normal : r < 0.60 ? Scene::Multi : r < 0.87 ? Scene::Ambiguous : Scene::Absent;
    const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
    if (pick(0.7)) scene.target = kinds[static_cast<std::size_t>(rng() % 3)];
    scene.items = 1 + static_cast<int>(rng() % 10);  // 1~10 개 (드문드문 ~ 빽빽)
    scene.distractors = static_cast<int>(rng() % 4);
    scene.people = static_cast<int>(rng() % 5);
    scene.forklifts = pick(0.6) ? 1 : 0;
    scene.lying_ratio = u(rng);  // 다 서 있는 장면부터 다 누운 장면까지 (방향·굴림·찌그러짐은 물품마다 무작위)
    scene.obstacles = static_cast<int>(rng() % 4);  // 박스 0~3 개 (아무 방향)
    scene.seed = seed * 100003U + static_cast<std::uint32_t>(sample);
    world.randomize(scene);
    const int warm = 0;  // 움직이는 것이 없다
    for (int i = 0; i < warm; ++i) {
      world.step(0.05);
      world.update();
    }
    const auto items = world.items();

    // 2) 로봇 자세: 매트 접근 자세(30%) · 바구니 접근 자세(10%) — Nav 가 데려다 놓은 자리, step 샘플의 "near" —
    //    · 매트를 보는 곳(35%) · 바구니 앞(15%) · 셀 안 아무 데(10%). 물품·바구니 위에 서지 않게.
    const auto& L = world.layout();
    srf::msgs::Pose2D robot;
    bool placed = false;
    // 가까이 (35 %): recycler 가 집으러 다가간 뒤의 시점 — 물품 하나에서 0.16~0.35 m, 그쪽을 보고 팔은 그 물품으로 (아래 arm)
    const bool picam = sensor == "picam";
    const RecyclableItem* close_target = !picam && !items.empty() && u(rng) < 0.35 ? items[rng() % items.size()] : nullptr;
    for (int attempt = 0; attempt < 200 && !placed; ++attempt) {
      // 트랙 안 여러 곳: 물품을 보는 자리(45 %) · 회수통 앞(15 %) · 트랙 안 아무 데 아무 방향(40 %)
      const double v = u(rng);
      if (picam) {  // Pi 카메라 (몸 앞, 정면): 회수통 (50 %) · 박스·물품 (25 %) 을 0.3~2 m 앞에서 (±25°), 나머지는 트랙 안 아무 데
        const double w = u(rng);
        double tx = 0.0, ty = 0.0;
        bool aimed = true;
        if (w < 0.5) {
          const auto& bin = L.bins[rng() % L.bins.size()];
          tx = bin.x;
          ty = bin.y;
        } else if (w < 0.75 && (!items.empty() || !world.obstacles().empty())) {
          if (!world.obstacles().empty() && (items.empty() || u(rng) < 0.4)) {
            const auto& o = world.obstacles()[rng() % world.obstacles().size()];
            tx = o.x;
            ty = o.y;
          } else {
            const auto* item = items[rng() % items.size()];
            tx = item->pose.x;
            ty = item->pose.y;
          }
        } else {
          aimed = false;
        }
        if (aimed) {
          const double azimuth = (w < 0.5 ? kPi : u(rng) * 2 * kPi) + (w < 0.5 ? (u(rng) - 0.5) * 1.6 : 0.0);  // 회수통은 입구(서쪽) 쪽에서
          const double distance = 0.3 + u(rng) * 1.7;
          robot = {tx + distance * std::cos(azimuth), ty + distance * std::sin(azimuth), azimuth + kPi + (u(rng) - 0.5) * 0.9};
        } else {
          robot = {L.work_area.min_x + u(rng) * (L.work_area.max_x - L.work_area.min_x),
                   L.work_area.min_y + u(rng) * (L.work_area.max_y - L.work_area.min_y), u(rng) * 2 * kPi};
        }
      } else if (close_target != nullptr) {
        const double azimuth = u(rng) * 2 * kPi, distance = 0.16 + u(rng) * 0.19;
        robot.x = close_target->pose.x - distance * std::cos(azimuth);
        robot.y = close_target->pose.y - distance * std::sin(azimuth);
        robot.theta = azimuth + (u(rng) - 0.5) * 0.6;
      } else if (v < 0.15) {  // 회수통 앞 0.35~0.9 m, 회수통 쪽을 본다 (±30°)
        const auto& bin = L.bins[rng() % L.bins.size()];
        const double azimuth = kPi + (u(rng) - 0.5) * 1.4;  // 회수통 입구(서쪽) 쪽에서
        const double distance = 0.35 + u(rng) * 0.55;
        robot = {bin.x + distance * std::cos(azimuth), bin.y + distance * std::sin(azimuth), azimuth + kPi + (u(rng) - 0.5) * 1.0};
      } else if (v < 0.55 || items.empty()) {  // 트랙 안 아무 데
        robot = {L.work_area.min_x + u(rng) * (L.work_area.max_x - L.work_area.min_x),
                 L.work_area.min_y + u(rng) * (L.work_area.max_y - L.work_area.min_y), u(rng) * 2 * kPi};
      } else if (!items.empty()) {  // 물품 하나를 보는 자리: 0.2~1.2 m, 아무 방위에서, ±25°
        const auto* target = items[rng() % items.size()];
        const double azimuth = u(rng) * 2 * kPi;
        const double distance = 0.2 + u(rng) * 1.0;  // 바로 앞(집기·정렬)부터 서치 거리까지
        robot.x = target->pose.x - distance * std::cos(azimuth);
        robot.y = target->pose.y - distance * std::sin(azimuth);
        robot.theta = azimuth + (u(rng) - 0.5) * 0.9;
      } else {
        robot = {L.robot_start.x + (u(rng) - 0.5) * 0.3, L.robot_start.y + (u(rng) - 0.5) * 0.3, u(rng) * 2 * kPi};
      }
      placed = L.wall_clearance(robot.x, robot.y) > 0.20;  // 로봇 몸이 벽·기둥에 닿지 않는 자리
      for (const auto* item : items) {  // 다가간 물품은 로봇 몸 바로 앞까지 (몸 반폭 0.13 + 물품 반지름)
        const double keep = item == close_target ? 0.13 + item->diameter / 2 : item->radius + 0.2;
        placed = placed && std::hypot(item->pose.x - robot.x, item->pose.y - robot.y) > keep;
      }
      for (const auto& bin : L.bins) {
        placed = placed && std::hypot(bin.x - robot.x, bin.y - robot.y) > 0.35;
      }
      for (const auto& o : world.obstacles()) {  // 박스 위·바로 앞에 서지 않는다 (상자 가장자리에서 0.3 m)
        placed = placed && o.distance(robot.x, robot.y) > 0.30;
      }
    }
    if (!placed) continue;
    auto arm = arm_presets[static_cast<std::size_t>(rng() % arm_presets.size())];
    for (int j = 0; j < 4; ++j) arm[static_cast<std::size_t>(j)] += (u(rng) - 0.5) * 0.5;  // D435 시점이 팔 자세로 크게 달라진다 (±0.25 rad)
    if (close_target != nullptr) {
      // 다가간 물품으로 팔을: 바로 위에서 내려다봄 (정렬·집기 직전) · 옆에서 수평으로 쥐러 감 (서 있는 것) · 고개를 숙여 봄 (lock on 끝)
      const double c = std::cos(robot.theta), s = std::sin(robot.theta);
      const double dx = close_target->pose.x - robot.x, dy = close_target->pose.y - robot.y;
      const double lx = c * dx + s * dy, ly = -s * dx + c * dy;  // 물품 (로봇 기준)
      const double kind = u(rng);
      std::optional<std::array<double, 4>> q;
      for (int attempt = 0; attempt < 20 && !q; ++attempt) {
        if (kind < 0.45) {  // 위에서: 물품 위 8~22 cm, 손목 50~85°
          q = arm_ik(lx + (u(rng) - 0.5) * 0.06, ly + (u(rng) - 0.5) * 0.06, close_target->z + 0.08 + u(rng) * 0.14, 0.87 + u(rng) * 0.61);
        } else if (kind < 0.75) {  // 옆에서: 물품 앞 3~12 cm, 높이 3~12 cm, 손목 0~40°
          const double back = 0.03 + u(rng) * 0.09, bearing = std::atan2(ly, lx + 0.080);
          q = arm_ik(lx - back * std::cos(bearing), ly - back * std::sin(bearing), 0.03 + u(rng) * 0.09, u(rng) * 0.7);
        } else {  // 고개를 숙여: 찾기 자세에서 물품 쪽으로
          q = std::array<double, 4>{std::atan2(ly, lx + 0.080) + (u(rng) - 0.5) * 0.3, -1.0 + (u(rng) - 0.5) * 0.3, 0.3 + (u(rng) - 0.5) * 0.3,
                                    1.0 + u(rng) * 0.9};
        }
      }
      if (q) arm = {(*q)[0], (*q)[1], (*q)[2], (*q)[3], u(rng) < 0.7 ? 0.019 : u(rng) * 0.019};
    }
    const std::map<std::string, double> joints{{"joint1", arm[0]}, {"joint2", arm[1]}, {"joint3", arm[2]},
                                               {"joint4", arm[3]}, {"gripper_left_joint", arm[4]},
                                               {"gripper_right_joint", arm[4]}};

    // 3) 조명·잡음 무작위화
    render::Lighting lighting;
    // 조명 환경을 넓게: 어두운 방 ~ 밝은 방, 빛 방향, 따뜻한/차가운 색 (실제 방 조명이 다양하므로)
    const double dim = std::exp((u(rng) - 0.5) * 1.6);  // 0.45x ~ 2.2x (로그 균등)
    lighting.key = static_cast<float>((0.30 + u(rng) * 0.55) * std::min(dim, 1.6));
    lighting.key_direction = {-0.8 + u(rng) * 1.6, -0.8 + u(rng) * 1.6, -1.0};
    const float ambient = static_cast<float>((0.55 + u(rng) * 0.9) * dim);
    const double tint = (u(rng) - 0.5) * 0.3;  // -0.15(차가운 형광등) ~ +0.15(따뜻한 백열등)
    lighting.sky = {static_cast<float>(lighting.sky[0] * ambient * (1.0 + tint)), static_cast<float>(lighting.sky[1] * ambient),
                    static_cast<float>(lighting.sky[2] * ambient * (1.0 - tint))};
    lighting.ground = {static_cast<float>(lighting.ground[0] * ambient * (1.0 + tint)), static_cast<float>(lighting.ground[1] * ambient),
                       static_cast<float>(lighting.ground[2] * ambient * (1.0 - tint))};
    render::RenderOptions options;
    options.threads = 8;
    options.ids = true;
    options.noise = static_cast<float>(u(rng) * 0.03);
    options.vignette = static_cast<float>(u(rng) * 0.25);
    options.seed = scene.seed + 1U;  // 화소 잡음도 분할(train/val/test)마다 다르게 (--seed 가 다르면 겹치지 않는다)

    // 4) 그린다: 전체(보이는 것) + 물품만(가리지 않았을 때 넓이)
    render::Camera camera;
    camera.width = picam ? 400 : 640;
    camera.height = picam ? 300 : 360;
    camera.set_fov(picam ? kPiCameraFov : d435::kColorHorizontalFov);
    camera.world_from_optical = robot_mesh.link_pose(picam ? "pi_camera_optical_frame" : "camera_color_optical_frame", robot, joints);
    std::vector<render::Instance> scene_instances;
    world.add_render_instances(scene_instances);
    robot_mesh.add_instances(robot, joints, scene_instances);
    render::Frame frame;
    render::render(camera, scene_instances, lighting, frame, options);
    {  // 카메라 후처리 무작위화: 노출(밝기)·감마·화이트밸런스·채도·약한 흐림 (정답 좌표는 그대로)
      const double gain = std::exp((u(rng) - 0.5) * 1.2);       // 0.55x ~ 1.8x
      const double gamma = 0.8 + u(rng) * 0.5;                  // 0.8 ~ 1.3
      const double wb_r = 0.9 + u(rng) * 0.2, wb_b = 0.9 + u(rng) * 0.2;
      const double saturation = 0.75 + u(rng) * 0.45;
      const bool blur = u(rng) < 0.25;
      const std::vector<std::uint8_t> src = frame.rgb;
      const auto at = [&](int x, int y, int k) {
        return (static_cast<std::size_t>(std::clamp(y, 0, frame.height - 1)) * static_cast<std::size_t>(frame.width) +
                static_cast<std::size_t>(std::clamp(x, 0, frame.width - 1))) * 3 + static_cast<std::size_t>(k);
      };
      for (int y = 0; y < frame.height; ++y) {
        for (int x = 0; x < frame.width; ++x) {
          double c[3];
          for (int k = 0; k < 3; ++k) {
            double sum = 0.0;
            int n = 0;
            for (int dy = blur ? -1 : 0; dy <= (blur ? 1 : 0); ++dy) {
              for (int dx = blur ? -1 : 0; dx <= (blur ? 1 : 0); ++dx) {
                sum += src[at(x + dx, y + dy, k)];
                ++n;
              }
            }
            c[k] = sum / n / 255.0;
          }
          const double luma = 0.299 * c[0] + 0.587 * c[1] + 0.114 * c[2];
          const double wb[3] = {wb_r, 1.0, wb_b};
          for (int k = 0; k < 3; ++k) {
            const double v = std::pow(std::clamp((luma + (c[k] - luma) * saturation) * wb[k] * gain, 0.0, 1.0), gamma);
            frame.rgb[at(x, y, k)] = static_cast<std::uint8_t>(std::lround(v * 255.0));
          }
        }
      }
    }
    std::vector<render::Instance> item_instances;
    for (const auto* item : items) item->add_render(item_instances, world.time());
    world.add_obstacle_instances(item_instances);  // 골판지 상자도 물체다 (박스)
    render::RenderOptions alone = options;  // 같은 슈퍼샘플이어야 픽셀 수를 비교할 수 있다
    alone.noise = 0.0F;
    render::Frame isolated;
    render::render(camera, item_instances, lighting, isolated, alone);

    const std::string stem = [&] {
      char name[32];
      std::snprintf(name, sizeof(name), "%06d", written + 1);
      return std::string(name);
    }();
    QImage(frame.rgb.data(), frame.width, frame.height, frame.width * 3, QImage::Format_RGB888)
        .save(QString::fromStdString((std::filesystem::path(out_dir) / "images" / (stem + ".png")).string()));
    // 깊이 파일: D435 는 실기처럼 왼쪽 IR 자리 640x360 · 87° (depth/) + color 에 맞춘 640x360 (depth_aligned/, ROS aligned_depth_to_color 처럼).
    //   가림 판정·윤곽은 아래에서 color 자리 깊이 (frame.depth_mm) 를 그대로 쓴다. Pi 카메라는 depth 센서가 없어 예전처럼 color 자리 깊이만
    std::string depth_json;
    if (save_depth) {
      const auto save16 = [&](const std::vector<std::uint16_t>& mm, int w, int h, const char* dir) {
        QImage(reinterpret_cast<const uchar*>(mm.data()), w, h, w * 2, QImage::Format_Grayscale16)
            .save(QString::fromStdString((std::filesystem::path(out_dir) / dir / (stem + ".png")).string()));
      };
      if (picam) {
        save16(frame.depth_mm, frame.width, frame.height, "depth");
        depth_json = ",\"depth\":\"depth/" + stem + ".png\"";
      } else {
        const render::Camera depth_cam = d435::depth_camera(robot_mesh.link_pose("camera_depth_optical_frame", robot, joints));
        std::mt19937 depth_rng(options.seed);
        const auto depth_mm = d435::render_depth(depth_cam, scene_instances, lighting, options, &depth_rng);
        const render::Pose color_from_depth = camera.world_from_optical.inverse() * depth_cam.world_from_optical;
        srf_recycling_ws::CameraExtrinsics extrinsics;
        for (int a = 0; a < 3; ++a)
          for (int b = 0; b < 3; ++b) extrinsics.r[a * 3 + b] = color_from_depth.r[a][b];
        extrinsics.t[0] = color_from_depth.t.x, extrinsics.t[1] = color_from_depth.t.y, extrinsics.t[2] = color_from_depth.t.z;
        const srf_recycling_ws::CameraIntrinsics depth_k{depth_cam.width, depth_cam.height, depth_cam.fx, depth_cam.fy, depth_cam.cx, depth_cam.cy};
        const srf_recycling_ws::CameraIntrinsics color_k{camera.width, camera.height, camera.fx, camera.fy, camera.cx, camera.cy};
        save16(depth_mm, depth_cam.width, depth_cam.height, "depth");
        save16(srf_recycling_ws::align_depth_to_color(depth_mm, depth_k, color_k, extrinsics), camera.width, camera.height, "depth_aligned");
        depth_json = ",\"depth\":\"depth/" + stem + ".png\",\"depth_aligned\":\"depth_aligned/" + stem + ".png\",\"depth_camera\":{\"width\":" +
                     std::to_string(depth_cam.width) + ",\"height\":" + std::to_string(depth_cam.height) + ",\"fx\":" + num(depth_cam.fx, 3) +
                     ",\"fy\":" + num(depth_cam.fy, 3) + ",\"cx\":" + num(depth_cam.cx, 3) + ",\"cy\":" + num(depth_cam.cy, 3) +
                     ",\"color_from_depth\":{\"t\":[" + num(extrinsics.t[0], 5) + "," + num(extrinsics.t[1], 5) + "," + num(extrinsics.t[2], 5) + "],\"r\":[";
        for (int i = 0; i < 9; ++i) depth_json += (i ? "," : "") + num(extrinsics.r[i], 6);
        depth_json += "]}}";
      }
    }

    // 5) 물품 정답
    std::map<int, Box2> visible, full;
    for (int y = 0; y < frame.height; ++y) {
      for (int x = 0; x < frame.width; ++x) {
        const std::size_t i = static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width) + static_cast<std::size_t>(x);
        if (frame.ids[i] >= 0) visible[frame.ids[i]].add(x, y);
        if (isolated.ids[i] >= 0) full[isolated.ids[i]].add(x, y);
      }
    }
    const render::Pose optical_from_world = camera.world_from_optical.inverse();
    std::ostringstream line;
    line << "{\"image\":\"images/" << stem << ".png\",\"sensor\":\"" << sensor << "\"" << depth_json
         << ",\"width\":" << frame.width << ",\"height\":" << frame.height << ",\"camera\":{\"fx\":" << num(camera.fx, 3)
         << ",\"fy\":" << num(camera.fy, 3) << ",\"cx\":" << num(camera.cx, 3) << ",\"cy\":" << num(camera.cy, 3)
         << ",\"world_from_optical\":{\"t\":[" << num(camera.world_from_optical.t.x) << ","
         << num(camera.world_from_optical.t.y) << "," << num(camera.world_from_optical.t.z) << "],\"r\":[";
    for (int a = 0; a < 3; ++a)
      for (int b = 0; b < 3; ++b) line << (a + b ? "," : "") << num(camera.world_from_optical.r[a][b], 6);
    line << "]}},\"robot\":{\"x\":" << num(robot.x) << ",\"y\":" << num(robot.y) << ",\"yaw\":" << num(robot.theta)
         << ",\"arm\":[" << num(arm[0]) << "," << num(arm[1]) << "," << num(arm[2]) << "," << num(arm[3]) << ","
         << num(arm[4]) << "]},\"scene\":{\"type\":\"" << scene_name(scene.scene) << "\",\"target\":"
         << (scene.target ? "\"" + std::string(category_name(*scene.target)) + "\"" : "null")
         << ",\"seed\":" << scene.seed << ",\"people\":" << scene.people << ",\"forklifts\":" << scene.forklifts
         << ",\"light\":" << num(lighting.key, 3) << "},\"objects\":[";
    bool first = true;
    for (const auto* item : items) {
      const render::Vec3 c = optical_from_world.apply({item->pose.x, item->pose.y, item->z + item->height / 2});
      const Box2 vis = visible.count(item->id) ? visible[item->id] : Box2{};
      const Box2 all = full.count(item->id) ? full[item->id] : Box2{};
      const double ratio = all.pixels > 0 ? std::min(1.0, static_cast<double>(vis.pixels) / all.pixels) : 0.0;
      const bool truncated = all.valid() && (all.x0 == 0 || all.y0 == 0 || all.x1 == frame.width - 1 || all.y1 == frame.height - 1);
      line << (first ? "" : ",") << "{\"id\":" << item->id << ",\"category\":\"" << category_name(item->category)
           << "\",\"variant\":\"" << esc(item->variant) << "\",\"lying\":" << (item->lying ? "true" : "false")
           << ",\"world\":[" << num(item->pose.x) << "," << num(item->pose.y) << "," << num(item->z) << "],\"yaw\":"
           << num(item->pose.theta) << ",\"roll\":" << num(item->lay_roll) << ",\"camera_xyz\":[" << num(c.x) << "," << num(c.y) << "," << num(c.z)
           << "],\"distance\":" << num(std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z)) << ",\"bbox\":" << vis.json()
           << ",\"bbox_full\":" << all.json() << ",\"pixels\":" << vis.pixels << ",\"visible_ratio\":" << num(ratio, 3)
           << ",\"polygon\":" << polygon_json(frame.ids, frame.width, vis, item->id) << ",\"visible\":" << (vis.pixels >= min_pixels ? "true" : "false") << ",\"truncated\":"
           << (truncated ? "true" : "false") << "}";
      first = false;
    }

    // 5-2) 박스(박스): 이것도 검출해야 하는 물체 (category "obstacle")
    for (std::size_t n = 0; n < world.obstacles().size(); ++n) {
      const auto& o = world.obstacles()[n];
      const int id = RecyclingWorld::kObstacleIdBase + static_cast<int>(n);
      const render::Vec3 c = optical_from_world.apply({o.x, o.y, RecyclingWorld::kObstacleHeight / 2});
      const Box2 vis = visible.count(id) ? visible[id] : Box2{};
      const Box2 all = full.count(id) ? full[id] : Box2{};
      const double ratio = all.pixels > 0 ? std::min(1.0, static_cast<double>(vis.pixels) / all.pixels) : 0.0;
      const bool truncated = all.valid() && (all.x0 == 0 || all.y0 == 0 || all.x1 == frame.width - 1 || all.y1 == frame.height - 1);
      line << (first ? "" : ",") << "{\"id\":" << id << ",\"category\":\"obstacle\",\"variant\":\"obstacle/cardboard_box\",\"lying\":false"
           << ",\"world\":[" << num(o.x) << "," << num(o.y) << ",0],\"yaw\":" << num(o.yaw) << ",\"camera_xyz\":["
           << num(c.x) << "," << num(c.y) << "," << num(c.z) << "],\"distance\":" << num(std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z))
           << ",\"bbox\":" << vis.json() << ",\"bbox_full\":" << all.json() << ",\"pixels\":" << vis.pixels
           << ",\"visible_ratio\":" << num(ratio, 3) << ",\"polygon\":" << polygon_json(frame.ids, frame.width, vis, id)
           << ",\"visible\":" << (vis.pixels >= min_pixels ? "true" : "false") << ",\"truncated\":" << (truncated ? "true" : "false") << "}";
      first = false;
    }

    // 6) 지도 마커: 3D 상자 투영 + 깊이 비교 (꼭짓점 8 + 중심)
    line << "],\"markers\":[";
    first = true;
    for (const auto& m : markers.markers) {
      // 태그는 납작한 판이다: 법선(국소 x)은 얇게, 폭(y)·높이(z)는 scale.x·scale.y (정육면체로 부풀리면 bbox 가 커진다)
      const bool flat_tag = m.kind == "tag";
      const double sx = flat_tag ? 0.004 : std::max(m.scale.x, 0.06);
      const double sy = flat_tag ? m.scale.x : std::max(m.scale.y, 0.06);
      const double sz = flat_tag ? m.scale.y : std::max(m.scale.z, 0.06);
      const auto& q = m.pose.orientation;
      const double yaw = std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z));
      Box2 box;
      int seen = 0, inside = 0, samples = 0;
      for (int a = -1; a <= 1; ++a) {
        for (int b = -1; b <= 1; ++b) {
          for (int c3 = -1; c3 <= 1; c3 += 2) {
            if ((a == 0) != (b == 0)) continue;  // 꼭짓점 8 + 중심 2
            const double lx = a * sx / 2, ly = b * sy / 2;
            const render::Vec3 w{m.pose.position.x + lx * std::cos(yaw) - ly * std::sin(yaw),
                                 m.pose.position.y + lx * std::sin(yaw) + ly * std::cos(yaw),
                                 std::max(0.0, m.pose.position.z + c3 * sz / 2)};
            const render::Vec3 p = optical_from_world.apply(w);
            ++samples;
            if (p.z < 0.05) continue;
            const int px = static_cast<int>(camera.fx * p.x / p.z + camera.cx);
            const int py = static_cast<int>(camera.fy * p.y / p.z + camera.cy);
            if (px < 0 || py < 0 || px >= frame.width || py >= frame.height) continue;
            ++inside;
            box.add(px, py);
            const auto depth = frame.depth_mm[static_cast<std::size_t>(py) * static_cast<std::size_t>(frame.width) + static_cast<std::size_t>(px)];
            if (depth == 0 || depth / 1000.0 >= p.z - 0.06) ++seen;  // 앞에 가리는 것이 없다
          }
        }
      }
      line << (first ? "" : ",") << "{\"name\":\"" << esc(m.name) << "\",\"kind\":\"" << esc(m.kind)
           << "\",\"properties\":" << kv_json(m.properties) << ",\"bbox\":" << (inside > 0 ? box.json() : "null")
           << ",\"visible_ratio\":" << num(samples ? static_cast<double>(seen) / samples : 0.0, 3)
           << ",\"in_view\":" << (inside > 0 ? "true" : "false") << "}";
      first = false;
    }

    // 7) 지도 구역: 바닥 픽셀(깊이 → 월드 z≈0)이 어느 구역인가
    line << "],\"zones\":[";
    std::vector<Box2> zone_boxes(markers.zones.size());
    int floor_pixels = 0;
    for (int y = 0; y < frame.height; y += 2) {
      for (int x = 0; x < frame.width; x += 2) {
        const auto depth = frame.depth_mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(frame.width) + static_cast<std::size_t>(x)];
        if (depth == 0) continue;
        const double z = depth / 1000.0;
        const render::Vec3 w = camera.world_from_optical.apply({(x - camera.cx) * z / camera.fx, (y - camera.cy) * z / camera.fy, z});
        if (std::abs(w.z) > 0.03) continue;  // 바닥만
        ++floor_pixels;
        for (std::size_t k = 0; k < markers.zones.size(); ++k) {
          if (srf::nodes::zone_contains(markers.zones[k], w.x, w.y)) zone_boxes[k].add(x, y);
        }
      }
    }
    for (std::size_t k = 0; k < markers.zones.size(); ++k) {
      const auto& z = markers.zones[k];
      line << (k ? "," : "") << "{\"name\":\"" << esc(z.name) << "\",\"kind\":\"" << esc(z.kind) << "\",\"shape\":\""
           << z.shape << "\",\"properties\":" << kv_json(z.properties) << ",\"bbox\":" << zone_boxes[k].json()
           << ",\"floor_ratio\":" << num(floor_pixels ? static_cast<double>(zone_boxes[k].pixels) / floor_pixels : 0.0, 3)
           << "}";
    }
    line << "],\"truth\":" << world.truth_json(world.time()) << "}";
    labels << line.str() << "\n";
    ++written;
    if (written % 20 == 0 || written == count) {
      const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
      std::printf("[dataset] %d/%d (%.2f s/장)\n", written, count, elapsed / written);
      std::fflush(stdout);
    }
  }
  std::printf("[dataset] %d장 → %s/labels.jsonl\n", written, out_dir.c_str());
  return 0;
}
