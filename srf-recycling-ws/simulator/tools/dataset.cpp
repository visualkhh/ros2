// 헤드리스 학습 데이터 생성기 (VLM 미세조정용): 장면·로봇 자세·카메라 각도·팔·조명·방해 요소를 무작위로 바꿔
// 로봇 카메라 RGB를 찍고, 정답을 자동으로 붙인다.
//   - 물품: 시뮬레이터 진실값 + 물체 번호 버퍼 → 보이는 상자, 가림 비율, 카메라 기준 3D 위치, 자세(누움·방향)
//   - 지도 마커(map_marker: 바구니·매트·접근 자세 …): 3D 상자 투영 + 깊이 비교 → 보이는 상자·비율
//   - 지도 구역(통로·감속·셀 …): 깊이 영상을 바닥으로 되돌려 구역에 속한 픽셀 → 영역 상자·비율
//   - 카메라 내부 파라미터·자세, 장면 설정, 진실 JSON
// 출력: <out>/images/000001.png (+ depth/000001.png), <out>/labels.jsonl (한 줄에 한 장)
//   srf_recycling_ws_dataset --out /tmp/ds --count 200 --seed 1
// 질문·답(VQA) 만들기와 학습은 ml/vlm이 labels.jsonl을 읽어서 한다.
// 단, VLM step 샘플("steps")은 여기서 만든다: 엔진 vlm 노드와 같은 관측 규칙 + ai::step_prompt / ai::rule_steps
//   (같은 C++ 함수 → 학습 글자 = 추론 글자). vqa.py 는 앞에 마커 맥락 한 줄만 붙인다.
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

#include "nodes/ai/step_policy.hpp"
#include "nodes/ai/vocabulary.hpp"
#include "render/scene_renderer.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/util/args.hpp"
#include "world/recycling_world.hpp"

using namespace srf_recycling_ws::sim;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kPiFov = 62.2 * kPi / 180.0;  // 라즈베리파이 카메라 V2 (IMX219) 수평 화각, 4:3 전체
constexpr double kD435Fov = 69.0 * kPi / 180.0;  // D435 color 수평 화각 (그리퍼 위 카메라, VLA 입력)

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

srf::Json step(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json done(srf::Json s, bool ok = true) {
  srf::Json out = srf::Json::object();
  out["step"] = std::move(s);
  out["ok"] = ok;
  return out;
}

// VLM step 샘플: 이 이미지에서 로봇이 처한 상황 몇 가지 → (step_prompt, rule_steps 답). 엔진 vlm 노드의 관측과 같은 규칙:
//   near = 0.35 m 안 가장 가까운 지도 마커, objects = 보이는 물품 (vqa.py visible_objects 기준), bins = 채움, holding = 쥔 것
srf::Json step_samples(const srf::msgs::MapMarkers& markers, const srf::msgs::Pose2D& robot,
                       const std::vector<const RecyclableItem*>& items, std::map<int, Box2>& visible, std::map<int, Box2>& full,
                       int width, int height, int min_pixels, std::mt19937& rng) {
  using srf_recycling_ws::ai::rule_steps;
  using srf_recycling_ws::ai::step_prompt;
  std::uniform_real_distribution<double> u(0.0, 1.0);
  std::string near;
  double best = 0.35;
  for (const auto& m : markers.markers) {
    const double d = std::hypot(m.pose.position.x - robot.x, m.pose.position.y - robot.y);
    if (d < best) {
      best = d;
      near = m.name;
    }
  }
  srf::Json objects = srf::Json::array();
  for (const auto* item : items) {
    const Box2 vis = visible.count(item->id) ? visible[item->id] : Box2{};
    const Box2 all = full.count(item->id) ? full[item->id] : Box2{};
    const double ratio = all.pixels > 0 ? std::min(1.0, static_cast<double>(vis.pixels) / all.pixels) : 0.0;
    if (vis.pixels < min_pixels || ratio < 0.3) continue;
    srf::Json o = srf::Json::object();
    o["category"] = std::string(category_name(item->category));
    o["bbox"].push(norm(vis.x0, width));
    o["bbox"].push(norm(vis.y0, height));
    o["bbox"].push(norm(vis.x1 + 1, width));
    o["bbox"].push(norm(vis.y1 + 1, height));
    objects.push(std::move(o));
  }
  const char* categories[] = {"can", "pet", "paper"};
  srf::Json bins = srf::Json::object();
  const int full_bin = u(rng) < 0.15 ? static_cast<int>(rng() % 3) : -1;
  for (int i = 0; i < 3; ++i) {
    const std::string bin = std::string("bin_") + categories[i];
    bins[bin]["capacity"] = 5;
    bins[bin]["count"] = i == full_bin ? 5 : static_cast<int>(rng() % 5);
  }
  srf::Json observation = srf::Json::object();
  observation["near"] = near;
  observation["objects"] = objects;
  observation["bins"] = bins;
  const auto sample = [&](const srf::Json& task, const srf::Json& history, const std::string& holding) {
    srf::Json obs = observation;
    obs["holding"] = holding;
    const srf::Json steps = rule_steps(task, history, obs);
    srf::Json answer = srf::Json::object();
    answer["steps"] = steps;
    srf::Json out = srf::Json::object();
    out["question"] = step_prompt(task, history, obs);
    out["answer"] = answer.dump();
    out["expect"] = steps.as_array().at(0)["step"];
    return out;
  };
  srf::Json task = step({{"task", "sort"}, {"target", u(rng) < 0.3 ? "all" : categories[rng() % 3]}});
  if (u(rng) < 0.2) task["where"] = "here";
  const srf::Json to_mat = step({{"step", "navigate"}, {"marker", "work_mat_approach"}});
  srf::Json out = srf::Json::array();
  if (near == "work_mat_approach") {
    // 매트 앞: 고르기 · 다시 보기 · 실패 뒤 다시 · 한 개 넣고 돌아온 뒤
    srf::Json history = srf::Json::array();
    history.push(done(to_mat));
    const double r = u(rng);
    if (r < 0.2) {
      history.push(done(step({{"step", "pick"}, {"category", categories[rng() % 3]}, {"bbox", srf::Json::parse("[400,500,450,560]").value()}}), false));
    } else if (r < 0.35) {
      history.push(done(step({{"step", "wait"}, {"seconds", 0.5}, {"reason", "look_again"}})));
    } else if (r < 0.5) {
      const std::string c = categories[rng() % 3];
      history.push(done(step({{"step", "pick"}, {"category", c}, {"bbox", srf::Json::parse("[400,500,450,560]").value()}})));
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      history.push(done(step({{"step", "place"}, {"bin", "bin_" + c}})));
      history.push(done(to_mat));
    }
    out.push(sample(task, history, ""));
  } else if (near.rfind("bin_", 0) == 0 && near.size() > 9) {
    // 바구니 앞: 쥐고 왔으면 넣기, 오다가 놓쳤으면 매트로
    const std::string c = near.substr(4, near.find('_', 4) - 4);
    srf::Json history = srf::Json::array();
    history.push(done(to_mat));
    history.push(done(step({{"step", "pick"}, {"category", c}, {"bbox", srf::Json::parse("[400,500,450,560]").value()}})));
    history.push(done(step({{"step", "navigate"}, {"marker", near}})));
    out.push(sample(task, history, u(rng) < 0.8 ? c : ""));
  } else {
    out.push(sample(task, srf::Json::array(), ""));  // 처음: 매트로 (where=here 면 바로 고르기)
  }
  {
    // 상태 구멍 메우기: 위 상황은 로봇 자세로 정해져 "쥔 채" 샘플이 바구니 앞에만 있었다. 실제 실행에서는 어느 자리에서든
    // (near 가 start · work_mat · none ...) 쥔 직후·이동 성공 직후·넣은 직후가 온다 → 자세와 상관없이 세 가지를 본다.
    const std::string c = categories[rng() % 3];
    srf::Json history = srf::Json::array();
    history.push(done(to_mat));
    history.push(done(step({{"step", "pick"}, {"category", c}, {"bbox", srf::Json::parse("[400,500,450,560]").value()}})));
    const double r = u(rng);
    if (r < 0.5) {  // 쥔 직후 → 바구니로 이동
      out.push(sample(task, history, c));
    } else if (r < 0.75) {  // 바구니로 이동이 성공(Nav 는 마커에서 떨어져 서기도 한다) → 넣기
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      out.push(sample(task, history, c));
    } else {  // 넣은 직후 → 다음 물체 (where=here 면 끝)
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      history.push(done(step({{"step", "place"}, {"bin", "bin_" + c}})));
      out.push(sample(task, history, ""));
    }
  }
  return out;  // press 과제는 만들지 않는다 (미로에는 호출 버튼이 없다)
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
  // 카메라 두 대를 섞어 찍는다: Pi 카메라(400x300, 4:3, 낮은 앞 시점: 물체 검출·step) + D435(424x240, 16:9, 그리퍼 위: VLA 특징 추출·집기 확인)
  double pi_ratio = 0.6;
  bool save_depth = false;
  std::string markers_path = SRF_RECYCLING_WS_MARKERS_PATH;
  int min_pixels = 40;  // 이보다 적게 보이면 visible=false
  const srf::Args args(argc, argv);
  const auto print_usage = [&] {
    std::printf(
          "usage: %s [--out DIR] [--count N] [--seed N] [--size W,H] [--depth] [--markers markers.yaml]\n"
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
    pi_ratio = args.get("--pi-ratio", pi_ratio);
    save_depth = args.flag("--depth");
    markers_path = args.get("--markers", markers_path);
    min_pixels = args.get("--min-pixels", min_pixels);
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
  if (save_depth) std::filesystem::create_directories(std::filesystem::path(out_dir) / "depth");

  RecyclingWorld world;
  srf::msgs::MapMarkers markers =
      std::filesystem::exists(markers_path) ? srf::nodes::load_markers(markers_path) : world.default_markers();
  render::RobotMesh robot_mesh(SRF_RECYCLING_WS_URDF_PATH);
  robot_mesh.hide_link("end_effector_link");  // 실물 카메라와 같게

  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const auto pick = [&](double p) { return u(rng) < p; };
  // 팔 자세: 접음·위로·앞으로 내림(그리퍼가 보인다)·옆 — 조금씩 흔든다
  const std::vector<std::array<double, 5>> arm_presets{
      {0.0, -1.75, 1.34, 0.90, 0.0},   // 접음
      {0.0, -1.0, 0.3, 0.7, 0.015},    // 위로
      {0.0, 1.3, -1.0, 0.7, 0.019},    // 앞으로 내림 (그리퍼가 화면에)
      {0.0, 0.9, -0.6, 1.0, 0.005},    // 집는 중
      {0.6, 0.4, -0.2, 0.9, 0.012},    // 옆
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
    scene.items = 2 + static_cast<int>(rng() % 6);
    scene.distractors = static_cast<int>(rng() % 4);
    scene.people = static_cast<int>(rng() % 5);
    scene.forklifts = pick(0.6) ? 1 : 0;
    scene.lying_ratio = 0.2 + u(rng) * 0.6;
    scene.seed = seed * 100003U + static_cast<std::uint32_t>(sample);
    scene.auto_supply = false;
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
    const auto marker_pose = [&](const std::string& name) -> std::optional<srf::msgs::Pose2D> {
      const auto* m = srf::nodes::find_marker(markers, name);
      if (m == nullptr) return std::nullopt;
      const auto& q = m->pose.orientation;
      return srf::msgs::Pose2D{m->pose.position.x, m->pose.position.y,
                               std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))};
    };
    for (int attempt = 0; attempt < 200 && !placed; ++attempt) {
      const double v = u(rng);
      const char* bins_approach[] = {"bin_can_approach", "bin_pet_approach", "bin_paper_approach"};
      const auto at = v < 0.10 ? marker_pose("robot_home") : v < 0.25 ? marker_pose("work_mat_approach")
                    : v < 0.35 ? marker_pose(bins_approach[rng() % 3]) : std::nullopt;
      if (at) {  // 출발·접근 자세 ± Nav 오차
        robot = {at->x + (u(rng) - 0.5) * 0.16, at->y + (u(rng) - 0.5) * 0.16, at->theta + (u(rng) - 0.5) * 0.4};
      } else if (!items.empty()) {  // 미로 안 물품 하나를 보는 자리: 0.3~0.8 m 앞, ±25°
        const auto* target = items[rng() % items.size()];
        const double azimuth = u(rng) * 2 * kPi;
        const double distance = 0.3 + u(rng) * 0.5;
        robot.x = target->pose.x - distance * std::cos(azimuth);
        robot.y = target->pose.y - distance * std::sin(azimuth);
        robot.theta = azimuth + (u(rng) - 0.5) * 0.9;
      } else {
        robot = {L.robot_start.x + (u(rng) - 0.5) * 0.3, L.robot_start.y + (u(rng) - 0.5) * 0.3, u(rng) * 2 * kPi};
      }
      placed = L.wall_clearance(robot.x, robot.y) > 0.20;  // 로봇 몸이 벽·기둥에 닿지 않는 자리
      for (const auto* item : items) {
        placed = placed && std::hypot(item->pose.x - robot.x, item->pose.y - robot.y) > item->radius + 0.2;
      }
      for (const auto& bin : L.bins) {
        placed = placed && std::hypot(bin.x - robot.x, bin.y - robot.y) > 0.35;
      }
      for (const auto& o : world.obstacles()) {  // 장애물 상자 위·바로 앞에 서지 않는다 (상자 가장자리에서 0.3 m)
        const double dx = std::max(std::abs(robot.x - o.x) - o.half_x(), 0.0), dy = std::max(std::abs(robot.y - o.y) - o.half_y(), 0.0);
        placed = placed && std::hypot(dx, dy) > 0.30;
      }
    }
    if (!placed) continue;
    auto arm = arm_presets[static_cast<std::size_t>(rng() % arm_presets.size())];
    for (int j = 0; j < 4; ++j) arm[static_cast<std::size_t>(j)] += (u(rng) - 0.5) * 0.5;  // D435 시점이 팔 자세로 크게 달라진다 (±0.25 rad)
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
    const bool use_pi = u(rng) < pi_ratio;
    render::Camera camera;
    camera.width = use_pi ? 400 : 424;
    camera.height = use_pi ? 300 : 240;
    camera.set_fov(use_pi ? kPiFov : kD435Fov);
    if (use_pi) {
      // Pi 카메라: 실물 장착 각도·높이를 정확히 모르므로 위아래 ±6° · 좌우 ±3° · 기울기 ±2° 흔들어 학습한다
      camera.world_from_optical = robot_mesh.link_pose("pi_camera_optical_frame", robot, joints) *
                                  render::Pose::axis_angle({1, 0, 0}, (u(rng) - 0.5) * 0.21) *   // 위아래 ±6°
                                  render::Pose::axis_angle({0, 1, 0}, (u(rng) - 0.5) * 0.10) *   // 좌우 ±3°
                                  render::Pose::axis_angle({0, 0, 1}, (u(rng) - 0.5) * 0.08);    // 기울기 ±2.3°
    } else {
      camera.world_from_optical = robot_mesh.link_pose("camera_color_optical_frame", robot, joints);
    }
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
    world.add_obstacle_instances(item_instances);  // 골판지 상자도 물체다 (다이나믹 벽)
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
    if (save_depth) {
      QImage(reinterpret_cast<const uchar*>(frame.depth_mm.data()), frame.width, frame.height, frame.width * 2,
             QImage::Format_Grayscale16)
          .save(QString::fromStdString((std::filesystem::path(out_dir) / "depth" / (stem + ".png")).string()));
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
    line << "{\"image\":\"images/" << stem << ".png\",\"sensor\":\"" << (use_pi ? "pi" : "d435") << "\"" << (save_depth ? ",\"depth\":\"depth/" + stem + ".png\"" : "")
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
           << num(item->pose.theta) << ",\"camera_xyz\":[" << num(c.x) << "," << num(c.y) << "," << num(c.z)
           << "],\"distance\":" << num(std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z)) << ",\"bbox\":" << vis.json()
           << ",\"bbox_full\":" << all.json() << ",\"pixels\":" << vis.pixels << ",\"visible_ratio\":" << num(ratio, 3)
           << ",\"visible\":" << (vis.pixels >= min_pixels ? "true" : "false") << ",\"truncated\":"
           << (truncated ? "true" : "false") << "}";
      first = false;
    }

    // 5-2) 장애물 상자(다이나믹 벽): 이것도 검출해야 하는 물체 (category "obstacle")
    for (std::size_t n = 0; n < world.obstacles().size(); ++n) {
      const auto& o = world.obstacles()[n];
      const int id = RecyclingWorld::kObstacleIdBase + static_cast<int>(n);
      const render::Vec3 c = optical_from_world.apply({o.x, o.y, RecyclingWorld::kObstacleHeight / 2});
      const Box2 vis = visible.count(id) ? visible[id] : Box2{};
      const Box2 all = full.count(id) ? full[id] : Box2{};
      const double ratio = all.pixels > 0 ? std::min(1.0, static_cast<double>(vis.pixels) / all.pixels) : 0.0;
      const bool truncated = all.valid() && (all.x0 == 0 || all.y0 == 0 || all.x1 == frame.width - 1 || all.y1 == frame.height - 1);
      line << (first ? "" : ",") << "{\"id\":" << id << ",\"category\":\"obstacle\",\"variant\":\"obstacle/cardboard_box\",\"lying\":false"
           << ",\"world\":[" << num(o.x) << "," << num(o.y) << ",0],\"yaw\":" << num(o.along_x ? 0.0 : kPi / 2) << ",\"camera_xyz\":["
           << num(c.x) << "," << num(c.y) << "," << num(c.z) << "],\"distance\":" << num(std::sqrt(c.x * c.x + c.y * c.y + c.z * c.z))
           << ",\"bbox\":" << vis.json() << ",\"bbox_full\":" << all.json() << ",\"pixels\":" << vis.pixels
           << ",\"visible_ratio\":" << num(ratio, 3) << ",\"visible\":" << (vis.pixels >= min_pixels ? "true" : "false")
           << ",\"truncated\":" << (truncated ? "true" : "false") << "}";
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
    line << "],\"steps\":" << step_samples(markers, robot, items, visible, full, frame.width, frame.height, min_pixels, rng).dump();
    line << ",\"truth\":" << world.truth_json(world.time()) << "}";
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
