#pragma once

// 재활용 선별장 월드 (24 × 14 m 실내).
//   구역: 로봇 분리수거 셀(미션: 작업 매트 + 종류별 수거 바구니) · 보행자 통로 · 지게차 통로 · 하역장(셔터·마대·팔레트)
//         · 선별 컨베이어 라인(움직이는 벨트·작업자) · 압축 베일 적재장 · 압축기 · 대형 수거함 구역 · 사무실
//   움직이는 것: 걷는 작업자, 지게차, 컨베이어 위 물품 — 라이다·카메라에 보인다 (장애물 시험).
//   미션 물품(캔·페트·종이, 불확실·비대상)은 작업 매트 안 임의 위치·방향 (시드 재현).
//   진실 판정: 물품마다 어디 있는지(작업 영역·들림·어느 바구니·바닥), 낙하 기록.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <optional>
#include <random>
#include <string>
#include <set>
#include <vector>

#include "render/scene_renderer.hpp"
#include "srf/simulator/world.hpp"

namespace srf_recycling_ws::sim {

// 미션 분류: 캔·페트·종이가 대상. Unknown = 분류가 불확실한 복합 재질, Other = 대상이 아닌 것(유리·비닐·스티로폼).
enum class Category { Can, Pet, Paper, Unknown, Other };
enum class Scene { Normal, Multi, Ambiguous, Absent };

const char* category_name(Category category);  // "can" | "pet" | "paper" | "unknown" | "other"
std::optional<Category> parse_category(const std::string& text);
const char* scene_name(Scene scene);
std::optional<Scene> parse_scene(const std::string& text);

struct Rect {
  double min_x = 0.0;
  double min_y = 0.0;
  double max_x = 0.0;
  double max_y = 0.0;
  [[nodiscard]] bool contains(double x, double y, double margin = 0.0) const {
    return x >= min_x + margin && x <= max_x - margin && y >= min_y + margin && y <= max_y - margin;
  }
  [[nodiscard]] double center_x() const { return (min_x + max_x) / 2; }
  [[nodiscard]] double center_y() const { return (min_y + max_y) / 2; }
};

// 호출 버튼 (작업자 부르기): 로봇이 그리퍼로 위에서 눌러 "리필(물품 공급)" · "바구니 비우기"를 요청한다.
// 디지털 트윈이 아니라 실물에도 있는 버튼이라, 로봇이 직접 가서 누른다 (VLA 가 배운다).
struct CallButtonSpec {
  std::string name;    // 지도 마커 이름
  std::string action;  // supply | empty
  double x = 0.0;
  double y = 0.0;
  render::Color color{0.2F, 0.8F, 0.3F};
};

struct BinSpec {
  Category category = Category::Can;
  double x = 0.0;  // 안쪽 중심
  double y = 0.0;
  double inner_x = 0.1888;  // 안쪽 깊이 (실측 바깥 195 mm − 벽 3.1 mm × 2)
  double inner_y = 0.2388;  // 안쪽 폭 (실측 바깥 245 mm − 벽 3.1 mm × 2)
  double height = 0.16;     // 실측 높이 160 mm
  double wall = 0.0031;     // 실측 벽 두께 3.1 mm
  std::string texture;   // 바깥 면 (라벨)
  render::Color color{0.8F, 0.2F, 0.2F};
  double lip = 0.025;       // 입구(앞) 턱 높이 25 mm
  [[nodiscard]] Rect inner() const { return {x - inner_x / 2, y - inner_y / 2, x + inner_x / 2, y + inner_y / 2}; }
};

// 폐쇄형 분리수거 미로의 벽판 하나 (중심선 양 끝점, m).
struct WallSeg {
  double x0 = 0.0, y0 = 0.0, x1 = 0.0, y1 = 0.0;
};

// 수거함에 붙이는 AprilTag (tag36h11). 텍스처는 simulator/assets/photos/apriltag-36h11/tag<id>.png
struct TagSpec {
  int id = 0;
  double x = 0.0, y = 0.0, z = 0.0;
  double yaw = 0.0;      // 태그가 바라보는 방향 (법선)
  double size = 0.10;    // 흰 여백까지 한 변
};

// 미션 배치: 프로젝트 3 폐쇄형 분리수거 미로 (2.4 x 2.0 m, 원점은 테이프 외곽 왼쪽 아래).
// 바깥 벽 12장 + 안쪽 칸막이 2장(I1·I2) + 기둥 14개. 출발 구역에서 +X 로 출발하고, 동쪽 벽 앞에 캔·페트·종이 수거함 3개.
struct RecyclingLayout {
  double hall_x = 2.4;
  double hall_y = 2.0;
  double wall_height = 0.30;   // 벽판 높이 (가정 — 실제 판 높이를 알면 바꾼다)
  double wall_thickness = 0.012;
  double pillar_size = 0.04;
  Rect robot_cell{0.10, 0.10, 0.75, 0.90};  // 출발 구역 (연두색 바닥)
  Rect work_area{0.12, 0.12, 2.05, 1.88};   // 분리수거 물품이 흩뿌려지는 미로 안쪽 (출발 구역·벽 주변은 place_items 가 뺀다)
  srf::msgs::Pose2D robot_start{0.55, 0.55, 0.0};
  srf::msgs::Pose2D work_approach{1.10, 0.55, 0.0};  // 물품 찾으러 가는 첫 자리. 출발 자리(robot_home 0.55,0.55)와 0.35 m 넘게 떨어져야 "근처 마커"가 둘로 헷갈리지 않는다
  std::vector<WallSeg> walls{
      {0.075, 0.05, 0.82, 0.05}, {0.82, 0.05, 1.575, 0.05}, {1.575, 0.05, 2.325, 0.05},      // 남 S1~S3
      {0.075, 1.95, 0.82, 1.95}, {0.82, 1.95, 1.575, 1.95}, {1.575, 1.95, 2.325, 1.95},      // 북 N1~N3
      {0.075, 0.05, 0.075, 0.80}, {0.075, 0.80, 0.075, 1.20}, {0.075, 1.20, 0.075, 1.95},    // 서 W1~W3
      {2.325, 0.05, 2.325, 0.80}, {2.325, 0.80, 2.325, 1.20}, {2.325, 1.20, 2.325, 1.95},    // 동 E1~E3
      {0.82, 1.95, 0.82, 1.55},                                                                 // 안쪽 I2 (북쪽에서 내려온다)
      {1.575, 0.05, 1.575, 0.455},                                                              // 안쪽 I1 (남쪽에서 올라온다)
  };
  std::vector<std::pair<double, double>> pillars{
      {0.075, 0.05}, {0.82, 0.05}, {1.575, 0.05}, {2.325, 0.05}, {0.075, 1.95}, {0.82, 1.95}, {1.575, 1.95}, {2.325, 1.95},
      {0.075, 0.80}, {0.075, 1.20}, {2.325, 0.80}, {2.325, 1.20}, {0.82, 1.55}, {1.575, 0.455},
  };
  // 수거함: 동쪽 벽 앞 (E1 캔 · E2 페트 · E3 종이), 실측 바깥 깊이 195 x 폭 245 x 높이 160 mm, 벽 3.1 mm, 입구 턱 25 mm 의 흰 상자. 종류는 안쪽 뒷벽의 AprilTag 로 구분한다.
  std::vector<BinSpec> bins{
      {Category::Can, 2.20, 0.50, 0.1888, 0.2388, 0.16, 0.0031, "", {0.93F, 0.93F, 0.92F}},
      {Category::Pet, 2.20, 1.00, 0.1888, 0.2388, 0.16, 0.0031, "", {0.93F, 0.93F, 0.92F}},
      {Category::Paper, 2.20, 1.50, 0.1888, 0.2388, 0.16, 0.0031, "", {0.93F, 0.93F, 0.92F}},
  };
  // AprilTag (tag36h11): 수거함 안쪽 뒷벽(동쪽) 가운데 위쪽, 서쪽(수거함 입구 쪽)을 본다. ID 30 캔 · 31 페트병 · 32 종이팩
  std::vector<TagSpec> tags{
      {30, 2.2939, 0.50, 0.10, 3.14159265358979323846, 0.057},
      {31, 2.2939, 1.00, 0.10, 3.14159265358979323846, 0.057},
      {32, 2.2939, 1.50, 0.10, 3.14159265358979323846, 0.057},
  };
  // 이 맵에는 호출 버튼·작업자·지게차가 없다 (아래는 예전 홀 맵의 흔적이라 비워 둔다)
  srf::msgs::Pose2D call_panel{0.0, 0.0, 0.0};
  double call_panel_height = 0.10;
  std::vector<CallButtonSpec> call_buttons{};
  srf::msgs::Pose2D operator_idle{0.0, 0.0, 0.0};
  srf::msgs::Pose2D supply_pickup{0.0, 0.0, 0.0};
  srf::msgs::Pose2D mat_drop{0.0, 0.0, 0.0};
  std::map<Category, srf::msgs::Pose2D> wheelie_drop{};

  // 점 (x,y) 에서 벽판·기둥·바깥 경계까지 가장 가까운 거리 (m). 물품·로봇을 놓을 자리 검사에 쓴다.
  [[nodiscard]] double wall_clearance(double x, double y) const {
    double best = std::min({x, y, hall_x - x, hall_y - y});
    for (const auto& w : walls) {
      const double dx = w.x1 - w.x0, dy = w.y1 - w.y0;
      const double t = std::clamp(((x - w.x0) * dx + (y - w.y0) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
      best = std::min(best, std::hypot(x - (w.x0 + t * dx), y - (w.y0 + t * dy)));
    }
    return best;
  }
};

struct SceneConfig {
  Scene scene = Scene::Normal;
  std::optional<Category> target;  // 지시 대상 종류 (없으면 "전부 분리수거")
  int items = 3;                   // 미션 물품 수 (비대상 제외) — 기본은 캔·페트·종이팩 하나씩 (4 면 넷째가 무작위라 같은 종류가 둘 나왔다)
  std::uint32_t seed = 42;
  double lying_ratio = 0.5;        // 원기둥 물품이 누워 있을 확률
  int distractors = 0;             // (쓰지 않는다) 비대상 물품은 없앴다
  int people = 0;                  // (쓰지 않는다) 미로에는 사람이 없다
  int forklifts = 0;               // (쓰지 않는다)
  int obstacles = -1;              // 임의로 놓이는 장애물(골판지 상자 벽) 수. -1 = seed 로 1~3개
  int bin_capacity = 5;            // 바구니가 "꽉 참"이 되는 개수
};

// 셀 담당 작업자가 경로의 지점에서 하는 일. 월드가 스텝 뒤(update)에 처리한다.
enum class CellAction { None, PickSupply, DumpSupply, CollectBin, DumpWheelie, Done };
enum class Carry { None, ToteFull, ToteEmpty, Crate };

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double pause = 0.0;
  CellAction action = CellAction::None;
  Category bin = Category::Can;
};

class Worker;  // agents.hpp

// 그려지는 월드 물체 (물품·작업자·지게차).
class VisualObject : public srf::simulator::WorldObject {
 public:
  virtual void add_render(std::vector<render::Instance>& out, double time) const = 0;
};

// 재활용품. 보이는 모양은 여러 부품 메시(텍스처 재질)이고, 3D 물리(MuJoCo)에서는 그 부품마다의 볼록 껍질이 충돌 형상이다.
class RecyclableItem final : public VisualObject {
 public:
  struct Part {
    std::shared_ptr<const render::Mesh> mesh;
    render::Pose offset;  // 물품 기준 (아래면 중심이 원점, 서 있는 자세)
    render::Material material;
  };

  int id = 0;
  Category category = Category::Can;
  bool lying = false;
  bool can_lie = false;    // 원기둥·우유팩이 눕는다 (우유팩은 네 면 중 어느 면으로든)
  double lay_thin = 0.0, lay_wide = 0.0;  // 모난 물품이 누울 때 바닥에 닿는 두께: roll 0·180° 면 lay_thin, 90·270° 면 lay_wide (0 이면 원기둥)
  double lay_roll = 0.0;   // 누웠을 때 긴 축을 도는 각 (rad)
  double length = 0.1;     // 서 있을 때 높이 (누우면 바닥 길이)
  double diameter = 0.05;  // 굵기 (상자는 한 변)
  std::string variant;     // 예: "can/coca_cola_250ml", "pet/water", "paper/choco_emong_190ml", "other/glass_bottle_brown"
  std::vector<Part> parts;

  // 병 안의 액체 (0 = 빔, 1 = 몸통 가득). 서 있으면 바닥에서 쌓이고, 누우면 수평 수면이 월드 아래쪽에 고인다.
  double fill = 0.0;
  double fill_radius = 0.0;   // 액체가 차는 안쪽 반지름
  double fill_start = 0.0;    // 몸통 아래 z (서 있을 때)
  double fill_length = 0.0;   // 몸통 길이
  render::Material fill_material;

  // 낙하 기록 (그리퍼에서 놓인 높이·위치)
  bool was_held = false;
  int releases = 0;
  double last_release_height = 0.0;
  bool dropped = false;  // 수거함 밖에서 3 cm 넘게 떨어짐
  double fall_speed = 0.0;

  [[nodiscard]] std::string kind() const override { return "recyclable"; }
  void tick(double time, double dt) override;
  void sync(const srf::simulator::Physics& physics) override;  // 몸 자세 → pose(중심)·z(아래 끝)·lying
  void add_body(srf::simulator::Physics& physics) const;      // 부품 볼록 껍질 + 실제 무게 (빈 통 + 든 액체)
  // 지금 필드(pose·lying·lay_roll) 대로 놓을 몸 자세 (몸 원점 = 물품 가운데: 아래면 중심에서 축으로 length/2)
  [[nodiscard]] srf::simulator::Pose3D rest_pose() const;
  bool synced = false;    // 물리 자세를 받았다 (world_pose 가 물리 자세를 쓴다)
  double center_z = 0.0;  // 몸 원점 높이
  void add_render(std::vector<render::Instance>& out, double time) const override;
  [[nodiscard]] render::Pose world_pose() const;

  // 찌그러짐 (MuJoCo 연성 껍질 — add_body): 캔 · PET · 종이팩은 속심 (최대로 찌그러진 크기) + 노드 8 개가 움직이는 껍질 (flex, trilinear).
  //   노드 n = i·4 + j·2 + k (i: x 쪽, j: y 쪽, k: z 쪽 모서리) 의 변위 (몸 기준, m), 축마다 [n·3 + 축]
  std::array<double, 24> dent{};    // 남은 (소성) 변위 = 노드 스프링 기준점. 항복을 넘게 눌리면 그만큼 남는다
  std::array<double, 24> squash{};  // 지금 변위 (dent 포함) — sync 가 채운다, add_render 가 메시를 그만큼 휜다
  [[nodiscard]] bool soft() const;

 private:
  mutable std::array<double, 3> node_lo_{}, node_hi_{};                  // 노드 상자 (몸 기준)
  mutable std::vector<std::shared_ptr<const render::Mesh>> warped_;       // 찌그러진 부품 메시
  mutable std::array<double, 24> warped_for_{};                           // warped_ 를 만든 squash
  const void* node_model_ = nullptr;                                      // node_qpos_ 를 찾은 mjModel (다시 컴파일하면 바뀐다)
  std::array<int, 24> node_qpos_{};

  mutable std::shared_ptr<const render::Mesh> fill_axis_mesh_;  // 들렸을 때 병 몸통에 붙은 액체 (축 방향 원기둥)
  mutable std::shared_ptr<const render::Mesh> fill_mesh_;        // 서 있을 때 액체 (5각 기둥)
  mutable std::shared_ptr<const render::Mesh> fill_lying_mesh_;  // 누웠을 때 액체 (아래쪽에 고인 직육면체)

 public:
};

// 물품 모양을 만든다 (종류에 맞는 여러 변형 중 하나). items.cpp
void build_item(RecyclableItem& item, std::mt19937& rng);

class RecyclingWorld final : public srf::simulator::World {
 public:
  explicit RecyclingWorld(RecyclingLayout layout = {});

  // 미션 물품·작업자·지게차를 지우고 장면 설정대로 새로 놓는다 (시뮬레이션 스레드에서 부른다).
  void randomize(const SceneConfig& config);

  [[nodiscard]] const RecyclingLayout& layout() const { return layout_; }

  // 박스: 20.5 x 20.5 cm, 두께 7 cm 골판지 상자를 세워 둔다. 물품처럼 아무 방향으로 놓이고, 밀면 밀리고 돈다 (분리수거 대상은 아니다).
  static constexpr double kObstacleWidth = 0.205, kObstacleThickness = 0.07, kObstacleHeight = 0.205;
  struct Obstacle {
    double x = 0.0, y = 0.0;
    double yaw = 0.0;  // 넓은 면(20.5 cm)이 향하는 방향 (rad). 다른 물품처럼 아무 각도로 돈다
    std::string body;  // 3D 물리 몸 이름 (자유 상자 — 밀리면 밀린다)
    double z = 0.0;  // 가운데 높이 (물리에서 — 넘어지면 낮아진다)
    std::array<double, 4> q{1.0, 0.0, 0.0, 0.0};  // 물리 자세 (넘어짐도 그대로 그린다)
    bool synced = false;
    [[nodiscard]] static constexpr double half_w() { return kObstacleWidth / 2; }
    [[nodiscard]] static constexpr double half_t() { return kObstacleThickness / 2; }
    // 점 (px, py) 에서 상자 바깥면까지 거리 (안쪽이면 0)
    [[nodiscard]] double distance(double px, double py) const {
      const double c = std::cos(yaw), s = std::sin(yaw);
      const double lx = c * (px - x) + s * (py - y), ly = -s * (px - x) + c * (py - y);
      return std::hypot(std::max(std::abs(lx) - half_w(), 0.0), std::max(std::abs(ly) - half_t(), 0.0));
    }
  };
  [[nodiscard]] const std::vector<Obstacle>& obstacles() const { return obstacles_; }
  static constexpr int kObstacleIdBase = 10000;  // 렌더 물체 번호: 물품은 1.., 박스는 10000 + 순번 (학습 데이터가 정답 상자를 뽑는다)
  void add_obstacle_instances(std::vector<render::Instance>& out) const;  // 골판지 상자 (물품과 따로 그려 가려짐 계산에 쓴다)
  // 사람이 손으로 장면을 고친다 (viz 에서 Ctrl+드래그 · 시뮬레이션 스레드에서 부른다). 로봇이 들고 있는 물품은 안 건드린다.
  bool move_item(int id, double x, double y);
  bool remove_item(int id);
  int add_item(Category category, double x, double y);  // 새 물품 번호, 못 놓으면 0
  // 들어 올리기: hold=true 인 동안은 그 높이에 떠 있고 (물리·충돌 제외), 놓으면 (hold=false) 중력으로 떨어진다
  bool lift_item(int id, double z, bool hold);
  bool rotate_item(int id, double yaw);
  bool tip_item(int id, bool lying);  // 눕히기 / 세우기 (눕는 물품만: 원기둥·우유팩). 바닥에 닿는 크기가 바뀐다
  bool rotate_obstacle(int index, double yaw);
  bool move_obstacle(int index, double x, double y);
  [[nodiscard]] int obstacle_collisions() const { return obstacle_collisions_; }
  [[nodiscard]] int wall_collisions() const { return wall_collisions_; }
  bool remove_obstacle(int index);
  bool add_obstacle(double x, double y, double yaw = 0.0);
  [[nodiscard]] const SceneConfig& scene() const { return scene_; }
  [[nodiscard]] std::vector<const RecyclableItem*> items() const;
  [[nodiscard]] const BinSpec* bin_containing(const RecyclableItem& item) const;
  [[nodiscard]] std::string truth_json(double time) const;
  // 렌더링용: 시설·움직이는 장비·물품·그림자 (로봇 제외).
  void add_render_instances(std::vector<render::Instance>& out, bool opaque = false) const;

  // 시뮬레이터 진실 지도 (벽·설비를 resolution 칸으로) — SLAM 대신 연습용. 실물은 SLAM으로 만든다.
  [[nodiscard]] srf::msgs::OccupancyGrid truth_map(double resolution = 0.05) const;
  // 미션 배치에서 만든 기본 지도 마커·구역 (작업 위치·바구니·접근 자세·통로 keepout·감속 구역 …)
  [[nodiscard]] srf::msgs::MapMarkers default_markers() const;

  // ---- 협동 작업 ----
  // 요청: 하역장에서 물품 공급 / 바구니 비우기. 이미 대기 중이거나 하고 있으면 false.
  bool request_supply();
  bool request_empty(Category bin);
  // 로봇 그리퍼 끝(월드 좌표)이 호출 버튼 윗면까지 내려오면 한 번 눌린다 (떼야 다시). 시뮬레이션 루프가 스텝마다 부른다.
  //   supply → request_supply(), empty → 물품이 든 바구니 전부 request_empty
  void touch(double x, double y, double z);
  static constexpr double kButtonRadius = 0.02;
  static constexpr double kButtonCap = 0.012;
  [[nodiscard]] double button_top() const { return layout_.call_panel_height + kButtonCap; }
  [[nodiscard]] int button_presses(const std::string& action) const;
  // 스텝마다 부른다 (시뮬레이션 스레드, World::step 뒤): 작업자 동작 처리, 자동 요청, 다음 작업 배정.
  void update();
  struct BinStatus {
    Category category = Category::Can;
    int count = 0;
    int capacity = 0;
    bool full = false;
    bool requested = false;  // 비우기 대기·진행 중
  };
  [[nodiscard]] std::vector<BinStatus> bin_status() const;
  [[nodiscard]] std::string cell_state() const { return cell_state_; }  // 셀 담당 작업자가 하는 일
  [[nodiscard]] int supplies() const { return supplies_; }
  [[nodiscard]] const std::map<Category, int>& collected() const { return collected_; }
  // 셀 담당 작업자가 지점에 도착했을 때 부른다 (step 도중이라 물체 목록은 update에서 바꾼다).
  void queue_action(CellAction action, Category bin) { pending_.emplace_back(action, bin); }

  // 시설 만들기에서 쓴다 (facility.cpp)
  void add_static(const render::Instance& instance) { static_instances_.push_back(instance); }
  void add_box(double cx, double cy, double cz, double sx, double sy, double sz, const render::Material& material,
               bool collide = false);

 private:
  void build_facility();                                                // facility.cpp
  void add_conveyor_render(std::vector<render::Instance>& out) const;  // facility.cpp
  void place_obstacles(const SceneConfig& config, std::mt19937& rng);
  [[nodiscard]] bool clear_of_robot(double x, double y, double r) const;  // 지금 로봇 자리에서 r 밖  // recycling_world.cpp
  void rebuild_obstacle_walls();  // obstacles_ → 물리 상자 몸 (편집·재배치 뒤 다시 놓는다)
  void after_step() override;     // 물리 뒤: 박스 자리를 받아 오고, 로봇 몸이 박스·벽에 새로 닿으면 감점
  void forget_item_body(const RecyclableItem& item);  // 물품을 지우기 전에 물리 몸도 지운다
  void place_item_body(RecyclableItem& item);          // 필드대로 몸을 놓는다 (속도 0)
  RecyclableItem* find_item(int id);
  void spawn_agents(const SceneConfig& config);                         // agents.cpp
  void place_items(const std::vector<Category>& list, std::mt19937& rng);
  [[nodiscard]] int count_in(const BinSpec& bin) const;
  [[nodiscard]] bool mat_has_items() const;
  void start_next_job();

  struct Job {
    bool supply = true;
    Category bin = Category::Can;
  };
  struct ButtonState {
    bool down = false;
    double lit_until = 0.0;
    int presses = 0;
  };
  std::vector<ButtonState> buttons_;
  std::deque<Job> jobs_;
  std::optional<Job> current_job_;
  std::vector<std::pair<CellAction, Category>> pending_;
  Worker* operator_ = nullptr;
  std::string cell_state_ = "대기";
  bool mat_had_items_ = false;
  int supplies_ = 0;
  int next_item_id_ = 1;
  std::map<Category, int> collected_;
  std::mt19937 supply_rng_;

  RecyclingLayout layout_;
  SceneConfig scene_;
  std::vector<render::Instance> static_instances_;
  std::vector<Obstacle> obstacles_;      // randomize 가 seed 마다 다시 놓는다
  std::map<std::string, std::string> touch_link_;  // 닿은 대상 → 닿은 로봇 링크 (진단 로그)
  std::map<std::string, double> last_touch_;  // 로봇 몸이 박스·벽에 마지막으로 닿은 시각 (새로 닿을 때만 센다)
  int obstacle_collisions_ = 0;          // 로봇 몸이 박스에 부딪힌 횟수 (감점)
  int wall_collisions_ = 0;              // 로봇 몸이 벽·기둥·회수통에 부딪힌 횟수 (감점)
  int next_box_serial_ = 0;
  std::set<int> manual_hold_;            // 사람이 Shift+끌기로 띄워 둔 물품 (로봇이 든 것과 구분한다)
  std::size_t fixed_wall_count_ = 0;     // 고정 벽(미로·수거함) 수: 그 뒤는 장애물
  struct ConveyorItem {
    std::vector<RecyclableItem::Part> parts;
    double phase = 0.0;
    double y = 0.0;
    double yaw = 0.0;
  };
  std::vector<ConveyorItem> conveyor_items_;
};

}  // namespace srf_recycling_ws::sim
