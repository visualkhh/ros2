#include "world/recycling_world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>
#include <sstream>

#include "render/textures.hpp"
#include "world/agents.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kDropHeight = 0.03;  // 수거함 밖에서 이보다 높이서 떨어지면 낙하

using render::Pose;

Pose up(double z) { return Pose::translation(0, 0, z); }

std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}


}  // namespace

const char* category_name(Category category) {
  switch (category) {
    case Category::Can: return "can";
    case Category::Pet: return "pet";
    case Category::Paper: return "paper";
    case Category::Unknown: return "unknown";
    case Category::Other: return "other";
  }
  return "unknown";
}

std::optional<Category> parse_category(const std::string& text) {
  for (const auto c : {Category::Can, Category::Pet, Category::Paper, Category::Unknown, Category::Other}) {
    if (text == category_name(c)) {
      return c;
    }
  }
  return std::nullopt;
}

const char* scene_name(Scene scene) {
  switch (scene) {
    case Scene::Normal: return "normal";
    case Scene::Multi: return "multi";
    case Scene::Ambiguous: return "ambiguous";
    case Scene::Absent: return "absent";
  }
  return "normal";
}

std::optional<Scene> parse_scene(const std::string& text) {
  for (const auto s : {Scene::Normal, Scene::Multi, Scene::Ambiguous, Scene::Absent}) {
    if (text == scene_name(s)) {
      return s;
    }
  }
  return std::nullopt;
}

// ---- 물품 ----

render::Pose RecyclableItem::world_pose() const {
  const Pose base = Pose::translation(pose.x, pose.y, z) * Pose::yaw(pose.theta);
  if (!lying) {
    return base;
  }
  // 옆으로 눕힘: 물품 +z 축이 월드 x로, 바닥에 닿도록 반지름만큼 올리고 길이 중심을 원점에.
  const double thickness = lay_thin > 0.0 ? (std::abs(std::sin(lay_roll)) < 0.5 ? lay_thin : lay_wide) : diameter;
  return base * up(thickness / 2) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, lay_roll) * up(-length / 2);
}

double RecyclableItem::jaw_width(double heading) const {
  if (!lying) return diameter;
  const double angle = heading - pose.theta;  // 긴 축은 월드 yaw = pose.theta 방향
  return diameter * std::abs(std::cos(angle)) + length * std::abs(std::sin(angle));
}

void RecyclableItem::add_render(std::vector<render::Instance>& out, double time) const {
  (void)time;
  const Pose pose_world = world_pose();
  for (const auto& part : parts) {
    out.push_back({part.mesh, pose_world * part.offset, part.material, id});  // id: 학습 데이터 물체 번호
  }
  if (fill <= 0.02) return;
  const double level = fill * fill_length;  // 서 있을 때 액체 높이
  const Pose base = Pose::translation(pose.x, pose.y, z) * Pose::yaw(pose.theta);
  if (!lying) {
    if (!fill_mesh_) fill_mesh_ = render::make_cylinder(fill_radius, level, 5);
    out.push_back({fill_mesh_, pose_world * Pose::translation(0, 0, fill_start + level / 2), fill_material, id});
    return;
  }
  // 누움: 단면 원 (반지름 R) 의 아래쪽 깊이 d 만큼 — 수면 너비 w 의 직육면체로 근사한다
  const double depth = fill * 2 * fill_radius;
  if (!fill_mesh_) {
    const double w = 2 * std::sqrt(std::max(1e-8, fill_radius * fill_radius - (fill_radius - depth) * (fill_radius - depth)));
    fill_mesh_ = render::make_box(fill_length, w, depth);
  }
  out.push_back({fill_mesh_,
                 base * Pose::translation(fill_start + fill_length / 2 - length / 2, 0, diameter / 2 - fill_radius + depth / 2),
                 fill_material, id});
}

void RecyclableItem::tick(double time, double dt) {
  (void)time;
  if (held || on_robot) {
    was_held = was_held || held;
    velocity = {0.0, 0.0};
    return;
  }
  if (was_held) {  // 방금 그리퍼에서 놓였다
    was_held = false;
    ++releases;
    last_release_height = z;
  }
  if (z <= 0.0) {
    return;
  }
  fall_speed += kGravity * dt;  // 자유낙하. 바닥(바구니 안도 바닥 높이)에 닿으면 낙하 여부를 판정한다.
  z = std::max(0.0, z - fall_speed * dt);
  if (z == 0.0) {
    fall_speed = 0.0;
    const auto* recycling = dynamic_cast<const RecyclingWorld*>(world);
    const bool in_bin = recycling != nullptr && recycling->bin_containing(*this) != nullptr;
    if (!in_bin && last_release_height > kDropHeight) {
      dropped = true;
    }
  }
}

// ---- 월드 ----

RecyclingWorld::RecyclingWorld(RecyclingLayout layout) : layout_(std::move(layout)) {
  build_facility();
  // 미션 수거 바구니: 벽 4개(충돌·라이다) + 라벨 텍스처 + 바닥
  for (const auto& bin : layout_.bins) {
    const double hx = bin.inner_x / 2, hy = bin.inner_y / 2, wt = bin.wall;
    render::Material outside = render::solid({bin.color[0], bin.color[1], bin.color[2]}, 0.15F, 30);  // 흰 3D 프린트 상자
    if (!bin.texture.empty()) outside.texture = textures::get(bin.texture);
    // 앞(서쪽, 로봇이 보는 쪽)은 열려 있다: 양옆 + 뒤(동쪽) 세 벽
    const std::array<srf::simulator::Wall, 3> walls{{
        {bin.x, bin.y - hy - wt / 2, hx + wt, wt / 2, bin.height},
        {bin.x, bin.y + hy + wt / 2, hx + wt, wt / 2, bin.height},
        {bin.x + hx + wt / 2, bin.y, wt / 2, hy, bin.height},
    }};
    for (const auto& wall : walls) {
      add_wall(wall);
      add_box(wall.center_x, wall.center_y, wall.height / 2, wall.half_x * 2, wall.half_y * 2, wall.height, outside);
    }
    srf::simulator::Wall lip{bin.x - hx - wt / 2, bin.y, wt / 2, hy, bin.lip};  // 입구(앞) 낮은 턱
    lip.lidar_visible = false;  // 라이다(12.2 cm)보다 낮다: 입구는 열려 있어 라이다가 안쪽 뒷벽까지 봐야 한다
    add_wall(lip);
    add_box(lip.center_x, lip.center_y, lip.height / 2, lip.half_x * 2, lip.half_y * 2, lip.height, outside);
    const render::Color dark{bin.color[0] * 0.92F, bin.color[1] * 0.92F, bin.color[2] * 0.92F};
    add_box(bin.x, bin.y, 0.003, bin.inner_x, bin.inner_y, 0.006, render::solid(dark));
  }
  // 호출 버튼 받침대 (충돌·라이다에 보인다)
  if (!layout_.call_buttons.empty()) {
    const auto& panel = layout_.call_panel;
    add_box(panel.x, panel.y, layout_.call_panel_height / 2, 0.20, 0.10, layout_.call_panel_height,
            render::solid({0.30F, 0.32F, 0.36F}, 0.2F, 30), true);
    add_box(panel.x, panel.y, layout_.call_panel_height + 0.001, 0.20, 0.10, 0.002, render::solid({0.9F, 0.9F, 0.88F}));
  }
  buttons_.resize(layout_.call_buttons.size());
  fixed_wall_count_ = walls().size();
}

void RecyclingWorld::touch(double x, double y, double z) {
  for (std::size_t i = 0; i < layout_.call_buttons.size(); ++i) {
    const auto& spec = layout_.call_buttons[i];
    auto& state = buttons_[i];
    const bool over = std::hypot(x - spec.x, y - spec.y) < kButtonRadius;
    const bool pressing = over && z <= button_top() + 0.004 && z > button_top() - 0.04;
    if (pressing && !state.down) {
      state.down = true;
      state.lit_until = time() + 1.5;
      ++state.presses;
      if (spec.action == "supply") {
        (void)request_supply();
      } else {
        for (const auto& status : bin_status()) {
          if (status.count > 0) (void)request_empty(status.category);
        }
      }
    } else if (!over || z > button_top() + 0.015) {
      state.down = false;  // 뗐다
    }
  }
}

int RecyclingWorld::button_presses(const std::string& action) const {
  int total = 0;
  for (std::size_t i = 0; i < layout_.call_buttons.size() && i < buttons_.size(); ++i) {
    if (layout_.call_buttons[i].action == action) total += buttons_[i].presses;
  }
  return total;
}

void RecyclingWorld::add_box(double cx, double cy, double cz, double sx, double sy, double sz,
                             const render::Material& material, bool collide) {
  add_static({render::make_box(sx, sy, sz), Pose::translation(cx, cy, cz), material});
  if (collide) {
    add_wall({cx, cy, sx / 2, sy / 2, cz + sz / 2});
  }
}

void RecyclingWorld::randomize(const SceneConfig& config) {
  obstacle_collisions_ = 0;
  obstacle_touching_.clear();
  scene_ = config;
  auto& all = objects();
  all.erase(std::remove_if(all.begin(), all.end(),
                           [](const auto& object) {
                             return object && (object->kind() == "recyclable" || object->kind() == "worker" ||
                                               object->kind() == "forklift");
                           }),
            all.end());
  std::mt19937 rng(config.seed);
  place_obstacles(config, rng);

  // 1) 종류 목록
  const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
  const auto random_kind = [&](std::optional<Category> exclude) {
    for (;;) {
      const Category c = kinds[std::uniform_int_distribution<std::size_t>(0, 2)(rng)];
      if (!exclude || c != *exclude) {
        return c;
      }
    }
  };
  std::vector<Category> list;
  const int count = std::max(config.items, 0);
  switch (config.scene) {
    case Scene::Normal:
      if (config.target) {  // 지시 대상이 정확히 하나
        list.push_back(*config.target);
        while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      } else {              // 세 종류가 다 나오게
        for (int i = 0; i < count; ++i) list.push_back(i < 3 ? kinds[static_cast<std::size_t>(i)] : random_kind({}));
      }
      break;
    case Scene::Multi: {  // 같은 종류 후보가 둘 이상
      const Category c = config.target ? *config.target : random_kind({});
      list = {c, c};
      while (static_cast<int>(list.size()) < std::max(count, 2)) list.push_back(random_kind({}));
      break;
    }
    case Scene::Ambiguous:  // 불확실 물품은 없앴다 (대상 지정이 없는 일반 배치와 같다)
      while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      break;
    case Scene::Absent:  // 대상이 없음 (대상 지정 없으면 작업 영역이 빈다)
      if (config.target) {
        for (int i = 0; i < count; ++i) list.push_back(random_kind(config.target));
      }
      break;
  }
  std::shuffle(list.begin(), list.end(), rng);
  next_item_id_ = 1;
  place_items(list, rng);
  jobs_.clear();
  current_job_.reset();
  pending_.clear();
  cell_state_ = "대기";
  mat_had_items_ = mat_has_items();
  supplies_ = 0;
  collected_.clear();
  supply_rng_.seed(config.seed * 7919U + 13U);
  spawn_agents(config);
}

// 박스(골판지 상자)을 seed 로 1~3개 놓는다: 벽·기둥·다른 상자·수거함 앞·출발 구역에서 떨어진 임의 자리.
void RecyclingWorld::place_obstacles(const SceneConfig& config, std::mt19937& rng) {
  truncate_walls(fixed_wall_count_);
  obstacles_.clear();
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const int count = config.obstacles >= 0 ? config.obstacles : 1 + static_cast<int>(rng() % 3);
  const auto& area = layout_.work_area;
  for (int i = 0; i < count; ++i) {
    for (int attempt = 0; attempt < 300; ++attempt) {
      Obstacle o;
      o.yaw = (unit(rng) * 2 - 1) * kPi;  // 다른 물품처럼 아무 방향
      o.x = area.min_x + unit(rng) * (area.max_x - area.min_x);
      o.y = area.min_y + unit(rng) * (area.max_y - area.min_y);
      bool ok = layout_.wall_clearance(o.x, o.y) > 0.30 && !layout_.robot_cell.contains(o.x, o.y, -0.25);
      for (const auto& bin : layout_.bins) ok = ok && std::hypot(o.x - bin.x, o.y - bin.y) > 0.55;
      for (const auto& other : obstacles_) ok = ok && std::hypot(o.x - other.x, o.y - other.y) > 0.45;
      if (!ok) continue;
      obstacles_.push_back(o);
      add_wall({o.x, o.y, o.half_w(), o.half_t(), kObstacleHeight, true, o.yaw});
      break;
    }
  }
}

void RecyclingWorld::rebuild_obstacle_walls() {
  truncate_walls(fixed_wall_count_);
  for (const auto& o : obstacles_) add_wall({o.x, o.y, o.half_w(), o.half_t(), kObstacleHeight, true, o.yaw});
}

RecyclableItem* RecyclingWorld::find_item(int id) {
  for (auto& object : objects()) {
    if (object && object->kind() == "recyclable") {
      auto* item = static_cast<RecyclableItem*>(object.get());
      if (item->id == id) return item;
    }
  }
  return nullptr;
}

bool RecyclingWorld::move_item(int id, double x, double y) {
  RecyclableItem* item = find_item(id);
  if (!item || item->held || item->on_robot) return false;
  item->pose.x = x;
  item->pose.y = y;
  item->z = 0.0;  // 놓은 자리의 바닥에 선다 (옛 높이가 남아 떠 있지 않게)
  item->velocity = {0.0, 0.0};
  return true;
}

bool RecyclingWorld::lift_item(int id, double z, bool hold) {
  RecyclableItem* item = find_item(id);
  if (!item || item->on_robot || (item->held && !manual_hold_.count(id))) return false;  // 로봇 그리퍼가 든 것은 안 건드린다
  item->z = std::clamp(z, 0.0, 0.6);
  item->held = hold;
  item->velocity = {0.0, 0.0};
  if (hold) manual_hold_.insert(id); else manual_hold_.erase(id);
  return true;
}

bool RecyclingWorld::rotate_item(int id, double yaw) {
  RecyclableItem* item = find_item(id);
  if (!item || (item->held && !manual_hold_.count(id)) || item->on_robot) return false;
  item->pose.theta = yaw;
  return true;
}

bool RecyclingWorld::tip_item(int id, bool lying) {
  RecyclableItem* item = find_item(id);
  if (!item || !item->can_lie || item->on_robot || (item->held && !manual_hold_.count(id))) return false;
  item->lying = lying;
  // 서 있을 때와 누웠을 때 몸이 차지하는 반지름·높이 (place_items 와 같은 식)
  const double thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
  item->radius = lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
  item->height = lying ? thickness : item->length;
  item->z = 0.0;
  item->velocity = {0.0, 0.0};
  return true;
}

bool RecyclingWorld::rotate_obstacle(int index, double yaw) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_[static_cast<std::size_t>(index)].yaw = yaw;
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::remove_item(int id) {
  auto& list = objects();
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (*it && (*it)->kind() == "recyclable" && static_cast<RecyclableItem*>(it->get())->id == id) {
      if (((*it)->held && !manual_hold_.count(id)) || (*it)->on_robot) return false;
      manual_hold_.erase(id);
      list.erase(it);
      return true;
    }
  }
  return false;
}

int RecyclingWorld::add_item(Category category, double x, double y) {
  const std::size_t before = items().size();
  std::mt19937 rng(static_cast<std::uint32_t>(next_item_id_) * 2654435761u);
  place_items({category}, rng);  // 모양·크기를 만든다 (자리는 곧 옮긴다)
  if (items().size() == before) return 0;
  const int id = next_item_id_ - 1;
  if (!move_item(id, x, y)) return 0;
  return id;
}

bool RecyclingWorld::bump_obstacles(double x, double y, double radius, bool by_body) {
  obstacle_touching_.resize(obstacles_.size(), false);
  bool moved = false;
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    auto& o = obstacles_[i];
    // 상자 좌표에서 원 중심에 가장 가까운 상자 위의 점 → 월드
    const double c = std::cos(o.yaw), s = std::sin(o.yaw);
    const double lx = c * (x - o.x) + s * (y - o.y), ly = -s * (x - o.x) + c * (y - o.y);
    const double qx = std::clamp(lx, -o.half_w(), o.half_w()), qy = std::clamp(ly, -o.half_t(), o.half_t());
    const double wx = o.x + c * qx - s * qy, wy = o.y + s * qx + c * qy;  // 닿는 점 (월드)
    double nx = wx - x, ny = wy - y;
    const double distance = std::hypot(nx, ny);
    const bool touching = distance < radius;
    if (by_body) {
      if (touching && !obstacle_touching_[i]) {
        ++obstacle_collisions_;
        std::fprintf(stderr, "[recycling_world] 박스 %zu 에 부딪힘 (누적 %d회 — 감점)\n", i, obstacle_collisions_);
      }
      obstacle_touching_[i] = touching;
    }
    if (!touching) continue;
    if (distance < 1e-9) {  // 중심이 상자 안: 상자 중심 반대쪽으로
      nx = o.x - x;
      ny = o.y - y;
    }
    const double norm = std::max(1e-9, std::hypot(nx, ny));
    const double depth = radius - distance;
    const double dx = nx / norm * depth, dy = ny / norm * depth;  // 상자가 밀려날 만큼
    // 일반 물품처럼: 중심에서 벗어난 곳을 밀면 덜 밀리고 돈다 (상자 관성 (W²+T²)/12)
    const double rx = wx - o.x, ry = wy - o.y;
    const double lever2 = rx * rx + ry * ry;
    const double inertia = (kObstacleWidth * kObstacleWidth + kObstacleThickness * kObstacleThickness) / 12.0;
    const double share = lever2 / (inertia + lever2);
    o.x += dx * (1.0 - share);
    o.y += dy * (1.0 - share);
    if (lever2 > 1e-9) o.yaw = std::atan2(std::sin(o.yaw + share * (rx * dy - ry * dx) / lever2), std::cos(o.yaw + share * (rx * dy - ry * dx) / lever2));
    moved = true;
  }
  if (moved) rebuild_obstacle_walls();
  return moved;
}

bool RecyclingWorld::move_obstacle(int index, double x, double y) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_[static_cast<std::size_t>(index)].x = x;
  obstacles_[static_cast<std::size_t>(index)].y = y;
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::remove_obstacle(int index) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_.erase(obstacles_.begin() + index);
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::add_obstacle(double x, double y, double yaw) {
  Obstacle o;
  o.x = x;
  o.y = y;
  o.yaw = yaw;
  obstacles_.push_back(o);
  rebuild_obstacle_walls();
  return true;
}

void RecyclingWorld::place_items(const std::vector<Category>& list, std::mt19937& rng) {
  // 작업 매트 안 임의 위치·방향 (이미 있는 물품·서로 겹치지 않게)
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto& area = layout_.work_area;
  std::vector<std::pair<double, double>> placed;
  std::vector<double> radii;
  for (const auto* item : items()) {
    if (area.contains(item->pose.x, item->pose.y) && !item->held) {
      placed.emplace_back(item->pose.x, item->pose.y);
      radii.push_back(item->radius);
    }
  }
  for (const Category category : list) {
    auto item = std::make_unique<RecyclableItem>();
    item->id = next_item_id_++;
    item->category = category;
    build_item(*item, rng);
    item->lying = item->can_lie && unit(rng) < scene_.lying_ratio;
    if (item->lying && item->lay_thin > 0.0) item->lay_roll = static_cast<int>(unit(rng) * 4.0) * kPi / 2;  // 우유팩: 네 면 중 아무 면으로
    if (item->lying && item->lay_thin <= 0.0) item->lay_roll = unit(rng) * 2 * kPi;  // 캔·페트: 긴 축을 아무 각도로 굴러 있다 (라벨이 보이는 면이 매번 다르다)
    const double lying_thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
    item->radius = item->lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
    item->height = item->lying ? lying_thickness : item->length;
    item->mass = 0.05;
    item->friction = 0.5;
    item->movable = true;
    item->graspable = true;
    item->sides = 24;
    const auto& main_color = item->parts[item->parts.size() > 1 ? 1 : 0].material.color;
    item->color = {main_color[0], main_color[1], main_color[2]};
    srf::msgs::Pose2D pose;
    bool ok = false;
    for (int attempt = 0; attempt < 400 && !ok; ++attempt) {
      pose.x = area.min_x + item->radius + 0.02 + unit(rng) * (area.max_x - area.min_x - 2 * (item->radius + 0.02));
      pose.y = area.min_y + item->radius + 0.02 + unit(rng) * (area.max_y - area.min_y - 2 * (item->radius + 0.02));
      pose.theta = (unit(rng) * 2 - 1) * kPi;
      // 벽·기둥에서 로봇 몸이 들어올 만큼 떨어지고, 출발 구역·수거함 앞은 비운다
      ok = layout_.wall_clearance(pose.x, pose.y) > item->radius + 0.12 && !layout_.robot_cell.contains(pose.x, pose.y, -0.10);
      for (const auto& bin : layout_.bins) {
        ok = ok && std::hypot(pose.x - bin.x, pose.y - bin.y) > 0.35;
      }
      for (const auto& o : obstacles_) {  // 상자 가장자리에서 떨어진다
        ok = ok && o.distance(pose.x, pose.y) > item->radius + 0.08;
      }
      if (!ok) continue;
      for (std::size_t i = 0; i < placed.size(); ++i) {
        if (std::hypot(pose.x - placed[i].first, pose.y - placed[i].second) < radii[i] + item->radius + 0.03) {
          ok = false;
          break;
        }
      }
    }
    if (!ok) {
      std::fprintf(stderr, "[recycling] 물품 %d를 놓을 자리가 없다 (작업 매트가 좁다)\n", item->id);
      continue;
    }
    placed.emplace_back(pose.x, pose.y);
    radii.push_back(item->radius);
    add(std::move(item), pose);
  }
}

// ---- 협동 작업 ----

int RecyclingWorld::count_in(const BinSpec& bin) const {
  int n = 0;
  for (const auto* item : items()) {
    n += bin_containing(*item) == &bin ? 1 : 0;
  }
  return n;
}

bool RecyclingWorld::mat_has_items() const {
  for (const auto* item : items()) {
    if (!item->held && layout_.work_area.contains(item->pose.x, item->pose.y)) {
      return true;
    }
  }
  return false;
}

bool RecyclingWorld::request_supply() {
  if ((current_job_ && current_job_->supply) ||
      std::any_of(jobs_.begin(), jobs_.end(), [](const Job& job) { return job.supply; })) {
    return false;
  }
  jobs_.push_back({true, Category::Can});
  return true;
}

bool RecyclingWorld::request_empty(Category bin) {
  const auto same = [bin](const Job& job) { return !job.supply && job.bin == bin; };
  if ((current_job_ && same(*current_job_)) || std::any_of(jobs_.begin(), jobs_.end(), same)) {
    return false;
  }
  if (std::none_of(layout_.bins.begin(), layout_.bins.end(), [bin](const BinSpec& b) { return b.category == bin; })) {
    return false;
  }
  jobs_.push_back({false, bin});
  return true;
}

std::vector<RecyclingWorld::BinStatus> RecyclingWorld::bin_status() const {
  std::vector<BinStatus> out;
  for (const auto& bin : layout_.bins) {
    BinStatus status;
    status.category = bin.category;
    status.count = count_in(bin);
    status.capacity = scene_.bin_capacity;
    status.full = status.count >= scene_.bin_capacity;
    const auto same = [&](const Job& job) { return !job.supply && job.bin == bin.category; };
    status.requested = (current_job_ && same(*current_job_)) || std::any_of(jobs_.begin(), jobs_.end(), same);
    out.push_back(status);
  }
  return out;
}

void RecyclingWorld::start_next_job() {
  if (operator_ == nullptr || current_job_ || jobs_.empty() || !operator_->idle()) {
    return;
  }
  current_job_ = jobs_.front();
  jobs_.pop_front();
  const auto& L = layout_;
  const auto& idle = L.operator_idle;
  std::vector<Waypoint> route;
  if (current_job_->supply) {
    // 하역장 마대에서 토트에 담아 → 매트에 붓고 → 돌아온다
    operator_->carry_color = {0.2F, 0.45F, 0.85F};
    route = {{2.0, 6.5, 0.0}, {2.2, 7.7, 0.0},
             {L.supply_pickup.x, L.supply_pickup.y, 2.5, CellAction::PickSupply},
             {2.2, 7.7, 0.0}, {L.mat_drop.x, 6.5, 0.0},
             {L.mat_drop.x, L.mat_drop.y, 2.5, CellAction::DumpSupply},
             {L.mat_drop.x, 6.5, 0.0}, {2.0, 6.5, 0.0}, {idle.x, idle.y, 0.5, CellAction::Done}};
    cell_state_ = "공급: 하역장으로";
  } else {
    // 바구니 앞에서 비워 → 종류별 대형 수거함에 붓고 → 돌아온다
    const BinSpec* bin = nullptr;
    for (const auto& b : L.bins) {
      if (b.category == current_job_->bin) bin = &b;
    }
    const auto drop = L.wheelie_drop.count(bin->category) ? L.wheelie_drop.at(bin->category) : srf::msgs::Pose2D{15.65, 2.05, 0};
    operator_->carry_color = bin->color;
    const double front_x = bin->x - bin->inner_x / 2 - 0.45;
    route = {{2.0, 6.5, 0.0}, {front_x - 0.4, 6.4, 0.0},
             {front_x, bin->y, 2.5, CellAction::CollectBin, bin->category},
             {front_x, 1.6, 0.0}, {9.6, 1.6, 0.0},
             {drop.x, drop.y, 2.5, CellAction::DumpWheelie, bin->category},
             {9.6, 1.6, 0.0}, {front_x, 1.6, 0.0}, {front_x - 0.4, 6.4, 0.0}, {2.0, 6.5, 0.0},
             {idle.x, idle.y, 0.5, CellAction::Done}};
    cell_state_ = std::string("비우기(") + category_name(bin->category) + "): 바구니로";
  }
  operator_->route = std::move(route);
  operator_->next = 0;
}

void RecyclingWorld::update() {
  // 1) 작업자가 지점에서 한 일 (step 밖이라 물체를 더하고 지워도 안전하다)
  for (const auto& [action, bin] : pending_) {
    switch (action) {
      case CellAction::PickSupply: cell_state_ = "공급: 매트로 운반"; break;
      case CellAction::DumpSupply: {
        std::vector<Category> list;
        const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
        for (int i = 0; i < 4; ++i) {
          list.push_back(kinds[std::uniform_int_distribution<std::size_t>(0, 2)(supply_rng_)]);
        }
        place_items(list, supply_rng_);
        ++supplies_;
        mat_had_items_ = true;
        cell_state_ = "공급: 돌아가는 중";
        break;
      }
      case CellAction::CollectBin: {
        const BinSpec* spec = nullptr;
        for (const auto& b : layout_.bins) {
          if (b.category == bin) spec = &b;
        }
        auto& all = objects();
        all.erase(std::remove_if(all.begin(), all.end(),
                                 [&](const auto& object) {
                                   const auto* item = dynamic_cast<const RecyclableItem*>(object.get());
                                   if (item == nullptr || spec == nullptr || bin_containing(*item) != spec) {
                                     return false;
                                   }
                                   ++collected_[item->category];
                                   return true;
                                 }),
                  all.end());
        cell_state_ = std::string("비우기(") + category_name(bin) + "): 대형 수거함으로";
        break;
      }
      case CellAction::DumpWheelie: cell_state_ = std::string("비우기(") + category_name(bin) + "): 돌아가는 중"; break;
      case CellAction::Done:
        current_job_.reset();
        cell_state_ = "대기";
        break;
      case CellAction::None: break;
    }
  }
  pending_.clear();

  // 2) 다음 작업
  start_next_job();
}

std::vector<const RecyclableItem*> RecyclingWorld::items() const {
  std::vector<const RecyclableItem*> out;
  for (const auto& object : objects()) {
    if (const auto* item = dynamic_cast<const RecyclableItem*>(object.get())) {
      out.push_back(item);
    }
  }
  return out;
}

const BinSpec* RecyclingWorld::bin_containing(const RecyclableItem& item) const {
  if (item.held || item.on_robot) {
    return nullptr;  // 그리퍼에서 완전히 분리돼야 한다
  }
  for (const auto& bin : layout_.bins) {
    if (bin.inner().contains(item.pose.x, item.pose.y, 0.01) && item.z < bin.height) {
      return &bin;
    }
  }
  return nullptr;
}

std::string RecyclingWorld::truth_json(double time) const {
  std::ostringstream out;
  int correct = 0, wrong = 0, dropped = 0, remaining = 0, held = 0;
  out << "{\"time\":" << fixed(time, 3) << ",\"seed\":" << scene_.seed << ",\"scene\":\"" << scene_name(scene_.scene)
      << "\",\"target\":" << (scene_.target ? std::string("\"") + category_name(*scene_.target) + "\"" : "null")
      << ",\"items\":[";
  std::string robot_json = "null";
  for (const auto& object : objects()) {  // 진단용: 로봇의 진짜 자세 (학습·검증에서 위치 추정 오차를 잴 때)
    if (object && object->kind() == "waffle_pi_arm") {
      robot_json = "{\"x\":" + fixed(object->pose.x, 4) + ",\"y\":" + fixed(object->pose.y, 4) + ",\"yaw\":" + fixed(object->pose.theta, 4) + "}";
    }
  }
  bool first = true;
  for (const auto* item : items()) {
    const BinSpec* bin = bin_containing(*item);
    const std::string state = item->held ? "held" : item->on_robot ? "on_robot" : bin ? "bin"
                              : layout_.work_area.contains(item->pose.x, item->pose.y) ? "work_area" : "floor";
    if (bin) {
      (bin->category == item->category ? correct : wrong) += 1;
    } else if (item->held || item->on_robot) {
      ++held;
    } else {
      ++remaining;
    }
    dropped += item->dropped ? 1 : 0;
    out << (first ? "" : ",") << "{\"id\":" << item->id << ",\"category\":\"" << category_name(item->category)
        << "\",\"variant\":\"" << item->variant << "\",\"x\":" << fixed(item->pose.x, 4)
        << ",\"y\":" << fixed(item->pose.y, 4) << ",\"z\":" << fixed(item->z, 4)
        << ",\"yaw\":" << fixed(item->pose.theta, 3) << ",\"lying\":" << (item->lying ? "true" : "false")
        << ",\"state\":\"" << state << "\",\"bin\":"
        << (bin ? std::string("\"") + category_name(bin->category) + "\"" : "null") << ",\"correct\":"
        << (bin ? (bin->category == item->category ? "true" : "false") : "null") << ",\"bin_error_mm\":"
        << (bin ? fixed(std::hypot(item->pose.x - bin->x, item->pose.y - bin->y) * 1000.0, 1) : "null")
        << ",\"dropped\":" << (item->dropped ? "true" : "false") << ",\"releases\":" << item->releases << "}";
    first = false;
  }
  out << "],\"obstacles\":[";
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    out << (i ? "," : "") << "{\"i\":" << i << ",\"x\":" << fixed(obstacles_[i].x, 4) << ",\"y\":" << fixed(obstacles_[i].y, 4)
        << ",\"yaw\":" << fixed(obstacles_[i].yaw, 4) << "}";
  }
  out << "],\"robot\":" << robot_json << ",\"summary\":{\"collisions\":" << obstacle_collisions_ << ",\"total\":" << items().size() << ",\"correct\":" << correct << ",\"wrong\":" << wrong
      << ",\"dropped\":" << dropped << ",\"held\":" << held << ",\"remaining\":" << remaining << "}";
  // 바구니 채움 (VLM·규칙 정책이 쓴다)
  out << ",\"bins\":[";
  bool first_bin = true;
  for (const auto& status : bin_status()) {
    out << (first_bin ? "" : ",") << "{\"bin\":\"" << category_name(status.category) << "\",\"count\":" << status.count
        << ",\"capacity\":" << status.capacity << ",\"full\":" << (status.full ? "true" : "false") << "}";
    first_bin = false;
  }
  out << "]}";
  return out.str();
}

srf::msgs::OccupancyGrid RecyclingWorld::truth_map(double resolution) const {
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  const double margin = 0.5;
  grid.info.resolution = resolution;
  grid.info.width = static_cast<std::uint32_t>(std::ceil((layout_.hall_x + 2 * margin) / resolution));
  grid.info.height = static_cast<std::uint32_t>(std::ceil((layout_.hall_y + 2 * margin) / resolution));
  grid.info.origin.position = {-margin, -margin, 0.0};
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(static_cast<std::size_t>(grid.info.width) * grid.info.height, -1);
  for (std::uint32_t j = 0; j < grid.info.height; ++j) {
    for (std::uint32_t i = 0; i < grid.info.width; ++i) {
      const double x = -margin + (i + 0.5) * resolution, y = -margin + (j + 0.5) * resolution;
      // 지도는 물체 없이 고정 구조물(미로 벽·기둥·수거함)만 담는다: 앞쪽 fixed_wall_count_ 개. 그 뒤는 장면마다 바뀌는 박스다.
      // 벽(두께 1~2 cm)이 셀(5 cm)보다 얇아서 셀 중심 한 점만 보면 가로 벽이 통째로 빠진다 → 셀과 겹치면 점유로 칠한다.
      bool occupied = false;
      const double reach = resolution / 2 - 1e-6;
      for (std::size_t k = 0; k < fixed_wall_count_ && k < walls().size(); ++k) {
        const auto& w = walls()[k];
        if (std::abs(x - w.center_x) <= w.half_x + reach && std::abs(y - w.center_y) <= w.half_y + reach && w.height > 0.05) {
          occupied = true;
          break;
        }
      }
      const bool inside = x > 0 && y > 0 && x < layout_.hall_x && y < layout_.hall_y;
      grid.data[static_cast<std::size_t>(j) * grid.info.width + i] = occupied ? 100 : inside ? 0 : -1;
    }
  }
  return grid;
}

srf::msgs::MapMarkers RecyclingWorld::default_markers() const {
  using srf::msgs::MapMarker;
  using srf::msgs::MapZone;
  srf::msgs::MapMarkers m;
  const auto marker = [&](const std::string& name, const std::string& kind, double x, double y, double z, double yaw,
                          srf::msgs::Vector3 scale, std::vector<srf::msgs::KeyValue> properties) {
    MapMarker item;
    item.name = name;
    item.kind = kind;
    item.pose.position = {x, y, z};
    item.pose.orientation = {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
    item.scale = scale;
    item.properties = std::move(properties);
    m.markers.push_back(item);
  };
  const auto rect = [&](const std::string& name, const std::string& kind, const Rect& r,
                        std::vector<srf::msgs::KeyValue> properties) {
    MapZone zone;
    zone.name = name;
    zone.kind = kind;
    zone.polygon = {{r.min_x, r.min_y, 0}, {r.max_x, r.min_y, 0}, {r.max_x, r.max_y, 0}, {r.min_x, r.max_y, 0}};
    zone.properties = std::move(properties);
    m.zones.push_back(zone);
  };
  const auto& L = layout_;
  marker("robot_home", "home", L.robot_start.x, L.robot_start.y, 0, L.robot_start.theta, {}, {{"role", "start"}});
  const auto& w = L.work_area;
  marker("work_mat", "pick", w.center_x(), w.center_y(), 0.002, 0, {w.max_x - w.min_x, w.max_y - w.min_y, 0},
         {{"role", "scatter_area"}});
  marker("work_mat_approach", "waypoint", L.work_approach.x, L.work_approach.y, 0, L.work_approach.theta, {}, {{"for", "work_mat"}});
  for (const auto& bin : L.bins) {
    const std::string c = category_name(bin.category);
    marker("bin_" + c, "drop", bin.x, bin.y, bin.height, 0, {bin.inner_x, bin.inner_y, bin.height},
           {{"category", c}, {"capacity", std::to_string(scene_.bin_capacity)}});
    // bin_<종류>_approach 는 적지 않는다: coordinator 가 통 위치에서 계산한다 (통 앞면에서 로봇 앞끝이 5 cm)
  }
  for (const auto& tag : L.tags) {  // AprilTag (tag36h11): 수거함 안쪽 뒷벽
    marker("tag_" + std::to_string(tag.id), "tag", tag.x, tag.y, tag.z, tag.yaw,
           {tag.size, tag.size, 0}, {{"family", "tag36h11"}, {"id", std::to_string(tag.id)}});
  }
  rect("robot_cell", "info", L.robot_cell, {});
  m.zones.back().owner = "robot";
  rect("bins_slow", "speed", {L.bins.front().x - 0.45, L.bins.front().y - 0.3, L.bins.back().x + 0.1, L.bins.back().y + 0.3},
       {{"speed_limit", "0.10"}});
  return m;
}

// 박스: 골판지 상자 (큰 면 · 좁은 면 · 위아래 면은 실제 사진에서 만든 텍스처). 지역 좌표 x = 큰 면 방향.
void RecyclingWorld::add_obstacle_instances(std::vector<render::Instance>& out) const {
  {

    const auto textured = [](const char* name) {
      render::Material m = render::solid({1, 1, 1}, 0.04F, 12.0F);
      m.texture = textures::get(name);
      return m;
    };
    static const auto big = render::make_box(kObstacleWidth, 0.002, kObstacleHeight);
    static const auto side = render::make_box(0.002, kObstacleThickness, kObstacleHeight);
    static const auto cap = render::make_box(kObstacleWidth, kObstacleThickness, 0.002);
    static const render::Material big_m = textured("photo/cardboard-obstacle/big"), side_m = textured("photo/cardboard-obstacle/side"),
                                  cap_m = textured("photo/cardboard-obstacle/plain");
    const double t = kObstacleThickness / 2, w = kObstacleWidth / 2;
    int index = 0;
    for (const auto& o : obstacles_) {
      const int id = kObstacleIdBase + index++;
      const Pose base = Pose::translation(o.x, o.y, 0.0) * Pose::yaw(o.yaw);
      out.push_back({big, base * Pose::translation(0, t - 0.001, kObstacleHeight / 2), big_m, id});
      out.push_back({big, base * Pose::translation(0, -t + 0.001, kObstacleHeight / 2), big_m, id});
      out.push_back({side, base * Pose::translation(w - 0.001, 0, kObstacleHeight / 2), side_m, id});
      out.push_back({side, base * Pose::translation(-w + 0.001, 0, kObstacleHeight / 2), side_m, id});
      out.push_back({cap, base * Pose::translation(0, 0, kObstacleHeight - 0.001), cap_m, id});
      out.push_back({cap, base * Pose::translation(0, 0, 0.001), cap_m, id});
    }
  }
}

void RecyclingWorld::add_render_instances(std::vector<render::Instance>& out, bool opaque) const {
  out.insert(out.end(), static_instances_.begin(), static_instances_.end());
  add_conveyor_render(out);
  // 바구니 상태 램프 (칸막이): 초록 여유 · 주황 하나 남음 · 빨강 꽉 참 · 파랑 깜빡임 = 작업자가 비우러 옴
  static const auto lamp = render::make_cylinder(0.035, 0.03, 20);
  const auto status = bin_status();
  for (std::size_t i = 0; i < status.size() && i < layout_.bins.size(); ++i) {
    const auto& st = status[i];
    render::Color color = st.full ? render::Color{0.95F, 0.12F, 0.1F}
                          : st.count >= st.capacity - 1 ? render::Color{1.0F, 0.6F, 0.05F}
                                                        : render::Color{0.15F, 0.85F, 0.25F};
    if (st.requested && std::fmod(time(), 1.0) < 0.5) {
      color = {0.2F, 0.5F, 1.0F};
    }
    render::Material light = render::solid(color);
    light.emissive = 0.95F;
    out.push_back({lamp, Pose::translation(8.585, layout_.bins[i].y + 0.3, 0.55) * Pose::axis_angle({0, 1, 0}, kPi / 2), light});
  }
  // 호출 버튼: 눌린 동안 6 mm 내려가고, 누른 뒤 1.5 초 불이 들어온다
  static const auto cap = render::make_cylinder(kButtonRadius, kButtonCap, 24);
  for (std::size_t i = 0; i < layout_.call_buttons.size() && i < buttons_.size(); ++i) {
    const auto& spec = layout_.call_buttons[i];
    render::Material m = render::solid(spec.color, 0.3F, 40);
    if (buttons_[i].lit_until > time()) m.emissive = 0.9F;
    const double z = layout_.call_panel_height + kButtonCap / 2 - (buttons_[i].down ? 0.006 : 0.0);
    out.push_back({cap, Pose::translation(spec.x, spec.y, z), m});
  }
  add_obstacle_instances(out);
  for (const auto& object : objects()) {
    if (const auto* visual = dynamic_cast<const VisualObject*>(object.get())) {
      visual->add_render(out, time());
    }
  }
  if (opaque) {
    // 3D truth 뷰: 유리·비닐 같은 투명 재질도 불투명하게 그려 뒤가 비쳐 보이지 않게 한다.
    for (auto& instance : out) {
      if (instance.material.see_through) continue;  // 투명 PET 병은 비친다
      instance.material.blend = render::Blend::Opaque;
      instance.material.opacity = 1.0F;
    }
  }
}

}  // namespace srf_recycling_ws::sim
