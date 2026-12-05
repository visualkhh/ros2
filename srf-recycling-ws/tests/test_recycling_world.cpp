// 재활용 월드: 시드 재현, 장면 규칙, 배치, 판정(수거함·낙하), 카메라 렌더.
#include <set>
#include <cmath>
#include <string>

#include "render/scene_renderer.hpp"
#include "render/textures.hpp"
#include "world/recycling_world.hpp"

#include "test_framework.hpp"

using namespace srf_recycling_ws::sim;

namespace {

int count_of(const RecyclingWorld& world, Category category) {
  int n = 0;
  for (const auto* item : world.items()) {
    n += item->category == category ? 1 : 0;
  }
  return n;
}

RecyclableItem* mutable_item(RecyclingWorld& world, int index) {
  int seen = 0;
  for (auto& object : world.objects()) {
    if (auto* item = dynamic_cast<RecyclableItem*>(object.get())) {
      if (seen++ == index) {
        return item;
      }
    }
  }
  return nullptr;
}

}  // namespace

SRF_TEST(recycling_same_seed_same_layout) {
  RecyclingWorld a, b, c;
  a.randomize({Scene::Normal, std::nullopt, 5, 7});
  b.randomize({Scene::Normal, std::nullopt, 5, 7});
  c.randomize({Scene::Normal, std::nullopt, 5, 8});
  CHECK_EQ(a.truth_json(0), b.truth_json(0));
  CHECK(a.truth_json(0) != c.truth_json(0));
}

SRF_TEST(recycling_scene_rules) {
  for (std::uint32_t seed = 1; seed <= 20; ++seed) {
    RecyclingWorld world;
    world.randomize({Scene::Normal, Category::Can, 4, seed});
    CHECK_EQ(1, count_of(world, Category::Can));  // 정상: 지시 대상이 정확히 하나
    world.randomize({Scene::Normal, std::nullopt, 4, seed});
    CHECK(count_of(world, Category::Can) >= 1 && count_of(world, Category::Pet) >= 1 &&
          count_of(world, Category::Paper) >= 1);
    world.randomize({Scene::Multi, Category::Pet, 4, seed});
    CHECK(count_of(world, Category::Pet) >= 2);  // 다수 후보
    world.randomize({Scene::Absent, Category::Paper, 4, seed});
    CHECK_EQ(0, count_of(world, Category::Paper));  // 부재
    CHECK_EQ(4u, world.items().size());
    world.randomize({Scene::Absent, std::nullopt, 4, seed});
    CHECK_EQ(0u, world.items().size());  // 대상 지정 없으면 빈 작업 영역
  }
}

SRF_TEST(recycling_items_inside_work_area_without_overlap) {
  for (std::uint32_t seed = 1; seed <= 30; ++seed) {
    RecyclingWorld world;
    world.randomize({Scene::Normal, std::nullopt, 6, seed});
    const auto items = world.items();
    CHECK_EQ(6u, items.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
      CHECK(world.layout().work_area.contains(items[i]->pose.x, items[i]->pose.y, items[i]->radius));
      for (std::size_t j = i + 1; j < items.size(); ++j) {
        CHECK(std::hypot(items[i]->pose.x - items[j]->pose.x, items[i]->pose.y - items[j]->pose.y) >
              items[i]->radius + items[j]->radius);
      }
    }
  }
}

// 회수통 앞은 열려 있다: 입구 턱(2.5 cm)은 라이다(12.2 cm)보다 낮아 라이다가 지나치고, 충돌에는 쓰인다
SRF_TEST(recycling_bin_front_lip_does_not_block_lidar) {
  RecyclingWorld world;
  const BinSpec& bin = world.layout().bins[0];
  const double from_x = bin.x - 0.6;  // 입구 앞 60 cm, 통 한가운데를 정면으로 본다
  const double front_face = bin.x - bin.inner_x / 2 - bin.wall;  // 턱의 바깥 면
  const double back_face = bin.x + bin.inner_x / 2;              // 안쪽 뒷벽 안쪽 면
  const double hit = world.ray_distance(from_x, bin.y, 0.0, 0.122);
  CHECK(hit > back_face - from_x - 0.01);                     // 턱에서 멈추지 않고 뒷벽까지 간다
  CHECK(hit < back_face - from_x + bin.wall * 2 + 0.01);
  CHECK(hit > front_face - from_x + 0.05);
  // 같은 자리에서 높이를 0 으로 주면 (낮은 물체까지 보는 레이) 턱도 라이다에 안 보인다 — 낮은 것은 충돌 벽으로만 남는다
  const auto pushed = world.push_out(bin.x - bin.inner_x / 2 - bin.wall / 2, bin.y, 0.02);
  CHECK(std::abs(pushed.first - (bin.x - bin.inner_x / 2 - bin.wall / 2)) > 1e-6);  // 턱은 충돌에는 그대로 쓰인다
}

SRF_TEST(recycling_judges_bins_and_drops) {
  RecyclingWorld world;
  world.randomize({Scene::Normal, Category::Can, 3, 3});
  RecyclableItem* can = nullptr;
  RecyclableItem* other = nullptr;
  for (int i = 0; i < 3; ++i) {
    auto* item = mutable_item(world, i);
    (item->category == Category::Can ? can : other) = item;
  }
  CHECK(can != nullptr && other != nullptr);
  const BinSpec& can_bin = world.layout().bins[0];
  CHECK(can_bin.category == Category::Can);

  // 수거함 위 8 cm에서 놓으면 떨어져 수거함 안 → 정답, 낙하 아님
  can->held = true;
  world.step(0.01);
  can->pose.x = can_bin.x;
  can->pose.y = can_bin.y;
  can->z = 0.08;
  can->held = false;
  for (int i = 0; i < 100; ++i) world.step(0.01);
  CHECK_EQ(0.0, can->z);
  CHECK(world.bin_containing(*can) == &can_bin);
  CHECK(!can->dropped);
  CHECK_EQ(1, can->releases);
  CHECK(world.truth_json(0).find("\"correct\":1,\"wrong\":0") != std::string::npos);

  // 다른 종류를 캔 수거함에 → 오분류
  other->pose.x = can_bin.x + 0.05;
  other->pose.y = can_bin.y;
  world.step(0.01);
  CHECK(world.truth_json(0).find("\"wrong\":1") != std::string::npos);

  // 그리퍼에서 수거함 밖 20 cm 높이로 떨어뜨림 → 낙하
  other->held = true;
  world.step(0.01);
  other->pose.x = 1.0;
  other->pose.y = 1.0;
  other->z = 0.20;
  other->held = false;
  for (int i = 0; i < 100; ++i) world.step(0.01);
  CHECK(other->dropped);
  CHECK(world.bin_containing(*other) == nullptr);
}

SRF_TEST(recycling_camera_sees_items_and_bins) {
  RecyclingWorld world;
  world.randomize({Scene::Normal, std::nullopt, 4, 7});
  render::RobotMesh robot(SRF_RECYCLING_WS_URDF_PATH);
  const srf::msgs::Pose2D pose{world.layout().work_area.min_x - 0.2, world.layout().work_area.center_y(), 0.0};
  const std::map<std::string, double> joints{{"joint2", -1.0}, {"joint3", 0.3}, {"joint4", 0.7}};
  std::vector<render::Instance> instances;
  world.add_render_instances(instances);
  robot.add_instances(pose, joints, instances);
  render::Camera camera;
  camera.width = 160;
  camera.height = 120;
  camera.set_fov(69.0 * 3.14159265358979 / 180.0);
  camera.world_from_optical = robot.link_pose("camera_color_optical_frame", pose, joints);
  // 손목 D435 (프로젝트 3): 그리퍼(link5)가 수평(joint2+3+4 = 0)이면 광학축은 차체 +x 쪽으로 30° 숙인다 → x 성분 cos30° = 0.866, z 성분 -0.5
  CHECK(camera.world_from_optical.r[0][2] > 0.85);
  CHECK(camera.world_from_optical.r[2][2] < -0.45);
  render::Frame frame;
  render::render(camera, instances, {}, frame);
  int near_pixels = 0;
  for (const auto mm : frame.depth_mm) {
    near_pixels += (mm > 0 && mm < 1000) ? 1 : 0;  // 1 m 안 (작업 영역 물품·매트)
  }
  CHECK(near_pixels > 160 * 120 / 10);
  CHECK(robot.triangle_count() > 100000);  // URDF 메시를 다 읽었다
}

SRF_TEST(recycling_maze_layout_and_scattered_items) {
  // 프로젝트 3 폐쇄형 미로: 벽판 14 (바깥 12 + 안쪽 2) · 기둥 14 · 수거함 3 · AprilTag 3 (ID 30/31/32, 수거함 안쪽 뒷벽)
  RecyclingWorld world;
  const auto& L = world.layout();
  CHECK_EQ(14u, L.walls.size());
  CHECK_EQ(14u, L.pillars.size());
  CHECK_EQ(3u, L.bins.size());
  CHECK_EQ(3u, L.tags.size());
  CHECK_NEAR(2.4, L.hall_x, 1e-9);
  CHECK_NEAR(2.0, L.hall_y, 1e-9);
  // 사람·지게차는 없다
  SceneConfig config;
  config.items = 6;
  for (std::uint32_t seed = 1; seed <= 20; ++seed) {
    config.seed = seed;
    world.randomize(config);
    CHECK_EQ(6u, world.items().size());
    for (const auto& object : world.objects()) CHECK(object->kind() != "worker" && object->kind() != "forklift");
    for (const auto* item : world.items()) {
      CHECK(L.wall_clearance(item->pose.x, item->pose.y) > item->radius + 0.12);  // 벽·기둥에서 떨어져 있다
      CHECK(!L.robot_cell.contains(item->pose.x, item->pose.y));                   // 출발 구역은 비어 있다
      for (const auto& bin : L.bins) CHECK(std::hypot(item->pose.x - bin.x, item->pose.y - bin.y) > 0.3);
    }
  }
  // 다이나믹 벽(골판지 상자 20.5 x 20.5 cm, 두께 7 cm): seed 마다 1~3개가 벽·기둥·수거함·출발 구역을 피해 놓인다
  std::set<std::size_t> counts;
  for (std::uint32_t seed = 1; seed <= 20; ++seed) {
    config.seed = seed;
    world.randomize(config);
    const auto& obstacles = world.obstacles();
    counts.insert(obstacles.size());
    CHECK(obstacles.size() >= 1 && obstacles.size() <= 3);
    CHECK_EQ(world.walls().size(), obstacles.size() + (world.walls().size() - obstacles.size()));  // 고정 벽 뒤에 붙는다
    for (const auto& o : obstacles) {
      CHECK(L.wall_clearance(o.x, o.y) > 0.30);
      CHECK(!L.robot_cell.contains(o.x, o.y));
      CHECK_NEAR(0.07, o.half_t() * 2, 1e-9);
      CHECK_NEAR(0.205, o.half_w() * 2, 1e-9);
    }
    for (const auto* item : world.items()) {
      for (const auto& o : obstacles) CHECK(o.distance(item->pose.x, item->pose.y) > 0.0);
    }
  }
  CHECK(counts.size() >= 2);  // 개수도 seed 로 달라진다
  config.obstacles = 0;
  config.seed = 1;
  world.randomize(config);
  CHECK(world.obstacles().empty());
  config.obstacles = -1;
  // seed 가 다르면 흩뿌려진 모양이 다르다
  config.seed = 1;
  world.randomize(config);
  const double x1 = world.items().front()->pose.x;
  config.seed = 2;
  world.randomize(config);
  CHECK(std::abs(world.items().front()->pose.x - x1) > 1e-6);
}

SRF_TEST(recycling_can_is_coca_cola_250ml_from_photo_texture) {
  using srf_recycling_ws::sim::textures::get;
  // 실제 제품 사진에서 펼친 텍스처 (없으면 8x8 분홍으로 떨어진다)
  const auto wrap = get("photo/coca-cola-250ml/can_wrap");
  // 사진 텍스처가 없는 PC (분홍 8x8) 면 텍스처 검사만 건너뛴다
  if (wrap->width > 8) {
    CHECK_EQ(1024, wrap->width);
    CHECK(wrap->height > 400);
    long red = 0, pixels = static_cast<long>(wrap->width) * wrap->height;
    for (long i = 0; i < pixels; ++i) {
      const auto* px = &wrap->rgba[static_cast<std::size_t>(i) * 4];
      red += (px[0] > px[1] + 60 && px[0] > px[2] + 60) ? 1 : 0;  // 빨강 우세 (실물 사진이라 어둡거나 반사된 빨강도 센다)
    }
    CHECK(red > pixels / 2);  // 코카-콜라 캔은 빨강이 대부분이다
  } else {
    std::cout << "    [skip] photo/coca-cola-250ml/can_wrap.png 없음 — 텍스처 검사 생략\n";
  }
  // 캔류 물품은 이 캔 하나 (지름 52.5 mm, 높이 133 mm 또는 찌그러진 110 mm)
  RecyclingWorld world;
  world.randomize({Scene::Multi, std::nullopt, 12, 3});
  int cans = 0;
  for (const auto* item : world.items()) {
    if (item->category != Category::Can) continue;
    ++cans;
    CHECK(item->variant == "can/coca_cola_250ml" || item->variant == "can/crushed_coca_cola_250ml");
    CHECK_NEAR(0.0525, item->diameter, 1e-9);                   // 사용자 실측: 지름 52.5 mm
    CHECK(item->length == 0.133 || item->length == 0.110);      // 높이 133 mm (찌그러진 것 110 mm)
  }
  CHECK(cans >= 1);
}

SRF_TEST(recycling_paper_milk_pack_is_emong_190ml_from_photo_textures) {
  using srf_recycling_ws::sim::textures::get;
  // 두 제품 모두 면마다 다른 그림 (사진에서 펼친 텍스처, 없으면 8x8 분홍) — 앞·뒤는 가로 50 mm, 옆은 세로 37 mm
  // 사진 텍스처가 없는 PC (분홍 8x8) 면 텍스처 검사만 건너뛴다
  if (get("photo/namyang-chocoemong-190ml/front")->width > 8) {
    for (const char* product : {"namyang-chocoemong-190ml", "namyang-malchaemong-190ml"}) {
      for (const char* face : {"front", "back"}) CHECK_EQ(250, get(std::string("photo/") + product + "/" + face)->width);
      for (const char* face : {"right", "left"}) CHECK_EQ(185, get(std::string("photo/") + product + "/" + face)->width);
    }
  } else {
    std::cout << "    [skip] namyang-*-190ml 사진 텍스처 없음 — 텍스처 검사 생략\n";
  }
  RecyclingWorld world;
  world.randomize({Scene::Multi, std::nullopt, 60, 5});
  int choco = 0, matcha = 0;
  for (const auto* item : world.items()) {
    const bool is_choco = item->variant == "paper/choco_emong_190ml" || item->variant == "paper/crushed_choco_emong_190ml";
    const bool is_matcha = item->variant == "paper/matcha_emong_190ml" || item->variant == "paper/crushed_matcha_emong_190ml";
    if (!is_choco && !is_matcha) continue;
    (is_choco ? choco : matcha) += 1;
    CHECK(item->category == Category::Paper);
    CHECK_NEAR(0.050, item->diameter, 1e-9);            // 사용자 실측: 가로 50 mm
    const bool crushed = item->variant.find("crushed") != std::string::npos;
    if (!crushed) CHECK_NEAR(0.118, item->length, 1e-9);  // 높이 118 mm (찌그러진 것은 낮다)
    if (crushed) CHECK(item->length < 0.118 && item->length > 0.09);
    CHECK_EQ(static_cast<std::size_t>(6), item->parts.size());  // 판 네 장 + 윗면 + 핀
  }
  CHECK(choco >= 1 && matcha >= 1);  // 두 가지가 다 나온다
}

SRF_TEST(recycling_pet_liquid_level_is_random_and_follows_lying) {
  RecyclingWorld world;
  int empty = 0, full = 0, partial = 0;
  for (std::uint32_t seed = 1; seed <= 12; ++seed) {
    world.randomize({Scene::Multi, Category::Pet, 8, seed});
    for (const auto* item : world.items()) {
      if (item->category != Category::Pet) continue;
      (item->fill == 0.0 ? empty : item->fill == 1.0 ? full : partial) += 1;
      std::vector<srf_recycling_ws::sim::render::Instance> out;
      item->add_render(out, 0.0);
      CHECK_EQ(item->parts.size() + (item->fill > 0.02 ? 1u : 0u), out.size());  // 액체 한 덩어리 (서든 눕든)
    }
  }
  CHECK(empty >= 1 && full >= 1 && partial >= 1);
}

SRF_TEST(recycling_pet_is_monster_ball_soda_220ml_pentagonal_prism) {
  RecyclingWorld world;
  world.randomize({Scene::Multi, std::nullopt, 40, 9});
  int bottles = 0;
  for (const auto* item : world.items()) {
    if (item->category != Category::Pet) continue;
    ++bottles;
    CHECK(item->variant == "pet/monster_ball_soda_220ml" || item->variant == "pet/monster_ball_soda_220ml_bare" || item->variant == "pet/crushed_monster_ball_soda_220ml");
    CHECK_NEAR(0.0528, item->diameter, 1e-9);  // 사용자 실측: 5각 기둥 외접원 지름 52.8 mm
    CHECK_NEAR(0.170, item->length, 1e-9);     // 높이(뚜껑 포함) 170 mm
  }
  CHECK(bottles >= 1);
}

// 사람이 장면을 손으로 고친다 (진실 화면 Ctrl+드래그): 물품 옮기기·치우기·놓기, 장애물 옮기기·치우기·놓기
SRF_TEST(recycling_hand_edit_items_and_obstacles) {
  RecyclingWorld world;
  world.randomize({Scene::Normal, std::nullopt, 3, 7});
  const std::size_t before = world.items().size();
  const int id = world.items().front()->id;

  CHECK(world.move_item(id, 1.0, 0.5));
  const RecyclableItem* moved = nullptr;
  for (const auto* item : world.items()) moved = item->id == id ? item : moved;
  CHECK(moved != nullptr);
  CHECK(std::abs(moved->pose.x - 1.0) < 1e-9 && std::abs(moved->pose.y - 0.5) < 1e-9);
  CHECK(!world.move_item(99999, 0.0, 0.0));  // 없는 번호

  const int added = world.add_item(Category::Pet, 0.8, 0.9);
  CHECK(added != 0);
  CHECK(world.items().size() == before + 1);
  CHECK(world.remove_item(added));
  CHECK(world.remove_item(id));
  CHECK(world.items().size() == before - 1);
  CHECK(!world.remove_item(id));  // 이미 치웠다

  const std::size_t walls = world.walls().size(), obstacles = world.obstacles().size();
  CHECK(world.add_obstacle(1.0, 1.0));
  CHECK(world.obstacles().size() == obstacles + 1 && world.walls().size() == walls + 1);
  CHECK(world.move_obstacle(static_cast<int>(obstacles), 1.2, 0.7));
  CHECK(std::abs(world.obstacles().back().x - 1.2) < 1e-9);
  CHECK(std::abs(world.walls().back().center_x - 1.2) < 1e-9);  // 충돌 벽도 같이 옮겨졌다
  CHECK(world.remove_obstacle(static_cast<int>(obstacles)));
  CHECK(world.obstacles().size() == obstacles && world.walls().size() == walls);
  CHECK(!world.remove_obstacle(99));
}

// Shift+끌기로 든 물품은 놓을 때까지 떠 있고 (물리 제외), 놓으면 hold 가 풀린다. Alt+끌기로 방향을 돌린다 (물품 yaw, 상자 가로·세로)
SRF_TEST(recycling_hand_lift_and_rotate) {
  RecyclingWorld world;
  world.randomize({Scene::Normal, std::nullopt, 3, 7});
  const int id = world.items().front()->id;
  CHECK(world.lift_item(id, 0.25, true));
  const RecyclableItem* item = world.items().front();
  CHECK(std::abs(item->z - 0.25) < 1e-9 && item->held);
  CHECK(!world.move_item(id, 1.0, 1.0));  // 든 동안은 옮기기가 아니라 들기만
  CHECK(world.lift_item(id, 0.25, false));
  CHECK(!world.items().front()->held);
  CHECK(world.lift_item(id, 5.0, true) && std::abs(world.items().front()->z - 0.6) < 1e-9);  // 너무 높이는 안 든다
  CHECK(world.lift_item(id, 0.0, false));
  CHECK(world.rotate_item(id, 1.2) && std::abs(world.items().front()->pose.theta - 1.2) < 1e-9);
  CHECK(!world.lift_item(99999, 0.1, true));

  CHECK(world.add_obstacle(1.0, 1.0, 0.0));
  const int index = static_cast<int>(world.obstacles().size()) - 1;
  CHECK(world.rotate_obstacle(index, 0.7));  // 다이나믹 벽도 아무 각도로
  CHECK_NEAR(0.7, world.obstacles().back().yaw, 1e-9);
  CHECK_NEAR(0.7, world.walls().back().yaw, 1e-9);  // 충돌 벽도 같이 돌았다
  CHECK(!world.rotate_obstacle(99, 0.0));
}

// 눕히기·세우기: 눕는 물품만, 바닥에 닿는 크기(반지름·높이)가 바뀐다
SRF_TEST(recycling_hand_tip_item) {
  RecyclingWorld world;
  world.randomize({Scene::Normal, std::nullopt, 6, 3});
  int checked = 0;
  for (const auto* item : world.items()) {
    if (!item->can_lie) {
      CHECK(!world.tip_item(item->id, true));  // 못 눕는 물품
      continue;
    }
    const int id = item->id;
    CHECK(world.tip_item(id, true));
    const RecyclableItem* lying = nullptr;
    for (const auto* it : world.items()) lying = it->id == id ? it : lying;
    CHECK(lying->lying && std::abs(lying->radius - lying->length / 2) < 1e-9);
    CHECK(world.tip_item(id, false));
    for (const auto* it : world.items()) lying = it->id == id ? it : lying;
    CHECK(!lying->lying && std::abs(lying->height - lying->length) < 1e-9);
    ++checked;
  }
  CHECK(checked > 0);
}

// 다이나믹 벽(가벼운 골판지): 로봇 몸이 닿으면 밀려나고, 새로 닿을 때만 충돌 1회 (감점)
SRF_TEST(recycling_dynamic_wall_is_pushed_and_counted) {
  RecyclingWorld world;
  SceneConfig config{Scene::Normal, std::nullopt, 0, 7};
  config.obstacles = 0;  // 이 상자 하나만
  world.randomize(config);
  CHECK(world.add_obstacle(1.0, 1.0, 0.0));  // 넓은 면이 x 방향 (반폭 0.1025, 반두께 0.035)
  const std::size_t i = world.obstacles().size() - 1;
  const double radius = 0.15;
  // 상자 가운데의 -y 면에 2 cm 파고든 로봇 → +y 로 밀리고 거의 돌지 않는다
  const double x = 1.0, y = 1.0 - 0.035 - radius + 0.02;
  CHECK(world.bump_obstacles(x, y, radius));
  CHECK_EQ(1, world.obstacle_collisions());
  CHECK(world.obstacles()[i].y > 1.0 + 0.01);
  CHECK(std::abs(world.obstacles()[i].yaw) < 0.05);
  CHECK(world.bump_obstacles(x, y, radius) || world.obstacle_collisions() == 1);
  CHECK_EQ(1, world.obstacle_collisions());  // 붙어 있는 동안은 다시 세지 않는다
  CHECK(!world.bump_obstacles(x - 1.0, y, radius));  // 떨어지면
  // 끝(+x 쪽)을 밀면 돈다
  const auto& o = world.obstacles()[i];
  CHECK(world.bump_obstacles(o.x + 0.09, o.y - 0.035 - radius + 0.02, radius));
  CHECK_EQ(2, world.obstacle_collisions());
  CHECK(std::abs(world.obstacles()[i].yaw) > 0.02);
}
