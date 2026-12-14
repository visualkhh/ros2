// object_marks: 검출 → 지도 마커 = 트랙 (다시 보이면 평균 · 후보 → 확정 → 유지 · 빈 자리 증거 / 본 비율로 지움)
#include "nodes/detect/detect_ignore.hpp"
#include "nodes/detect/gripper_mask.hpp"
#include "nodes/detect/object_marks.hpp"
#include "nodes/detect/perception.hpp"
#include "srf/tf/math.hpp"
#include "test_framework.hpp"

SRF_TEST(object_marks_average_and_forget) {
  using namespace srf_recycling_ws::detector;
  std::vector<Mark> marks;
  int next = 0;
  double at = 0.0;
  const auto empty = [](const Mark&) { return View::empty; };
  const auto never = [](const Mark&) { return View::hidden; };
  auto c = merge_marks(marks, next, {{"can", "cola", {1.0, 1.0, 0.03}, 0.0, {}}, {"obstacle", "box", {2.0, 0.0, 0.1}, 0.0, {0.2, 0.3, 0.2}}}, never, at += 0.1);
  CHECK_EQ(2u, marks.size());
  CHECK_EQ(2u, c.changed.size());
  CHECK_EQ(2u, c.ids.size());
  CHECK_EQ(std::string("item_can_0"), mark_name(marks[0]));
  CHECK_EQ(std::string("box_1"), mark_name(marks[1]));
  CHECK_EQ(std::string("tentative"), marks[0].state);
  // 10 cm 옆에 다시 → 평균 (같은 마커). 페트도 그 자리면 같은 물체 (물품끼리 종류 헛갈림) — 본 횟수가 많은 캔으로 둔다
  c = merge_marks(marks, next, {{"can", "cola", {1.1, 1.0, 0.03}, 0.0, {}}, {"pet", "water", {1.05, 1.0, 0.03}, 0.0, {}}}, never, at += 0.1);
  CHECK_EQ(2u, marks.size());
  CHECK_NEAR(1.05, marks[0].at.x, 1e-9);  // (1.0+1.1)/2 → 페트 1.05 와 평균
  CHECK_EQ(3, marks[0].seen);
  CHECK_EQ(2, marks[0].hits);  // 한 장에 두 번 → 한 장
  CHECK_EQ(0, c.ids[0]);
  CHECK_EQ(0, c.ids[1]);
  CHECK_EQ(std::string("can"), marks[0].category);
  CHECK_EQ(std::string("confirmed"), marks[0].state);  // 두 장 → 확정
  CHECK_NEAR(0.2, marks[1].scale.x, 1e-9);  // 크기 모르는 것은 있던 크기를 둔다
  // 페트로 두 번 더 보이면 페트가 많다 → 이름이 바뀐다 (옛 이름 item_can_0 은 지운다)
  c = merge_marks(marks, next, {{"pet", "water", {1.07, 1.0, 0.03}, 0.0, {}}}, never, at += 0.1);
  c = merge_marks(marks, next, {{"pet", "water", {1.07, 1.0, 0.03}, 0.0, {}}}, never, at += 0.1);
  CHECK_EQ(std::string("pet"), marks[0].category);
  CHECK_EQ(1u, c.removed.size());
  CHECK_EQ(std::string("item_can_0"), c.removed[0]);
  // 따로 생긴 두 마커가 12 cm 안으로 다가오면 하나로 (많이 본 쪽에)
  c = merge_marks(marks, next, {{"paper", "milk", {1.30, 1.0, 0.03}, 0.0, {}}}, never, at += 0.1);
  CHECK_EQ(3u, marks.size());
  marks[2].at.x = 1.15;
  c = merge_marks(marks, next, {}, never, at += 0.1);
  CHECK_EQ(2u, marks.size());
  CHECK_EQ(std::string("pet"), marks[0].category);
  CHECK_EQ(6, marks[0].seen);
  // 안 보일 자리 (hidden) 면 오래 지나도 세지 않는다
  for (int i = 0; i < 50; ++i) c = merge_marks(marks, next, {}, never, at += 0.1);
  CHECK_EQ(2u, marks.size());
  // 보일 자리에서 depth 가 바닥만 본다 (빈 자리) — empty_frames 장 · empty_s 넘게면 지운다 (한 장으로는 안 지운다)
  c = merge_marks(marks, next, {}, empty, at += 0.1);
  CHECK_EQ(2u, marks.size());
  CHECK_EQ(std::string("coasting"), marks[0].state);
  for (int i = 0; i < 9; ++i) c = merge_marks(marks, next, {}, empty, at += 0.1);
  CHECK_EQ(0u, marks.size());
  Mark one;
  one.id = 3, one.category = "can";
  const auto json = tracks_json({one});
  CHECK_EQ(1u, json.as_array().size());
  CHECK_EQ(std::string("item_can_3"), json.as_array()[0]["name"].as_string());
}

// 실기처럼 깜빡이는 검출 (3장 중 1장, 10 장/s): 트랙이 끊기지 않는다 — 놓친 장에 depth 덩어리가 있어도, depth 를 못 써도
SRF_TEST(object_marks_flicker_keeps_track) {
  using namespace srf_recycling_ws::detector;
  for (const View missed : {View::present, View::unknown}) {
    std::vector<Mark> marks;
    int next = 0;
    int births = 0;
    for (int i = 0; i < 100; ++i) {  // 10 s
      std::vector<Sighting> s;
      if (i % 3 == 0) s.push_back({"pet", "water", {1.0 + 0.01 * (i % 2), 1.0, 0.05}, 0.0, {}});
      const int before = next;
      merge_marks(marks, next, s, [&](const Mark&) { return missed; }, 0.1 * i);
      births += next - before;
      CHECK_EQ(1u, marks.size());
    }
    CHECK_EQ(1, births);  // 한 번도 지웠다 다시 만들지 않았다
    CHECK(marks[0].confirmed);
  }
  // depth 를 못 쓰는데 검출이 끊겼다: forget_s (1.5 s) 동안은 두고, 넘으면 지운다
  std::vector<Mark> marks;
  int next = 0;
  for (int i = 0; i < 3; ++i) merge_marks(marks, next, {{"pet", "water", {1.0, 1.0, 0.05}, 0.0, {}}}, [](const Mark&) { return View::unknown; }, 0.1 * i);
  int left = -1;
  for (int i = 3; i < 40 && left < 0; ++i) {
    merge_marks(marks, next, {}, [](const Mark&) { return View::unknown; }, 0.1 * i);
    if (marks.empty()) left = i - 3;
  }
  CHECK(left >= 15 && left <= 16);
}

// 헛 검출 한 장: 확정되지 않고 confirm_frames 장 뒤에 지운다. depth 덩어리 (바닥 위 다른 것) 로는 후보를 살리지 않는다
SRF_TEST(object_marks_single_false_detection) {
  using namespace srf_recycling_ws::detector;
  std::vector<Mark> marks;
  int next = 0;
  const TrackRules rules;
  merge_marks(marks, next, {{"can", "cola", {1.0, 1.0, 0.03}, 0.0, {}}}, [](const Mark&) { return View::present; }, 0.0, rules);
  for (int i = 1; i < rules.confirm_frames - 1; ++i) {
    merge_marks(marks, next, {}, [](const Mark&) { return View::present; }, 0.1 * i, rules);
    CHECK_EQ(1u, marks.size());
    CHECK(!marks[0].confirmed);
  }
  const auto c = merge_marks(marks, next, {}, [](const Mark&) { return View::present; }, 1.0, rules);
  CHECK_EQ(0u, marks.size());
  CHECK_EQ(std::string("item_can_0"), c.removed[0]);
}

// 정말 치운 물체: 검출이 끊기고 depth 가 그 자리에 바닥만 본다 → 1 s 안에 지운다
SRF_TEST(object_marks_removed_object_forgotten) {
  using namespace srf_recycling_ws::detector;
  std::vector<Mark> marks;
  int next = 0;
  for (int i = 0; i < 10; ++i) merge_marks(marks, next, {{"paper", "milk", {1.0, 1.0, 0.03}, 0.0, {}}}, [](const Mark&) { return View::hidden; }, 0.1 * i);
  CHECK(marks[0].confirmed);
  int left = -1;
  for (int i = 10; i < 30 && left < 0; ++i) {
    merge_marks(marks, next, {}, [](const Mark&) { return View::empty; }, 0.1 * i);
    if (marks.empty()) left = i - 10;
  }
  CHECK(left >= 2 && left <= 9);  // empty_frames 3 · empty_s 0.7
}

// 기억 마커 (직접 넣은 것): 같은 목록 · 같은 발행 모양, 검출과 짝짓지 않고 자동으로 지우지 않는다
SRF_TEST(object_marks_memory_marks) {
  using namespace srf_recycling_ws::detector;
  std::vector<Mark> marks;
  int next = 0;
  const auto k = remember_mark(marks, next, "bin_approach", "bin", {1.0, 1.0, 0.0}, 0.5);
  CHECK_EQ(std::string("memory_bin_approach"), mark_name(marks[k]));
  CHECK_EQ(std::string("memory_bin_approach"), map_marker(marks[k]).name);
  CHECK_EQ(0u, remember_mark(marks, next, "bin_approach", "bin", {1.2, 1.0, 0.0}));  // 같은 이름 → 고친다
  CHECK_NEAR(1.2, marks[0].at.x, 1e-9);
  for (int i = 0; i < 30; ++i) merge_marks(marks, next, {{"can", "cola", {1.2, 1.0, 0.03}, 0.0, {}}}, [](const Mark&) { return View::empty; }, 0.1 * i);
  CHECK_EQ(2u, marks.size());  // 캔은 따로 트랙이 되고, 기억 마커는 빈 자리여도 남는다
  CHECK_EQ(std::string("memory_bin_approach"), mark_name(marks[0]));
  CHECK(forget_mark(marks, "bin_approach"));
  CHECK(!forget_mark(marks, "bin_approach"));
  CHECK_EQ(1u, marks.size());
}

SRF_TEST(object_marks_on_floor) {
  using namespace srf_recycling_ws::detector;
  srf::msgs::OccupancyGrid map;  // 4 x 3 칸 (0.1 m), 가운데 줄만 빈 칸 · 오른쪽 끝은 벽
  map.info.resolution = 0.1;
  map.info.width = 4;
  map.info.height = 3;
  map.data = {-1, -1, -1, -1,  0, 0, 0, 100,  -1, -1, -1, -1};
  CHECK(on_floor(map, 0.15, 0.15));   // 빈 칸
  CHECK(!on_floor(map, 0.35, 0.15));  // 벽 칸에 겹쳤다 (옆이 빈 칸이어도 버린다)
  CHECK(!on_floor(map, 0.15, 0.05));  // 모르는 칸 (-1)
  CHECK(!on_floor(map, 0.15, -0.5));  // 지도 밖
  CHECK(!on_floor(map, 0.9, 0.15));   // 지도 밖 (오른쪽)
  CHECK(on_floor(srf::msgs::OccupancyGrid{}, 5.0, 5.0));  // 지도가 없으면 거르지 않는다
}

SRF_TEST(gripper_mask_covers_fingers_not_gap) {
  using namespace srf_recycling_ws::detector;
  // 오목 (ㄷ 자): 가운데 틈은 덮지 않는다
  const std::vector<Polygon> u{{{0, 0}, {300, 0}, {300, 1000}, {200, 1000}, {200, 100}, {100, 100}, {100, 1000}, {0, 1000}}};
  CHECK_NEAR(1.0, covered({0, 200, 100, 900}, u), 1e-9);
  CHECK_NEAR(0.0, covered({110, 200, 190, 900}, u), 1e-9);
  // 상자는 반이 마스크 (x<100) 에 걸쳤지만 윤곽은 마스크 밖 (x 120~190) — 윤곽으로 세면 안 덮였다
  CHECK(covered({50, 200, 190, 900}, u, {{120, 200}, {190, 200}, {190, 900}, {120, 900}}) < 0.01);
  CHECK(covered({50, 200, 190, 900}, u) > 0.3);
  // 실기 측정 (2026-12-09 pak): 가장 가까운 벌림을 고른다. 화면 아래 가운데는 그리퍼, 위 가운데 (바닥) 는 아니다
  const GripperMask mask(SRF_RECYCLING_WS_GRIPPER_MASK);
  CHECK(!mask.empty());
  for (const double grip : {0.0, 0.009, 0.019}) {
    CHECK(covered({450, 900, 550, 990}, mask.at(grip)) > 0.9);
    CHECK(covered({450, 100, 550, 300}, mask.at(grip)) < 0.01);
    CHECK(covered({450, 900, 550, 990}, mask.depth_at(grip)) > 0.5);  // depth 영상 좌표 마스크도 같은 자리 (화각 환산)
    CHECK(covered({450, 100, 550, 300}, mask.depth_at(grip)) < 0.01);
  }
  CHECK(GripperMask("/nonexistent.json").empty());
}

SRF_TEST(detect_ignore_per_class) {
  using srf_recycling_ws::detector::DetectIgnore;
  const auto json = srf::Json::parse(R"({"gripper_mask_cover": 0.5, "default": {"min_box_area": 6000},
    "classes": {"pet": {"min_box_area": 8000}, "pet/monster_ball_soda_220ml": {"enabled": true}, "obstacle/gripper": {"enabled": false}, "bin/can": {"min_box_area": 0}}})");
  CHECK(json.has_value());
  const auto d = DetectIgnore::parse(*json);
  CHECK_NEAR(0.5, d.mask_cover, 1e-9);
  CHECK(d.drop("can", "coca_cola_250ml", 5940));                  // default 6000
  CHECK(!d.drop("can", "coca_cola_250ml", 6100));
  CHECK(d.drop("pet", "monster_ball_soda_220ml_bare", 7000));     // 종류 전체 8000
  CHECK(!d.drop("pet", "monster_ball_soda_220ml", 7000));         // 클래스: 빠진 넓이는 default 6000
  CHECK(d.drop("obstacle", "gripper", 1e6));                       // enabled: false — 받지 않는다
  CHECK(!d.drop("bin", "can", 10));
  CHECK_NEAR(0.6, DetectIgnore::parse(*srf::Json::parse("{}")).mask_cover, 1e-9);  // 빈 파일: 마스크 덮임 0.6, 거르지 않는다
  CHECK(!DetectIgnore::parse(*srf::Json::parse("{}")).drop("pet", "x", 1));
  // 파일 하나 = rgb + depth
  const auto f = DetectIgnore::from_file(*srf::Json::parse(R"({"rgb": {"default": {"min_box_area": 7}}, "depth": {"max_footprint_m": 0.3, "min_pixels": 9, "min_footprint_m": 0.04, "min_seen": 3, "merge_overlap": false, "keepout": false, "require_yolo": true, "max_marker_height_m": 0.26, "floor_fit": true}})"));
  CHECK(f.drop("pet", "x", 1));
  CHECK_NEAR(0.3, f.depth.max_footprint, 1e-9);
  CHECK_EQ(9, f.depth.min_pixels);
  CHECK_EQ(3, f.depth.min_seen);
  CHECK(f.depth.min_footprint > 0.039 && f.depth.min_footprint < 0.041);
  CHECK_EQ(0.0, f.depth.min_height);  // 빠지면 0 (안 거른다)
  CHECK(!f.depth.merge_overlap);
  CHECK(!f.depth.keepout);
  CHECK(f.depth.require_yolo);
  CHECK(std::abs(f.depth.max_marker_height - 0.26) < 1e-9);
  CHECK(f.depth.floor_fit);
  CHECK(!DetectIgnore::from_file(*srf::Json::parse("{}")).depth.require_yolo);  // 기본은 안 본다
  CHECK(DetectIgnore::from_file(*srf::Json::parse("{}")).depth.keepout);  // 기본은 깐다
  CHECK(DetectIgnore::from_file(*srf::Json::parse("{}")).depth.merge_overlap);  // 기본은 합친다
  CHECK(DetectIgnore::from_file(*srf::Json::parse("{}")).depth.gripper_mask);  // 빠진 값은 기본
}

SRF_TEST(detect_ignore_max_box_area) {
  using srf_recycling_ws::detector::DetectIgnore;
  const auto json = srf::Json::parse(R"({"default": {"min_box_area": 6000, "max_box_area": 0},
    "classes": {"pet": {"max_box_area": 300000}, "pet/monster_ball_soda_220ml": {"max_box_area": 500000}, "can/coca_cola_250ml": {"max_box_area": 300000}}})");
  CHECK(json.has_value());
  const auto d = DetectIgnore::parse(*json);
  CHECK(d.drop("can", "coca_cola_250ml", 750000));                 // 큰 상자 (손목 화면 75%) 버림
  CHECK(!d.drop("can", "coca_cola_250ml", 300000));                // 같으면 받는다
  CHECK(!d.drop("bin", "can", 900000));                            // default 0 = 끔
  CHECK(!d.drop("pet", "monster_ball_soda_220ml", 400000));         // 클래스 500000 이 종류 300000 보다 먼저
  CHECK(d.drop("pet", "monster_ball_soda_220ml_bare", 400000));     // 종류 전체 300000
  CHECK(d.drop("pet", "monster_ball_soda_220ml_bare", 5000));       // min 은 그대로
  CHECK(!DetectIgnore::parse(*srf::Json::parse("{}")).drop("pet", "x", 1e6));  // 키 없음 = 끔
}

// find_shapes: 깊이만으로 바닥 위 덩어리를 3D 상자로 — 위에서 내려다보는 카메라 (바닥 0.50 m), 가운데 20×10 화소 상자 (윗면 0.40 m = 높이 10 cm)
SRF_TEST(find_shapes_from_depth_only) {
  using namespace srf_recycling_ws::detector;
  DepthCamera cam;
  cam.fx = cam.fy = 100.0, cam.cx = 50.0, cam.cy = 40.0, cam.width = 100, cam.height = 80;
  std::vector<std::uint16_t> mm(100 * 80, 500);
  for (int y = 30; y < 40; ++y)
    for (int x = 30; x < 50; ++x) mm[static_cast<std::size_t>(y * 100 + x)] = 400;
  srf::msgs::Transform base_from_optical;
  base_from_optical.translation = {0.0, 0.0, 0.49};
  base_from_optical.rotation = {1.0, 0.0, 0.0, 0.0};  // 광학 z (앞) → base -z (아래)
  const auto shapes = find_shapes(mm, cam, base_from_optical, -0.01);
  CHECK_EQ(1u, shapes.size());
  CHECK(std::abs(shapes[0].height - 0.10) < 0.02);
  CHECK(shapes[0].footprint[1] > shapes[0].footprint[0]);  // 긴 변이 짧은 변보다 길다
  CHECK(find_shapes(std::vector<std::uint16_t>(100 * 80, 500), cam, base_from_optical, -0.01).empty());  // 바닥만: 없다
}

SRF_TEST(fit_floor_removes_tilted_floor) {
  // 실제 카메라가 모델보다 4° 롤 — 모델 자세로 보면 바닥 한쪽이 2 cm 가까이 떠 덩어리로 잡힌다. 바닥 평면 맞춤 뒤에는 없고, 10 cm 상자는 그대로
  using namespace srf_recycling_ws::detector;
  DepthCamera cam;
  cam.fx = cam.fy = 60.0  /* 넓은 화각 — 4° 롤이면 화면 끝 바닥이 ±2.9 cm */, cam.cx = 50.0, cam.cy = 40.0, cam.width = 100, cam.height = 80;
  srf::msgs::Transform model;
  model.translation = {0.0, 0.0, 0.49};
  model.rotation = {1.0, 0.0, 0.0, 0.0};
  srf::msgs::Transform truth = model;
  truth.rotation = srf::tfmath::multiply(srf::tfmath::from_axis_angle({1, 0, 0}, 4.0 * M_PI / 180.0), model.rotation);
  std::vector<std::uint16_t> mm(100 * 80);
  for (int y = 0; y < 80; ++y)
    for (int x = 0; x < 100; ++x) {
      const auto dir = srf::tfmath::rotate(truth.rotation, srf::msgs::Vector3{(x - 50.0) / 60.0, (y - 40.0) / 60.0, 1.0});
      const double top = (x >= 30 && x < 50 && y >= 30 && y < 40) ? 0.09 : -0.01;  // 상자 윗면 10 cm
      mm[static_cast<std::size_t>(y * 100 + x)] = static_cast<std::uint16_t>(std::lround((top - 0.49) / dir.z * 1000.0));
    }
  std::vector<std::uint16_t> floor_only(mm);
  for (int y = 30; y < 40; ++y)
    for (int x = 30; x < 50; ++x) {
      const auto dir = srf::tfmath::rotate(truth.rotation, srf::msgs::Vector3{(x - 50.0) / 60.0, (y - 40.0) / 60.0, 1.0});
      floor_only[static_cast<std::size_t>(y * 100 + x)] = static_cast<std::uint16_t>(std::lround((-0.01 - 0.49) / dir.z * 1000.0));
    }
  CHECK(!find_shapes(floor_only, cam, model, -0.01, 1e9, 0.45, 20).empty());  // 고치기 전: 뜬 바닥이 덩어리
  const auto fixed = fit_floor(mm, cam, model, -0.01);
  CHECK(fixed.has_value());
  CHECK(find_shapes(floor_only, cam, *fixed, -0.01, 1e9, 0.45, 20).empty());
  const auto shapes = find_shapes(mm, cam, *fixed, -0.01, 1e9, 0.45, 20);
  CHECK_EQ(1u, shapes.size());
  CHECK(!shapes.empty() && std::abs(shapes[0].height - 0.10) < 0.02);
}

SRF_TEST(locate_point_uses_lens_parallax) {
  // 깊이 렌즈가 컬러보다 +15 mm 옆: 컬러 화면 가운데 30 cm 점은 깊이 영상에서 fx·0.015/0.3 ≈ 16 px 왼쪽에 비친다
  using namespace srf_recycling_ws::detector;
  Frame f;
  f.color.width = 640, f.color.height = 360;
  f.depth.width = 640, f.depth.height = 360, f.depth.encoding = "16UC1", f.depth.step = 1280;
  f.depth.data.assign(1280 * 360, 0);
  const double d_fx = 320.0 / std::tan(f.model.depth_hfov_deg * 3.14159265358979323846 / 360.0);
  const int u0 = static_cast<int>(320.0 - d_fx * 0.015 / 0.3);
  for (int v = 0; v < 360; ++v)
    for (int u = 0; u < 640; ++u) {
      const int mm = (std::abs(u - u0) <= 4 && std::abs(v - 180) <= 4) ? 300 : 1000;
      f.depth.data[static_cast<std::size_t>(v) * 1280 + static_cast<std::size_t>(u) * 2] = static_cast<std::uint8_t>(mm & 0xff);
      f.depth.data[static_cast<std::size_t>(v) * 1280 + static_cast<std::size_t>(u) * 2 + 1] = static_cast<std::uint8_t>(mm >> 8);
    }
  srf::msgs::Transform depth_pose;
  depth_pose.translation.x = 0.015;
  f.base_from_depth = depth_pose;
  const auto p = locate_point(f, {490, 480, 510, 520}, 0.0);  // 컬러 가운데 작은 상자, 가장 가까운 면
  CHECK(p.has_value());
  CHECK(std::abs(p->z - 0.30) < 0.01);  // 시차를 빼먹으면 상자 뒤 바닥 (1 m) 을 잰다
  CHECK(std::abs(p->x) < 0.01);
}
