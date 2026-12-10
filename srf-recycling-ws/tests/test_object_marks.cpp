// object_marks: 검출 → 지도 마커 합치기 (다시 보이면 평균 · 보일 자리에서 kMissesToForget 번 안 보이면 지움)
#include "nodes/detect/detect_ignore.hpp"
#include "nodes/detect/gripper_mask.hpp"
#include "nodes/detect/object_marks.hpp"
#include "test_framework.hpp"

SRF_TEST(object_marks_average_and_forget) {
  using namespace srf_recycling_ws::detector;
  std::vector<Mark> marks;
  int next = 0;
  const auto always = [](const Mark&) { return true; };
  const auto never = [](const Mark&) { return false; };
  auto c = merge_marks(marks, next, {{"can", "cola", {1.0, 1.0, 0.03}, 0.0, {}}, {"obstacle", "box", {2.0, 0.0, 0.1}, 0.0, {0.2, 0.3, 0.2}}}, always);
  CHECK_EQ(2u, marks.size());
  CHECK_EQ(2u, c.changed.size());
  CHECK_EQ(std::string("item_can_0"), mark_name(marks[0]));
  CHECK_EQ(std::string("box_1"), mark_name(marks[1]));
  // 10 cm 옆에 다시 → 평균 (같은 마커). 페트도 그 자리면 같은 물체 (물품끼리 종류 헛갈림) — 본 횟수가 많은 캔으로 둔다
  c = merge_marks(marks, next, {{"can", "cola", {1.1, 1.0, 0.03}, 0.0, {}}, {"pet", "water", {1.05, 1.0, 0.03}, 0.0, {}}}, never);
  CHECK_EQ(2u, marks.size());
  CHECK_NEAR(1.05, marks[0].at.x, 1e-9);  // (1.0+1.1)/2 → 페트 1.05 와 평균
  CHECK_EQ(3, marks[0].seen);
  CHECK_EQ(std::string("can"), marks[0].category);
  CHECK_NEAR(0.2, marks[1].scale.x, 1e-9);  // 크기 모르는 것은 있던 크기를 둔다
  // 페트로 두 번 더 보이면 페트가 많다 → 이름이 바뀐다 (옛 이름 item_can_0 은 지운다)
  c = merge_marks(marks, next, {{"pet", "water", {1.07, 1.0, 0.03}, 0.0, {}}}, never);
  c = merge_marks(marks, next, {{"pet", "water", {1.07, 1.0, 0.03}, 0.0, {}}}, never);
  CHECK_EQ(std::string("pet"), marks[0].category);
  CHECK_EQ(1u, c.removed.size());
  CHECK_EQ(std::string("item_can_0"), c.removed[0]);
  // 따로 생긴 두 마커가 12 cm 안으로 다가오면 하나로 (많이 본 쪽에)
  c = merge_marks(marks, next, {{"paper", "milk", {1.30, 1.0, 0.03}, 0.0, {}}}, never);
  CHECK_EQ(3u, marks.size());
  marks[2].at.x = 1.15;
  c = merge_marks(marks, next, {}, never);
  CHECK_EQ(2u, marks.size());
  CHECK_EQ(std::string("pet"), marks[0].category);
  CHECK_EQ(6, marks[0].seen);
  // 보일 자리인데 kMissesToForget 번 안 보이면 지운다. 안 보일 자리 (never) 면 세지 않는다
  for (int i = 0; i < kMissesToForget; ++i) c = merge_marks(marks, next, {}, always);
  CHECK_EQ(0u, marks.size());
  CHECK_EQ(2u, c.removed.size());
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
  // 실기 측정 (2026-12-09 pak): 가장 가까운 벌림을 고른다. 화면 아래 가운데는 그리퍼, 위 가운데 (바닥) 는 아니다
  const GripperMask mask(SRF_RECYCLING_WS_GRIPPER_MASK);
  CHECK(!mask.empty());
  for (const double grip : {0.0, 0.009, 0.019}) {
    CHECK(covered({450, 900, 550, 990}, mask.at(grip)) > 0.9);
    CHECK(covered({450, 100, 550, 300}, mask.at(grip)) < 0.01);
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
}
