// object_marks: 검출 → 지도 마커 합치기 (다시 보이면 평균 · 보일 자리에서 3번 안 보이면 지움)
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
  // 10 cm 옆에 다시 → 평균 (같은 마커), 페트는 종류가 달라 새 마커
  c = merge_marks(marks, next, {{"can", "cola", {1.1, 1.0, 0.03}, 0.0, {}}, {"pet", "water", {1.05, 1.0, 0.03}, 0.0, {}}}, never);
  CHECK_EQ(3u, marks.size());
  CHECK_NEAR(1.05, marks[0].at.x, 1e-9);
  CHECK_EQ(2, marks[0].seen);
  CHECK_NEAR(0.2, marks[1].scale.x, 1e-9);  // 크기 모르는 것은 있던 크기를 둔다
  // 보일 자리인데 3번 안 보이면 지운다. 안 보일 자리 (never) 면 세지 않는다
  for (int i = 0; i < 2; ++i) c = merge_marks(marks, next, {}, always);
  CHECK_EQ(3u, marks.size());
  c = merge_marks(marks, next, {}, never);
  CHECK_EQ(3u, marks.size());
  c = merge_marks(marks, next, {{"pet", "water", {1.05, 1.0, 0.03}, 0.0, {}}}, always);
  CHECK_EQ(1u, marks.size());
  CHECK_EQ(std::string("pet"), marks[0].category);
  CHECK_EQ(2u, c.removed.size());
  CHECK_EQ(1u, c.changed.size());
  CHECK_EQ(0u, c.changed[0]);
}
