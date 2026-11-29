#include <string>
#include <vector>

#include "nodes/vlm/vlm.hpp"
#include "test_framework.hpp"

// VLM 맥락 한 줄은 학습(ml/vlm/vqa.py context_line)과 글자까지 같아야 한다 — ml/vlm/test_vqa.py 와 같은 값
SRF_TEST(vlm_marker_context_matches_training_format) {
  using srf_recycling_ws::MarkerBox;
  using srf_recycling_ws::norm_coord;
  const auto box = [](int x0, int y0, int x1, int y1) {
    return std::array<int, 4>{norm_coord(x0, 640), norm_coord(y0, 480), norm_coord(x1, 640), norm_coord(y1, 480)};
  };
  const std::string ctx = srf_recycling_ws::marker_context(
      {MarkerBox{"work_mat", "pick", box(72, 260, 411, 431)}, MarkerBox{"bin_can", "drop", box(500, 100, 600, 200)}});
  CHECK_EQ(std::string("Map markers in view: bin_can (drop) [781,208,938,417]; work_mat (pick) [113,542,642,898]."), ctx);
  CHECK_EQ(std::string("Map markers in view: none."), srf_recycling_ws::marker_context({}));
}

// 투영: 카메라 앞 1 m 바닥의 마커는 화면 아래쪽 가운데, 뒤에 있으면 안 보인다
SRF_TEST(vlm_project_marker) {
  srf::msgs::MapMarker m;
  m.name = "bin_can";
  m.kind = "drop";
  m.pose.position = {0.0, 0.0, 0.1};
  m.pose.orientation.w = 1.0;
  m.scale = {0.24, 0.24, 0.1};
  // optical: x 오른쪽, y 아래, z 앞. map 원점이 카메라 앞 1 m, 0.3 m 아래
  srf::msgs::Transform t;
  t.translation = {0.0, 0.3, 1.0};
  t.rotation = {0.7071067811865476, 0.0, 0.0, 0.7071067811865476};  // map z(위) → optical -y
  const auto px = srf_recycling_ws::project_marker(m, t, 465.6, 465.6, 320, 240, 640, 480);
  CHECK(px.has_value());
  if (px) {
    CHECK((*px)[0] < 320 && (*px)[2] > 320);  // 가운데를 걸친다
    CHECK((*px)[1] > 240);                    // 카메라보다 아래
  }
  t.translation = {0.0, 0.3, -1.0};  // 뒤
  CHECK(!srf_recycling_ws::project_marker(m, t, 465.6, 465.6, 320, 240, 640, 480).has_value());
}
