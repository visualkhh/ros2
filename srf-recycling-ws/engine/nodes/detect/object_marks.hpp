#pragma once

#include <functional>
#include <string>
#include <vector>

#include "srf/msgs.hpp"

// 검출한 물품·박스를 지도 마커로 (object_detector 가 map_marker 에 바로 올린다 — 휘발성, owner=object_detector).
//   같은 종류가 가까이 (물품 15 cm · 박스 25 cm) 다시 보이면 자리를 평균으로 고친다.
//   보여야 할 자리 (화면 안 · 카메라 거리 안) 인데 연달아 3번 안 보이면 지운다.
namespace srf_recycling_ws::detector {

struct Mark {
  int id = 0;
  std::string category;  // can | pet | paper | obstacle
  std::string label;
  srf::msgs::Vector3 at;  // 지도 (map) — 물체 가운데
  double yaw = 0.0;       // 지도에서 긴 축 (박스는 본 방향)
  srf::msgs::Vector3 scale;
  int seen = 1;
  int misses = 0;
};

struct Sighting {
  std::string category, label;
  srf::msgs::Vector3 at;
  double yaw = 0.0;
  srf::msgs::Vector3 scale;  // 0 이면 모른다 (Pi: 깊이가 없다) — 있던 크기를 둔다
};

constexpr int kMissesToForget = 3;

// 마커 이름: item_<종류>_<번호> · box_<번호>
std::string mark_name(const Mark& mark);

struct MarkChanges {
  std::vector<std::size_t> changed;  // 넣거나 고친 마커 (marks 안 번호)
  std::vector<std::string> removed;  // 지운 마커 이름
};
// 한 장의 검출을 합친다. should_see(mark): 이 영상에 보여야 할 자리인가 (놓침을 셀지)
MarkChanges merge_marks(std::vector<Mark>& marks, int& next_id, const std::vector<Sighting>& sightings,
                        const std::function<bool(const Mark&)>& should_see);

}  // namespace srf_recycling_ws::detector
