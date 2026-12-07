#pragma once

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "srf/msgs.hpp"

// 검출한 물품·박스를 지도 마커로 (object_detector 가 map_marker 에 바로 올린다 — 휘발성, owner=object_detector).
//   가까이 (물품 15 cm · 박스 25 cm) 다시 보이면 같은 물체 — 자리를 평균으로 고친다. 물품끼리는 종류가 달라도 (캔·페트 헛갈림) 같은 물체로 보고
//   본 횟수가 많은 종류를 쓴다. 겹친 마커 둘 (물품끼리 · 박스끼리) 은 하나로 합친다.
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
  std::map<std::string, int> votes;  // 종류별로 본 횟수 — 가장 많은 것이 category
};

struct Sighting {
  std::string category, label;
  srf::msgs::Vector3 at;
  double yaw = 0.0;
  srf::msgs::Vector3 scale;  // 0 이면 모른다 (Pi: 깊이가 없다) — 있던 크기를 둔다
};

constexpr int kMissesToForget = 2;  // 보여야 할 자리 (화면 안 · 거리 안) 에서 두 번 안 보이면 없는 것 (벽이면 벽 뒤도)

// 지도 (map) 점이 바닥 위인가: 지도 안이고 그 칸이나 바로 옆 칸이 빈 칸 (0~49). 지도 밖 · 모르는 칸 · 벽 속은 아니다 (깊이 헛것 · 벽 너머)
bool on_floor(const srf::msgs::OccupancyGrid& map, double x, double y);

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
