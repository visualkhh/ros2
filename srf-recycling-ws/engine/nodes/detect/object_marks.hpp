#pragma once

#include <functional>
#include <map>
#include <string>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/util/json.hpp"

// 검출한 물품·박스의 트랙 = 지도 마커 (object_detector 가 map_marker 에 바로 올린다 — 휘발성, owner=object_detector).
//   물체는 바닥에 서 있다 → 지도 좌표 트랙 (칼만 없음). 화면 예측은 TF 로 (object_detector).
//   짝: 가까이 (물품 15 cm · 박스 25 cm) 다시 보이면 같은 물체 — 자리를 평균으로 고친다. 물품끼리는 종류가 달라도 (캔·페트 헛갈림) 같은 물체로 보고
//   본 횟수가 많은 종류를 쓴다. 겹친 마커 둘 (물품끼리 · 박스끼리) 은 하나로 합친다.
//   상태: tentative (후보) → confirmed (확정: 처음 confirm_frames 장 안에 confirm_hits 번 검출) · coasting (유지: 확정인데 이 장엔 검출 없음) → 삭제
//   삭제 (보여야 할 자리 — 화면 안 · 거리 안 · 그리퍼에 안 가림 — 에서만 센다):
//     depth 가 그 자리에 바닥만 보이면 (빈 자리 증거) empty_frames 장 · empty_s 동안 검출이 없을 때.
//     depth 덩어리가 그 자리에 있으면 검출기만 놓친 것 — 본 것으로 친다 (유지).
//     depth 를 못 쓰면 (값 없음 · 가림) 장 수가 아니라 시간: 보여야 할 자리에서 forget_s 동안 한 번도 못 봤을 때
//       (본 비율 20 % 미만 창으로 지우면 실기 깜빡임 21 % 에서 옛 규칙보다 더 지웠다 — 2026-12-10 시뮬 재생)
//     후보가 confirm_frames 장 안에 확정되지 않으면 (헛 검출 한 장) 지운다.
namespace srf_recycling_ws::detector {

struct Mark {
  int id = 0;
  std::string category;  // can | pet | paper | obstacle
  std::string label;
  srf::msgs::Vector3 at;  // 지도 (map) — 물체 가운데
  double yaw = 0.0;       // 지도에서 긴 축 (박스는 본 방향)
  srf::msgs::Vector3 scale;
  std::string pose;       // 물품: standing | lying ("" = 모른다) — 누운 것은 yaw 가 긴 축 (사용자 2026-12-11: 마커에 방향까지)
  double length = 0.0;    // 누운 것의 긴 축 길이 (m, 0 = 모른다)
  int seen = 1;    // 검출로 본 수
  int misses = 0;  // 보여야 할 자리에서 잇달아 놓친 장 수 (검출도 depth 덩어리도 없음)
  std::map<std::string, int> votes;  // 종류별로 본 횟수 — 가장 많은 것이 category
  std::string name;  // 비지 않으면 직접 넣은 기억 마커 (memory_<name>) — 검출과 짝짓지 않고 자동으로 지우지 않는다
  // 트랙 (merge_marks 가 고친다)
  bool confirmed = false;
  int hits = 1;              // 검출된 장 수 (한 장에 두 번이어도 하나)
  int frames = 1;            // 후보일 때 보여야 할 자리에서 지난 장 수 (태어난 장 포함)
  double last_seen = 0.0;    // 마지막으로 본 영상 시각 (검출 · depth 덩어리)
  double confidence = 1.0;   // 지금 창에서 본 비율 (0~1)
  std::string state = "tentative";  // tentative | confirmed | coasting
  double window_from = -1.0, window_last = -1.0;  // 본 비율 창 (보여야 할 자리에서 지난 장만)
  int window_frames = 0, window_hits = 0;
  double unseen_from = -1.0;  // 보여야 할 자리에서 못 보기 시작한 영상 시각 (-1 = 지금 보인다)
  int empties = 0;           // 잇달아 depth 로 빈 자리를 본 장 수
  double empty_from = 0.0;
};

struct Sighting {
  std::string category, label;
  srf::msgs::Vector3 at;
  double yaw = 0.0;
  srf::msgs::Vector3 scale;  // 0 이면 모른다 (Pi: 깊이가 없다) — 있던 크기를 둔다
  int object = -1;           // seen JSON objects 안 번호 (object_detector 가 트랙 id 를 붙인다)
  bool solid = false;        // 박스: depth 덩어리가 박스만 하다 (물품을 박스로 부른 것이 아니다)
  std::string pose;          // standing | lying | "" (모른다)
  bool yaw_known = false;    // yaw 를 잰 것 (depth 긴 축 · 검출 화면 각도) — 아니면 마커의 yaw 를 두고 덮지 않는다
  double length = 0.0;
};

// 트랙 규칙 (object_detector Options.track)
struct TrackRules {
  int confirm_hits = 2;      // 후보 → 확정: 처음 confirm_frames 장 안에 이만큼 검출 (실기 깜빡임 3장 중 1장이면 2~6 장에 확정)
  int confirm_frames = 10;   //   이 장 수 안에 확정되지 않으면 헛 검출로 지운다
  int empty_frames = 3;      // depth 가 빈 바닥을 잇달아 이만큼 · empty_s 넘게 보이면 지운다
  double empty_s = 0.7;
  double forget_s = 1.5;     // depth 증거가 없을 때: 보여야 할 자리에서 이만큼 한 번도 못 보면 지운다
  double window_s = 1.5;     // 확신도 (본 비율) 창
  double view_gap_s = 0.5;   // 보여야 할 자리에서 이만큼 벗어나 있었으면 새로 센다 (돌아보자마자 지우지 않게)
};

// 이 영상에서 마커 자리가 어떻게 보이나 (object_detector 가 TF 투영 · 그리퍼 마스크 · depth 로 정한다)
enum class View {
  hidden,   // 보일 자리가 아니다 (화면 밖 · 너무 멀거나 가깝다 · 그리퍼에 가렸다) — 세지 않는다
  unknown,  // 보일 자리인데 depth 로 모른다 (값 없음 · 앞이 가렸다) — 약한 놓침
  empty,    // depth 로 그 자리에 바닥만 보인다 — 빈 자리 증거
  present,  // depth 덩어리가 그 자리에 있다 — 검출기만 놓쳤다 (본 것으로)
};

// 트랙 목록 JSON: [{"id","name","category","label","at":[x,y,z] (map),"state","confidence","seen","misses","last_seen" (영상 시각)}] — 2단계 "감지" 스킬 결과
srf::Json tracks_json(const std::vector<Mark>& marks);

// 지도 (map) 점이 바닥 위인가: 지도 안이고 그 칸이나 바로 옆 칸이 빈 칸 (0~49). 지도 밖 · 모르는 칸 · 벽 속은 아니다 (깊이 헛것 · 벽 너머)
bool on_floor(const srf::msgs::OccupancyGrid& map, double x, double y);

// 지도 (map) 점 둘레 margin_m 안에 막힌 (50 이상) · 모르는 (-1) 칸이 있나 — 벽의 보이는 면 (빈 칸 쪽 경계) 도 벽으로 본다. 지도 밖도 막힌 것
bool near_blocked(const srf::msgs::OccupancyGrid& map, double x, double y, double margin_m);

// 마커 이름: item_<종류>_<번호> · box_<번호> · 기억 마커는 memory_<name>
std::string mark_name(const Mark& mark);
// map_marker 에 올릴 모양 (자동 트랙 · 기억 마커 같은 길 — kind=dynamic, owner=object_detector, 휘발성)
srf::msgs::MapMarker map_marker(const Mark& mark);
// 기억 마커: 이름으로 넣거나 고친다 (marks 안 번호를 낸다) · 지운다 (지웠으면 true) — 명령 · 스킬은 아직 없다 (2단계 "기억" 스킬)
std::size_t remember_mark(std::vector<Mark>& marks, int& next_id, const std::string& name, const std::string& category, const srf::msgs::Vector3& at, double yaw = 0.0);
bool forget_mark(std::vector<Mark>& marks, const std::string& name);

struct MarkChanges {
  std::vector<std::size_t> changed;  // 넣거나 고친 마커 (marks 안 번호)
  std::vector<std::string> removed;  // 지운 마커 이름
  std::vector<int> ids;              // 검출마다 붙은 트랙 id (sightings 순서)
};
// 한 장 (영상 시각 stamp) 의 검출을 합친다. view(mark): 검출되지 않은 마커가 이 영상에 어떻게 보이나
MarkChanges merge_marks(std::vector<Mark>& marks, int& next_id, const std::vector<Sighting>& sightings,
                        const std::function<View(const Mark&)>& view, double stamp, const TrackRules& rules = {});

}  // namespace srf_recycling_ws::detector
