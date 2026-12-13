#include "object_marks.hpp"

#include <algorithm>
#include <cmath>

#include "srf/tf/math.hpp"

namespace srf_recycling_ws::detector {

namespace {

bool same_kind(const std::string& a, const std::string& b) { return (a == "obstacle") == (b == "obstacle"); }  // 물품끼리 · 박스끼리
double gate_of(const std::string& category) { return category == "obstacle" ? 0.25 : 0.15; }

}  // namespace

bool on_floor(const srf::msgs::OccupancyGrid& map, double x, double y) {
  const auto& info = map.info;
  if (info.resolution <= 0.0 || info.width == 0 || info.height == 0) return true;  // 지도가 없으면 거르지 않는다
  // 가운데 칸이 빈 칸이어야 한다 — 벽 칸에 겹친 것은 버린다 (예전엔 옆 칸만 비어도 통과해 벽 속 · 벽 너머 마커가 남았다)
  const int u = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int v = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) return false;
  const auto value = map.data[static_cast<std::size_t>(v) * info.width + static_cast<std::size_t>(u)];
  return value >= 0 && value < 50;
}

bool near_blocked(const srf::msgs::OccupancyGrid& map, double x, double y, double margin_m) {
  const auto& info = map.info;
  if (info.resolution <= 0.0 || info.width == 0 || info.height == 0) return false;
  const int reach = static_cast<int>(std::ceil(margin_m / info.resolution));
  const int u0 = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int v0 = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  for (int dv = -reach; dv <= reach; ++dv)
    for (int du = -reach; du <= reach; ++du) {
      const int u = u0 + du, v = v0 + dv;
      if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) return true;
      const auto value = map.data[static_cast<std::size_t>(v) * info.width + static_cast<std::size_t>(u)];
      if (value < 0 || value >= 50) return true;
    }
  return false;
}

srf::Json tracks_json(const std::vector<Mark>& marks) {
  srf::Json out = srf::Json::array();
  for (const auto& m : marks) {
    srf::Json t = srf::Json::object(), at = srf::Json::array();
    for (const double v : {m.at.x, m.at.y, m.at.z}) at.push(std::round(v * 1000.0) / 1000.0);
    t["id"] = static_cast<std::int64_t>(m.id);
    t["name"] = mark_name(m);
    t["category"] = m.category;
    t["label"] = m.label;
    t["at"] = std::move(at);
    t["state"] = m.state;
    t["confidence"] = std::round(m.confidence * 100.0) / 100.0;
    t["seen"] = static_cast<std::int64_t>(m.seen);
    t["misses"] = static_cast<std::int64_t>(m.misses);
    t["last_seen"] = m.last_seen;
    out.push(std::move(t));
  }
  return out;
}

std::string mark_name(const Mark& mark) {
  if (!mark.name.empty()) return "memory_" + mark.name;
  return mark.category == "obstacle" ? "box_" + std::to_string(mark.id) : "item_" + mark.category + "_" + std::to_string(mark.id);
}

srf::msgs::MapMarker map_marker(const Mark& m) {
  srf::msgs::MapMarker marker;
  marker.name = mark_name(m);
  marker.kind = "dynamic";
  marker.owner = "object_detector";
  marker.persistent = false;  // 지도 파일에는 저장하지 않는다
  marker.pose.position = srf::msgs::Point{m.at.x, m.at.y, m.at.z};
  marker.pose.orientation = srf::tfmath::from_yaw(m.yaw);
  marker.scale = m.scale;
  // 지도 색 (viz markers.js properties.color): 캔 빨강 · 페트 하늘 · 종이 주황 · 박스 갈색 · 기억 보라 — 사람이 그은 셀·게이트와 구별
  const char* color = !m.name.empty() ? "#b48cff" : m.category == "can" ? "#ff5a5a" : m.category == "pet" ? "#50dce6" : m.category == "paper" ? "#e6a05a" : "#aa825f";
  marker.properties = {{"color", color}, {"category", m.category}, {"label", m.label}, {"seen", std::to_string(m.seen)}, {"misses", std::to_string(m.misses)},
                       {"track", std::to_string(m.id)}, {"state", m.state}, {"confidence", std::to_string(std::round(m.confidence * 100.0) / 100.0).substr(0, 4)},
                       {"radius", m.category == "obstacle" ? "0.25" : "0.10"}};
  if (!m.pose.empty()) marker.properties.push_back({"pose", m.pose});  // standing | lying — 누운 것은 orientation 이 긴 축 (viz 가 축 선으로 그린다)
  if (m.length > 0.0) marker.properties.push_back({"length", std::to_string(std::round(m.length * 1000.0) / 1000.0).substr(0, 5)});
  return marker;
}

std::size_t remember_mark(std::vector<Mark>& marks, int& next_id, const std::string& name, const std::string& category, const srf::msgs::Vector3& at, double yaw) {
  auto it = std::find_if(marks.begin(), marks.end(), [&](const Mark& m) { return m.name == name; });
  if (it == marks.end()) {
    Mark m;
    m.id = next_id++, m.name = m.label = name;
    it = marks.insert(marks.end(), m);
  }
  it->category = category, it->at = at, it->yaw = yaw;
  it->confirmed = true, it->state = "memory";
  return static_cast<std::size_t>(it - marks.begin());
}

bool forget_mark(std::vector<Mark>& marks, const std::string& name) {
  return !name.empty() && std::erase_if(marks, [&](const Mark& m) { return m.name == name; }) > 0;
}

MarkChanges merge_marks(std::vector<Mark>& marks, int& next_id, const std::vector<Sighting>& sightings,
                        const std::function<View(const Mark&)>& view, double stamp, const TrackRules& rules) {
  MarkChanges out;
  std::vector<bool> hit(marks.size(), false), touched(marks.size(), false);
  const auto revote = [&](Mark& m) {  // 가장 많이 본 종류로 — 이름이 바뀌면 옛 이름 마커는 지운다
    std::string best = m.category;
    int most = m.votes.count(best) ? m.votes.at(best) : 0;
    for (const auto& [category, n] : m.votes)
      if (n > most) best = category, most = n;
    if (best == m.category) return;
    out.removed.push_back(mark_name(m));
    m.category = best;
  };
  for (const auto& s : sightings) {
    std::size_t best = marks.size();
    double best_gap = gate_of(s.category);
    for (std::size_t k = 0; k < marks.size(); ++k) {
      if (!marks[k].name.empty()) continue;  // 기억 마커는 검출과 짝짓지 않는다
      const double gap = std::hypot(marks[k].at.x - s.at.x, marks[k].at.y - s.at.y);
      if (same_kind(marks[k].category, s.category) && gap < best_gap) best_gap = gap, best = k;
    }
    if (best == marks.size()) {
      Mark m;
      m.id = next_id++, m.category = s.category, m.label = s.label, m.at = s.at, m.yaw = s.yaw, m.scale = s.scale, m.pose = s.pose, m.length = s.length;
      m.votes = {{s.category, 1}};
      m.last_seen = stamp;
      m.frames = 0;  // 아래에서 이 장을 센다
      marks.push_back(m);
      hit.push_back(true);
      touched.push_back(true);
      out.ids.push_back(m.id);
      continue;
    }
    auto& m = marks[best];
    out.ids.push_back(m.id);
    m.hits += !hit[best];  // 한 장에 같은 물체 두 번 (상자 둘) 이어도 한 장으로
    // 본 횟수 가중 평균 (10 번까지 — 밀려 움직인 물체도 따라온다). 0.5 로 섞으면 화면 가장자리에 잘린 한 장에 박스 자리가 끌려갔다 (2026-12-10 시뮬)
    const double w = std::min(m.seen, 10);
    m.at = {(w * m.at.x + s.at.x) / (w + 1.0), (w * m.at.y + s.at.y) / (w + 1.0), s.at.z};
    m.label = s.label;
    if (s.yaw_known || m.pose.empty()) m.yaw = s.yaw;  // 잰 방향만 덮는다 (모르는 장의 0 으로 지우지 않게)
    if (!s.pose.empty()) m.pose = s.pose;
    if (s.length > 0.0) m.length = s.length;
    if (s.scale.x > 0.0) m.scale = s.scale;
    ++m.seen;
    ++m.votes[s.category];
    revote(m);
    hit[best] = touched[best] = true;
  }
  // 겹친 마커 (평균으로 자리가 다가왔다) 는 하나로: 많이 본 쪽에 본 횟수로 가중 평균
  for (std::size_t i = 0; i < marks.size(); ++i) {
    for (std::size_t j = i + 1; j < marks.size();) {
      const double gap = std::hypot(marks[i].at.x - marks[j].at.x, marks[i].at.y - marks[j].at.y);
      if (!marks[i].name.empty() || !marks[j].name.empty() || !same_kind(marks[i].category, marks[j].category) || gap >= gate_of(marks[i].category)) {
        ++j;
        continue;
      }
      if (marks[j].seen > marks[i].seen) std::swap(marks[i], marks[j]), hit.swap(hit[i], hit[j]), touched.swap(touched[i], touched[j]);
      auto& keep = marks[i];
      const auto& drop = marks[j];
      const double w = static_cast<double>(keep.seen) / (keep.seen + drop.seen);
      keep.at = {w * keep.at.x + (1.0 - w) * drop.at.x, w * keep.at.y + (1.0 - w) * drop.at.y, keep.at.z};
      keep.seen += drop.seen;
      keep.hits = std::max(keep.hits, drop.hits);
      keep.misses = std::min(keep.misses, drop.misses);
      keep.confirmed = keep.confirmed || drop.confirmed;
      keep.last_seen = std::max(keep.last_seen, drop.last_seen);
      if (keep.votes.empty()) keep.votes[keep.category] = 1;
      for (const auto& [category, n] : drop.votes) keep.votes[category] += n;
      if (drop.votes.empty()) keep.votes[drop.category] += 1;
      for (auto& id : out.ids)
        if (id == drop.id) id = keep.id;
      out.removed.push_back(mark_name(drop));
      revote(keep);
      hit[i] = hit[i] || hit[j];
      touched[i] = true;
      marks.erase(marks.begin() + static_cast<std::ptrdiff_t>(j));
      hit.erase(hit.begin() + static_cast<std::ptrdiff_t>(j));
      touched.erase(touched.begin() + static_cast<std::ptrdiff_t>(j));
    }
  }
  std::vector<bool> forget(marks.size(), false);
  for (std::size_t k = 0; k < marks.size(); ++k) {
    auto& m = marks[k];
    if (!m.name.empty()) continue;  // 기억 마커는 자동으로 지우지 않는다
    const View v = hit[k] ? View::present : view(m);
    if (v == View::hidden) continue;
    const bool got = hit[k] || v == View::present;  // depth 덩어리도 본 것 (검출기만 놓쳤다)
    const bool fresh = m.window_last < 0.0 || stamp - m.window_last > rules.view_gap_s;  // 한동안 안 보였다 — 새로 센다
    if (got) m.unseen_from = -1.0;
    else if (fresh || m.unseen_from < 0.0) m.unseen_from = stamp;
    if (got) {
      m.last_seen = stamp;
      m.misses = 0;
      m.empties = 0;
    } else {
      ++m.misses;
      if (v == View::empty && m.empties++ == 0) m.empty_from = stamp;
      if (v != View::empty) m.empties = 0;
    }
    // 본 비율 창 (확신도): 보여야 할 자리에서 지난 장만 센다. 한동안 안 보였으면 새로 연다
    if (fresh) m.window_from = stamp, m.window_frames = m.window_hits = 0;
    m.window_last = stamp;
    ++m.window_frames;
    m.window_hits += got;
    m.confidence = static_cast<double>(m.window_hits) / m.window_frames;
    if (!m.confirmed) {
      ++m.frames;
      if (m.hits >= rules.confirm_hits) m.confirmed = true;  // 검출로만 확정 (depth 덩어리로는 헛 검출을 살리지 않는다)
      else if (m.frames >= rules.confirm_frames) forget[k] = true;
    }
    if (m.empties >= rules.empty_frames && stamp - m.empty_from >= rules.empty_s) forget[k] = true;
    if (!got && stamp - m.unseen_from >= rules.forget_s) forget[k] = true;
    if (stamp - m.window_from >= rules.window_s) m.window_from = stamp, m.window_frames = m.window_hits = 0;  // 다음 창
    const std::string state = !m.confirmed ? "tentative" : hit[k] ? "confirmed" : "coasting";
    m.state = state;
    touched[k] = true;  // 보여야 할 자리면 매 장 다시 낸다 — 유지 중 확신도 · 놓친 수도 지도에 (후보는 object_detector 가 지도에 안 올린다)
  }
  for (std::size_t k = marks.size(); k-- > 0;) {
    if (!forget[k]) continue;
    out.removed.push_back(mark_name(marks[k]));
    marks.erase(marks.begin() + static_cast<std::ptrdiff_t>(k));
    touched.erase(touched.begin() + static_cast<std::ptrdiff_t>(k));
  }
  for (std::size_t k = 0; k < marks.size(); ++k)
    if (touched[k]) out.changed.push_back(k);
  return out;
}

}  // namespace srf_recycling_ws::detector
