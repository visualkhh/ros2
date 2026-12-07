#include "object_marks.hpp"

#include <cmath>

namespace srf_recycling_ws::detector {

namespace {

bool same_kind(const std::string& a, const std::string& b) { return (a == "obstacle") == (b == "obstacle"); }  // 물품끼리 · 박스끼리
double gate_of(const std::string& category) { return category == "obstacle" ? 0.25 : 0.15; }

}  // namespace

bool on_floor(const srf::msgs::OccupancyGrid& map, double x, double y) {
  const auto& info = map.info;
  if (info.resolution <= 0.0 || info.width == 0 || info.height == 0) return true;  // 지도가 없으면 거르지 않는다
  const int cx = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
  const int cy = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      const int u = cx + dx, v = cy + dy;
      if (u < 0 || v < 0 || u >= static_cast<int>(info.width) || v >= static_cast<int>(info.height)) continue;
      const auto value = map.data[static_cast<std::size_t>(v) * info.width + static_cast<std::size_t>(u)];
      if (value >= 0 && value < 50) return true;
    }
  }
  return false;
}

std::string mark_name(const Mark& mark) {
  return mark.category == "obstacle" ? "box_" + std::to_string(mark.id) : "item_" + mark.category + "_" + std::to_string(mark.id);
}

MarkChanges merge_marks(std::vector<Mark>& marks, int& next_id, const std::vector<Sighting>& sightings,
                        const std::function<bool(const Mark&)>& should_see) {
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
      const double gap = std::hypot(marks[k].at.x - s.at.x, marks[k].at.y - s.at.y);
      if (same_kind(marks[k].category, s.category) && gap < best_gap) best_gap = gap, best = k;
    }
    if (best == marks.size()) {
      marks.push_back(Mark{next_id++, s.category, s.label, s.at, s.yaw, s.scale, 1, 0, {{s.category, 1}}});
      hit.push_back(true);
      touched.push_back(true);
      continue;
    }
    auto& m = marks[best];
    m.at = {0.5 * (m.at.x + s.at.x), 0.5 * (m.at.y + s.at.y), s.at.z};
    m.label = s.label;
    m.yaw = s.yaw;
    if (s.scale.x > 0.0) m.scale = s.scale;
    ++m.seen;
    ++m.votes[s.category];
    m.misses = 0;
    revote(m);
    hit[best] = touched[best] = true;
  }
  // 겹친 마커 (평균으로 자리가 다가왔다) 는 하나로: 많이 본 쪽에 본 횟수로 가중 평균
  for (std::size_t i = 0; i < marks.size(); ++i) {
    for (std::size_t j = i + 1; j < marks.size();) {
      const double gap = std::hypot(marks[i].at.x - marks[j].at.x, marks[i].at.y - marks[j].at.y);
      if (!same_kind(marks[i].category, marks[j].category) || gap >= gate_of(marks[i].category)) {
        ++j;
        continue;
      }
      if (marks[j].seen > marks[i].seen) std::swap(marks[i], marks[j]), hit.swap(hit[i], hit[j]), touched.swap(touched[i], touched[j]);
      auto& keep = marks[i];
      const auto& drop = marks[j];
      const double w = static_cast<double>(keep.seen) / (keep.seen + drop.seen);
      keep.at = {w * keep.at.x + (1.0 - w) * drop.at.x, w * keep.at.y + (1.0 - w) * drop.at.y, keep.at.z};
      keep.seen += drop.seen;
      keep.misses = std::min(keep.misses, drop.misses);
      if (keep.votes.empty()) keep.votes[keep.category] = 1;
      for (const auto& [category, n] : drop.votes) keep.votes[category] += n;
      if (drop.votes.empty()) keep.votes[drop.category] += 1;
      out.removed.push_back(mark_name(drop));
      revote(keep);
      hit[i] = hit[i] || hit[j];
      touched[i] = true;
      marks.erase(marks.begin() + static_cast<std::ptrdiff_t>(j));
      hit.erase(hit.begin() + static_cast<std::ptrdiff_t>(j));
      touched.erase(touched.begin() + static_cast<std::ptrdiff_t>(j));
    }
  }
  for (std::size_t k = 0; k < marks.size(); ++k) {
    if (hit[k] || !should_see(marks[k])) continue;
    ++marks[k].misses;
    touched[k] = true;
  }
  for (std::size_t k = marks.size(); k-- > 0;) {
    if (marks[k].misses < kMissesToForget) continue;
    out.removed.push_back(mark_name(marks[k]));
    marks.erase(marks.begin() + static_cast<std::ptrdiff_t>(k));
    touched.erase(touched.begin() + static_cast<std::ptrdiff_t>(k));
  }
  for (std::size_t k = 0; k < marks.size(); ++k)
    if (touched[k]) out.changed.push_back(k);
  return out;
}

}  // namespace srf_recycling_ws::detector
