#include "object_marks.hpp"

#include <cmath>

namespace srf_recycling_ws::detector {

std::string mark_name(const Mark& mark) {
  return mark.category == "obstacle" ? "box_" + std::to_string(mark.id) : "item_" + mark.category + "_" + std::to_string(mark.id);
}

MarkChanges merge_marks(std::vector<Mark>& marks, int& next_id, const std::vector<Sighting>& sightings,
                        const std::function<bool(const Mark&)>& should_see) {
  MarkChanges out;
  std::vector<bool> hit(marks.size(), false);
  for (const auto& s : sightings) {
    const double gate = s.category == "obstacle" ? 0.25 : 0.15;
    std::size_t best = marks.size();
    double best_gap = gate;
    for (std::size_t k = 0; k < marks.size(); ++k) {
      const double gap = std::hypot(marks[k].at.x - s.at.x, marks[k].at.y - s.at.y);
      if (marks[k].category == s.category && gap < best_gap) best_gap = gap, best = k;
    }
    if (best == marks.size()) {
      marks.push_back(Mark{next_id++, s.category, s.label, s.at, s.yaw, s.scale, 1, 0});
      hit.push_back(true);
      out.changed.push_back(best);
      continue;
    }
    auto& m = marks[best];
    m.at = {0.5 * (m.at.x + s.at.x), 0.5 * (m.at.y + s.at.y), s.at.z};
    m.label = s.label;
    m.yaw = s.yaw;
    if (s.scale.x > 0.0) m.scale = s.scale;
    ++m.seen;
    m.misses = 0;
    if (!hit[best]) out.changed.push_back(best);
    hit[best] = true;
  }
  for (std::size_t k = 0; k < marks.size(); ++k) {
    if (hit[k] || !should_see(marks[k])) continue;
    ++marks[k].misses;
    out.changed.push_back(k);
  }
  for (std::size_t k = marks.size(); k-- > 0;) {
    if (marks[k].misses < kMissesToForget) continue;
    out.removed.push_back(mark_name(marks[k]));
    marks.erase(marks.begin() + static_cast<std::ptrdiff_t>(k));
    std::vector<std::size_t> kept;  // 지운 것은 빼고 뒤 번호를 당긴다
    for (const auto c : out.changed)
      if (c != k) kept.push_back(c > k ? c - 1 : c);
    out.changed = std::move(kept);
  }
  return out;
}

}  // namespace srf_recycling_ws::detector
