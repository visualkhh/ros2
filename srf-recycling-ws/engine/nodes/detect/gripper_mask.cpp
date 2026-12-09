#include "nodes/detect/gripper_mask.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

#include "srf/util/json.hpp"

namespace srf_recycling_ws::detector {

GripperMask::GripperMask(const std::string& path) {
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  const auto json = srf::Json::parse(text.str());
  if (!json || !(*json)["masks"].is_array()) return;
  for (const auto& m : (*json)["masks"].as_array()) {
    std::vector<Polygon> polygons;
    for (const auto& p : m["polygons"].as_array()) {
      Polygon poly;
      for (const auto& q : p.as_array()) poly.push_back({q.as_array()[0].as_double(), q.as_array()[1].as_double()});
      if (poly.size() >= 3) polygons.push_back(std::move(poly));
    }
    masks_.emplace_back(m["grip"].as_double(), std::move(polygons));
  }
}

const std::vector<Polygon>& GripperMask::at(double grip) const {
  static const std::vector<Polygon> kNone;
  if (masks_.empty()) return kNone;
  return std::min_element(masks_.begin(), masks_.end(), [&](const auto& a, const auto& b) { return std::abs(a.first - grip) < std::abs(b.first - grip); })->second;
}

double covered(const std::array<double, 4>& bbox, const std::vector<Polygon>& polygons) {
  if (polygons.empty()) return 0.0;
  const auto inside = [](const Polygon& poly, double x, double y) {  // 반직선 교차 수 (오목 다각형도)
    bool in = false;
    for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
      const auto& a = poly[i];
      const auto& b = poly[j];
      if ((a[1] > y) != (b[1] > y) && x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]) in = !in;
    }
    return in;
  };
  constexpr int kGrid = 12;
  int hit = 0;
  for (int i = 0; i < kGrid; ++i)
    for (int j = 0; j < kGrid; ++j) {
      const double x = bbox[0] + (i + 0.5) / kGrid * (bbox[2] - bbox[0]), y = bbox[1] + (j + 0.5) / kGrid * (bbox[3] - bbox[1]);
      if (std::any_of(polygons.begin(), polygons.end(), [&](const Polygon& poly) { return inside(poly, x, y); })) ++hit;
    }
  return static_cast<double>(hit) / (kGrid * kGrid);
}

}  // namespace srf_recycling_ws::detector
