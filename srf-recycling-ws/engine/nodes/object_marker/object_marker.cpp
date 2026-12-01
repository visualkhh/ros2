#include "object_marker.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "srf/nodes/map/map_marker.hpp"
#include "srf/tf/math.hpp"

namespace srf_recycling_ws {

namespace {

double marker_number(const std::vector<srf::msgs::KeyValue>& properties, const std::string& key, double fallback) {
  return srf::nodes::marker_property_number(properties, key).value_or(fallback);
}

}  // namespace

ObjectMarkers::ObjectMarkers(srf::Context& context, std::map<std::string, srf::ParamValue> parameters)
    : Node(context, "object_marker", std::move(parameters)),
      merge_radius_(declare_parameter<double>("merge_radius", 0.15, [](double v) { return v > 0.0; })),
      max_missed_(declare_parameter<double>("max_missed", 3.0, [](double v) { return v >= 1.0; })) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  objects_subscription_ = subscribe<srf::msgs::String>("vlm/objects", [this](const srf::msgs::String& m) {
    on_objects(srf::Json::parse(m.data).value_or(srf::Json()));
  }, srf::QOS_LATCHED);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) { on_markers(m); },
                                                           srf::QOS_LATCHED);
  logger().info("ObjectMarkers: ready (vlm/objects → map_marker, merge=%.2f m, max_missed=%.0f)", merge_radius_.value(), max_missed_.value());
}

ObjectMarkers::~ObjectMarkers() { shutdown(); }

std::string ObjectMarkers::top_category(const Track& track) {
  std::string best = "unknown";
  int most = 0;
  for (const auto& [category, n] : track.votes) {
    if (n > most) {
      most = n;
      best = category;
    }
  }
  return best;
}

srf::msgs::MapMarker ObjectMarkers::marker_of(const Track& track) const {
  srf::msgs::MapMarker marker;
  marker.name = track.name;
  marker.kind = "observed";
  marker.frame_id = "map";
  marker.pose.position = {track.x, track.y, track.z};
  marker.pose.orientation.w = 1.0;
  marker.scale = {0.1, 0.1, 0.1};
  marker.properties = {{"category", top_category(track)}, {"label", track.label}, {"seen", std::to_string(track.count)}, {"source", "vlm"}};
  return marker;
}

void ObjectMarkers::on_objects(const srf::Json& message) {
  if (!message.is_object()) return;
  // 오래된 (래치로 다시 온) 관찰은 버린다
  const double stamp = message["stamp"].as_double(0.0);
  if (stamp > 0.0 && now() - stamp > 15.0) return;
  std::optional<srf::msgs::Transform> optical_from_map;
  try {
    optical_from_map = tf_buffer_.lookup_transform("camera_color_optical_frame", "map", std::nullopt, 0.1).transform;
  } catch (const std::exception&) {
  }
  srf::msgs::MapMarkers changed;
  changed.header = srf::msgs::Header{now(), "map"};
  std::vector<std::string> removed;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<bool> matched(tracks_.size(), false);
    for (const auto& object : message["objects"].as_array()) {
      const auto& p = object["map_xyz"].as_array();
      if (p.size() != 3) continue;  // map 좌표가 아직 없다 (SLAM 이 막 시작)
      const double x = p[0].as_double(), y = p[1].as_double(), z = p[2].as_double();
      const std::string category = object["category"].as_string("unknown");
      std::size_t best = tracks_.size();
      double best_distance = merge_radius_.value();
      for (std::size_t i = 0; i < tracks_.size(); ++i) {
        const double d = std::hypot(tracks_[i].x - x, tracks_[i].y - y);
        if (d < best_distance) {
          best_distance = d;
          best = i;
        }
      }
      if (best == tracks_.size()) {
        Track track;
        track.name = "seen_" + category + "_" + std::to_string(next_++);
        track.label = object["label"].as_string();
        track.x = x;
        track.y = y;
        track.z = z;
        track.created = now();
        tracks_.push_back(std::move(track));
        matched.push_back(true);
        best = tracks_.size() - 1;
      } else {
        matched[best] = true;
      }
      Track& t = tracks_[best];
      const double w = 1.0 / std::min(t.count + 1, 8);  // 이동 평균 (오래된 것의 영향이 8 번 뒤에는 고정)
      if (t.count > 0) {
        t.x += (x - t.x) * w;
        t.y += (y - t.y) * w;
        t.z += (z - t.z) * w;
      }
      ++t.count;
      ++t.votes[category];
      t.missed = 0;
      changed.markers.push_back(marker_of(t));
    }
    // 보여야 하는 자리를 봤는데 없으면 센다
    if (optical_from_map) {
      for (std::size_t i = 0; i < matched.size() && i < tracks_.size();) {
        Track& t = tracks_[i];
        const auto p = srf::tfmath::apply(*optical_from_map, srf::msgs::Point{t.x, t.y, t.z});
        const bool in_view = p.z > 0.3 && p.z < 1.6 && std::abs(p.x / p.z) < 0.55 && std::abs(p.y / p.z) < 0.27;
        if (!matched[i] && in_view) {
          ++t.missed;
        } else if (matched[i]) {
          t.missed = 0;
        }
        if (t.missed >= static_cast<int>(max_missed_.value())) {
          removed.push_back(t.name);
          tracks_.erase(tracks_.begin() + static_cast<std::ptrdiff_t>(i));
          matched.erase(matched.begin() + static_cast<std::ptrdiff_t>(i));
        } else {
          ++i;
        }
      }
    }
  }
  if (!changed.markers.empty()) {
    try {
      (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", changed);
    } catch (const std::exception&) {
    }
  }
  for (const auto& name : removed) {
    try {
      (void)context().services().call<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name});
    } catch (const std::exception&) {
    }
    publish<srf::msgs::String>("object_marker/event", srf::msgs::String{"마커 " + name + " 삭제: 그 자리를 다시 봤는데 없다"});
    logger().info("ObjectMarkers: %s 삭제 (그 자리를 %d 번 다시 봤는데 없다)", name.c_str(), static_cast<int>(max_missed_.value()));
  }
}

// 지도가 바뀌었다: 불러온 observed 마커는 이어받고, 사람이 지운 (더는 없는) 마커는 추적을 그만둔다
void ObjectMarkers::on_markers(const srf::msgs::MapMarkers& markers) {
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers.markers) {
    if (m.kind != "observed" || srf::nodes::marker_property(m.properties, "source").value_or("") != "vlm") continue;
    const bool tracked = std::any_of(tracks_.begin(), tracks_.end(), [&](const Track& t) { return t.name == m.name; });
    if (tracked) continue;
    Track track;
    track.name = m.name;
    track.label = srf::nodes::marker_property(m.properties, "label").value_or("");
    track.votes[srf::nodes::marker_property(m.properties, "category").value_or("unknown")] =
        std::max(1, static_cast<int>(marker_number(m.properties, "seen", 1.0)));
    track.x = m.pose.position.x;
    track.y = m.pose.position.y;
    track.z = m.pose.position.z;
    track.count = std::max(1, static_cast<int>(marker_number(m.properties, "seen", 1.0)));
    track.created = now();
    tracks_.push_back(std::move(track));
    // 이어받은 이름과 새 번호가 겹치지 않게
    const auto pos = m.name.rfind('_');
    if (pos != std::string::npos) next_ = std::max(next_, std::atoi(m.name.c_str() + pos + 1) + 1);
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) {
                                 if (now() - t.created < 3.0) return false;  // 방금 만든 것은 지도에 아직 안 돌아왔을 수 있다
                                 return std::none_of(markers.markers.begin(), markers.markers.end(),
                                                     [&](const srf::msgs::MapMarker& m) { return m.name == t.name; });
                               }),
                tracks_.end());
}

}  // namespace srf_recycling_ws
