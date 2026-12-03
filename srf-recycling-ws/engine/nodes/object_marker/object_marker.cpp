#include "object_marker.hpp"

#include <cstdio>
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

ObjectMarkers::ObjectMarkers(srf::Context& context, Camera camera, std::map<std::string, srf::ParamValue> parameters)
    : Node(context, "object_marker", std::move(parameters)),
      camera_(std::move(camera)),
      merge_radius_(declare_parameter<double>("merge_radius", 0.15, [](double v) { return v > 0.0; })),
      max_missed_(declare_parameter<double>("max_missed", 3.0, [](double v) { return v >= 1.0; })) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  // 새 지역에서 처음부터 (탐사로 SLAM 을 새로 시작할 때): 내가 만든 마커를 전부 지운다. 사람이 만든 마커는 건드리지 않는다.
  create_service<srf::msgs::String, srf::msgs::Bool>("object_marker/clear", [this](const srf::msgs::String&) {
    std::vector<std::string> removed;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      for (const auto& t : tracks_) add_removed(removed, t);
      tracks_.clear();
      foreign_.clear();
    }
    for (const auto& name : removed) remove_later(name);
    logger().info("ObjectMarkers: 마커 %zu 개 지움 (새 지역)", removed.size());
    return srf::msgs::Bool{true};
  });
  create_service<srf::msgs::String, srf::msgs::Bool>("object_marker/observe", [this](const srf::msgs::String& m) {
    on_objects(srf::Json::parse(m.data).value_or(srf::Json()));
    return srf::msgs::Bool{true};
  });
  fov_subscription_ = subscribe<srf::msgs::String>("camera/fov", [this](const srf::msgs::String& m) {
    const srf::Json cameras = srf::Json::parse(m.data).value_or(srf::Json());
    for (const auto& c : cameras["cameras"].as_array()) {
      if (c["frame"].as_string() != camera_.view_frame) continue;
      constexpr double kPi = 3.14159265358979323846;
      Fov fov;
      fov.slope_x = std::tan(c["hfov_deg"].as_double() * kPi / 360.0);
      fov.slope_y = std::tan(c["vfov_deg"].as_double() * kPi / 360.0);
      fov.range_m = c["range_m"].as_double();
      fov.valid = fov.slope_x > 0.0 && fov.slope_y > 0.0 && fov.range_m > 0.0;
      std::lock_guard<std::mutex> lock(mutex_);
      fov_ = fov;
      return;
    }
  }, srf::QOS_LATCHED);
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
    map_seen_ = m.info.width > 0 && m.info.height > 0;
  }, srf::QOS_LATCHED);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) { on_markers(m); },
                                                           srf::QOS_LATCHED);
  worker_ = std::thread([this] {
    std::unique_lock<std::mutex> lock(jobs_mutex_);
    while (true) {
      jobs_cv_.wait(lock, [this] { return stopping_ || !jobs_.empty(); });
      if (jobs_.empty()) return;  // 멈추는 중이고 남은 일도 없다 (남은 일은 다 보낸다)
      auto job = std::move(jobs_.front());
      jobs_.pop_front();
      lock.unlock();
      job();
      lock.lock();
    }
  });
  logger().info("ObjectMarkers: ready (object_marker/observe → map_marker, merge=%.2f m, max_missed=%.0f)", merge_radius_.value(), max_missed_.value());
}

ObjectMarkers::~ObjectMarkers() {
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    stopping_ = true;
  }
  jobs_cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  shutdown();
}

void ObjectMarkers::enqueue(std::function<void()> job) {
  {
    std::lock_guard<std::mutex> lock(jobs_mutex_);
    jobs_.push_back(std::move(job));
  }
  jobs_cv_.notify_one();
}

void ObjectMarkers::upsert_later(srf::msgs::MapMarkers changed) {
  enqueue([this, changed = std::move(changed)] {
    try {
      (void)context().services().call<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", changed);
    } catch (const std::exception&) {
    }
  });
}

void ObjectMarkers::remove_later(std::string name) {
  enqueue([this, name = std::move(name)] {
    try {
      (void)context().services().call<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name});
    } catch (const std::exception&) {
    }
  });
}

// shortcut: 눕거나 돌아간 물체의 방향은 모르니 세운 축 정렬 상자로 둔다. 방향 추정이 생기면 마커 orientation 으로 넣는다.
srf::msgs::Vector3 ObjectMarkers::size_of(const Track& track) {
  const std::string& label = track.label;
  const auto has = [&](const char* word) { return label.find(word) != std::string::npos; };
  if (has("crushed")) return {0.0525, 0.0525, 0.110};
  if (has("coca") || has("cola")) return {0.0525, 0.0525, 0.133};
  if (has("monster") || has("soda")) return {0.0528, 0.0528, 0.170};
  if (has("emong")) return {0.050, 0.037, 0.118};
  if (has("cardboard") || has("box")) return {0.205, 0.205, 0.070};
  const std::string category = top_category(track);
  if (category == "can") return {0.0525, 0.0525, 0.133};
  if (category == "pet") return {0.0528, 0.0528, 0.170};
  if (category == "paper") return {0.050, 0.037, 0.118};
  return {0.1, 0.1, 0.1};
}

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

namespace {
constexpr double kBinStandoff = 0.42, kMatStandoff = 0.70;  // 시설 앞 접근 거리 (m) — recycling_facility 지도의 *_approach 와 같다
}

srf::msgs::MapMarker ObjectMarkers::approach_of(const Track& track) {
  srf::msgs::MapMarker marker;
  marker.name = track.name + "_approach";
  marker.kind = "waypoint";
  marker.frame_id = "map";
  marker.pose.position = {track.ax, track.ay, 0.0};
  marker.pose.orientation = {0.0, 0.0, std::sin(track.ayaw / 2), std::cos(track.ayaw / 2)};
  marker.owner = "object_marker";
  marker.properties = {{"for", track.name}, {"dynamic", "true"}};
  return marker;
}

void ObjectMarkers::add_markers(srf::msgs::MapMarkers& out, const Track& track) const {
  out.markers.push_back(marker_of(track));
  if (!track.fixture.empty()) out.markers.push_back(approach_of(track));
}

void ObjectMarkers::add_removed(std::vector<std::string>& out, const Track& track) {
  out.push_back(track.name);
  if (!track.fixture.empty()) out.push_back(track.name + "_approach");
}

srf::msgs::MapMarker ObjectMarkers::marker_of(const Track& track) const {
  srf::msgs::MapMarker marker;
  if (!track.fixture.empty()) {
    const bool mat = track.fixture == "mat";
    marker.name = track.name;
    marker.kind = mat ? "pick" : "drop";
    marker.frame_id = "map";
    marker.pose.position = {track.x, track.y, track.z};
    marker.pose.orientation.w = 1.0;
    marker.scale = mat ? srf::msgs::Vector3{0.8, 0.8, 0.0} : srf::msgs::Vector3{0.1888, 0.2388, 0.16};
    marker.owner = "object_marker";
    marker.properties = {{"dynamic", "true"}, {"seen", std::to_string(track.count)},
                         {"approach_x", std::to_string(track.ax)}, {"approach_y", std::to_string(track.ay)},
                         {"approach_yaw", std::to_string(track.ayaw)}};
    if (!mat) marker.properties.push_back({"category", track.name.substr(4)});
    marker.persistent = true;
    return marker;
  }
  marker.name = track.name;
  marker.kind = "dynamic";
  marker.frame_id = "map";
  marker.pose.position = {track.x, track.y, track.z};
  marker.pose.orientation.w = 1.0;
  marker.scale = size_of(track);
  marker.properties = {{"category", top_category(track)}, {"label", track.label}, {"seen", std::to_string(track.count)}};
  marker.owner = "object_marker";
  marker.persistent = true;  // 마지막으로 본 자리를 지도에 남긴다. 다음에 그 공간을 보면 (화각 콘 안) 이번 관찰로 갱신하거나 지운다
  return marker;
}

bool ObjectMarkers::free_at(double x, double y) const {
  if (!map_seen_) return true;
  const double r = map_.info.resolution;
  if (!(r > 0.0)) return true;
  const int i = static_cast<int>(std::floor((x - map_.info.origin.position.x) / r));
  const int j = static_cast<int>(std::floor((y - map_.info.origin.position.y) / r));
  if (i < 0 || j < 0 || i >= static_cast<int>(map_.info.width) || j >= static_cast<int>(map_.info.height)) return false;
  return map_.data[static_cast<std::size_t>(j) * map_.info.width + static_cast<std::size_t>(i)] == 0;
}

void ObjectMarkers::on_objects(const srf::Json& message) {
  if (!message.is_object()) return;
  // 오래된 (래치로 다시 온) 관찰은 버린다
  const double stamp = message["stamp"].as_double(0.0);
  if (stamp > 0.0 && now() - stamp > 15.0) return;
  // 시야 판단은 그 영상을 찍은 때의 TF 로 한다 (VLM 추론이 2~3 s 걸려 그 사이 로봇·팔이 움직인다). 그 시각 TF 가 없으면 최신.
  std::optional<srf::msgs::Transform> optical_from_map;
  try {
    optical_from_map = tf_buffer_.lookup_transform(camera_.view_frame, "map", stamp > 0.0 ? stamp - 0.05 : now()).transform;
  } catch (const std::exception&) {
    try {
      optical_from_map = tf_buffer_.lookup_transform(camera_.view_frame, "map", std::nullopt, 0.1).transform;
    } catch (const std::exception&) {
    }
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
      if (!free_at(x, y)) continue;  // 벽 안·지도 밖에서 검출된 것은 믿지 않는다
      const std::string category = object["category"].as_string("unknown");
      std::size_t best = tracks_.size();
      double best_distance = merge_radius_.value();
      for (std::size_t i = 0; i < tracks_.size(); ++i) {
        if (!tracks_[i].fixture.empty()) continue;  // 물체는 시설과 합치지 않는다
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
      // 화각 콘 (camera/fov) 이 있으면 지금 보는 것이 정답이라 위치를 이번 관찰로 덮어쓴다. 없으면 이동 평균 (오래된 것의 영향이 8 번 뒤에는 고정)
      const double w = fov_.valid ? 1.0 : 1.0 / std::min(t.count + 1, 8);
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
    for (const auto& f : message["fixtures"].as_array()) {  // 바구니·매트: 이름이 정해져 있어 이름으로 맞춘다
      const std::string name = f["name"].as_string();
      const auto& p = f["map_xyz"].as_array();
      const auto& r = f["robot_xy"].as_array();
      if (p.size() != 3 || r.size() != 2 || foreign_.count(name) > 0) continue;
      const double x = p[0].as_double(), y = p[1].as_double(), z = p[2].as_double();
      auto it = std::find_if(tracks_.begin(), tracks_.end(), [&](const Track& t) { return t.name == name; });
      const bool fresh = it == tracks_.end() || std::hypot(it->x - x, it->y - y) > 0.30;  // 새로 봤거나 자리가 바뀌었다
      if (it == tracks_.end()) {
        Track t;
        t.name = name;
        t.fixture = name == "work_mat" ? "mat" : "bin";
        t.created = now();
        tracks_.push_back(std::move(t));
        matched.push_back(true);
        it = tracks_.end() - 1;
      }
      Track& t = *it;
      if (fresh) {
        t.x = x;
        t.y = y;
        t.z = z;
        t.count = 0;
        // 접근 자세: 시설에서 지금 로봇 쪽으로 standoff 만큼, 시설을 바라보게 (처음 본 때와 자리가 바뀔 때만 다시 정한다)
        const double dx = r[0].as_double() - x, dy = r[1].as_double() - y, n = std::hypot(dx, dy);
        const double standoff = t.fixture == "mat" ? kMatStandoff : kBinStandoff;
        t.ax = n > 0.05 ? x + dx / n * standoff : x - standoff;
        t.ay = n > 0.05 ? y + dy / n * standoff : y;
        t.ayaw = std::atan2(y - t.ay, x - t.ax);
      } else {
        const double w = 1.0 / std::min(t.count + 1, 8);
        t.x += (x - t.x) * w;
        t.y += (y - t.y) * w;
        t.z += (z - t.z) * w;
      }
      ++t.count;
      add_markers(changed, t);
    }
    // 보여야 하는 자리를 봤는데 없으면 센다
    if (optical_from_map) {
      for (std::size_t i = 0; i < matched.size() && i < tracks_.size();) {
        Track& t = tracks_[i];
        if (!t.fixture.empty()) {  // 시설은 깊이로만 지운다
          ++i;
          continue;
        }
        const auto p = srf::tfmath::apply(*optical_from_map, srf::msgs::Point{t.x, t.y, t.z});
        // 화각 콘 (camera/fov: viz 가 그리는 것과 같은 값) 이 있으면 그 안은 이번 관찰이 정답이라 못 본 것은 바로 지운다
        const double slope_x = fov_.valid ? fov_.slope_x : camera_.view_slope_x;
        const double slope_y = fov_.valid ? fov_.slope_y : camera_.view_slope_y;
        const double far_m = fov_.valid ? fov_.range_m : camera_.view_far;
        const bool in_view = p.z > camera_.view_near && p.z < far_m && std::abs(p.x / p.z) < slope_x && std::abs(p.y / p.z) < slope_y;
        if (!matched[i] && in_view) {
          ++t.missed;
        } else if (matched[i]) {
          t.missed = 0;
        }
        if (t.missed >= (fov_.valid ? 1 : static_cast<int>(max_missed_.value()))) {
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
    upsert_later(std::move(changed));
  }
  for (const auto& name : removed) {
    remove_later(name);
    // 화각 콘 (camera/fov) 이 있으면 콘 안의 마커는 이번 관찰에 없으면 바로 지운다 (1 번). 없으면 max_missed 번 연속 못 봐야 한다.
    int limit = static_cast<int>(max_missed_.value());
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (fov_.valid) limit = 1;
    }
    publish<srf::msgs::String>("object_marker/event", srf::msgs::String{"마커 " + name + " 삭제: 보이는 공간(화각)인데 그 자리에 없다"});
    logger().info("ObjectMarkers: %s 삭제 (그 자리를 %d 번 봤는데 없다)", name.c_str(), limit);
  }
}

// 지도가 바뀌었다: 내가 만든 (owner=object_marker 필드) dynamic 마커는 이어받고 (옛날에 본 것이라 오늘은 달라져 있을 수 있다: 그 공간이 화각 콘에 들어오면 이번 관찰이 정답이다), 남이 만든 것은 건드리지 않는다. 사람이 지운 (더는 없는) 마커는 추적을 그만둔다
void ObjectMarkers::on_markers(const srf::msgs::MapMarkers& markers) {
  std::lock_guard<std::mutex> lock(mutex_);
  foreign_.clear();
  for (const auto& m : markers.markers) {
    const bool is_fixture = m.name == "bin_can" || m.name == "bin_pet" || m.name == "bin_paper" || m.name == "work_mat";
    const bool mine = m.owner == "object_marker";
    if (is_fixture && !mine) foreign_.insert(m.name);
    if ((m.kind != "dynamic" && !is_fixture) || !mine) continue;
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
    if (is_fixture) {
      track.fixture = m.name == "work_mat" ? "mat" : "bin";
      track.ax = marker_number(m.properties, "approach_x", m.pose.position.x);
      track.ay = marker_number(m.properties, "approach_y", m.pose.position.y);
      track.ayaw = marker_number(m.properties, "approach_yaw", 0.0);
      tracks_.push_back(std::move(track));
      continue;
    }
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
