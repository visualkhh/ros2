#include "object_tracker.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <utility>

#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/http.hpp"

namespace srf_recycling_ws {

using srf::msgs::Vector3;

namespace {

constexpr double kItemRadius = 0.033;  // 물품: 깊이 앞면 → 중심
constexpr int kMaxMisses = 3;          // 화면 안인데 이만큼 연달아 못 보면 없어진 것
constexpr double kForget = 120.0;      // 이만큼 (s) 못 본 물체는 잊는다 (화면 밖이어도)
constexpr double kViewMargin = 60.0;   // 예측 상자 중심이 화면 가장자리에서 이만큼(0~1000) 안쪽이어야 "보여야 한다"

srf::Json numbers(std::initializer_list<double> values, int digits) {
  srf::Json out = srf::Json::array();
  const double scale = std::pow(10.0, digits);
  for (const double v : values) out.push(std::round(v * scale) / scale);
  return out;
}

srf::Json box_json(const std::array<double, 4>& b) {
  srf::Json out = srf::Json::array();
  for (const double v : b) out.push(static_cast<std::int64_t>(std::lround(v)));
  return out;
}

// 고정 좌표 점과 실제 크기 → 그 카메라 자세에서 본 화면 상자 (0~1000). 카메라 뒤면 nullopt
std::optional<std::array<double, 4>> predict_box(const recycler::Frame& frame, const srf::msgs::Transform& fixed_from_camera,
                                                 const Vector3& odom, const std::array<double, 2>& size) {
  // project() 는 base_link 점을 받는다 → frame.base_from_camera 자리에 fixed_from_camera 를 넣으면 고정 좌표 점을 받는다
  recycler::Frame f = frame;
  f.base_from_camera = fixed_from_camera;
  const auto c = recycler::project(f, odom);
  if (!c) return std::nullopt;
  const auto p = srf::tfmath::apply(srf::tfmath::inverse(fixed_from_camera), odom);
  const double cw = frame.color.width, ch = frame.color.height;
  const double fpx = (cw * 0.5) / std::tan(frame.model.color_hfov_deg * 3.14159265358979323846 / 360.0);
  const double hw = size[0] / 2 * fpx / p.z / cw * 1000.0, hh = size[1] / 2 * fpx / p.z / ch * 1000.0;
  return std::array<double, 4>{(*c)[0] - hw, (*c)[1] - hh, (*c)[0] + hw, (*c)[1] + hh};
}

}  // namespace

ObjectTracker::ObjectTracker(srf::Context& context, Options options)
    : Node(context, "object_tracker"), options_(std::move(options)) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, [this](const srf::msgs::Image& m) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      color_ = m;
    }
    cv_.notify_one();
  });
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depth_ = m;
    depth_seen_ = true;
  });
  publish_timer_ = create_timer(options_.publish_period, [this] { publish_tracks(); });
  worker_ = std::thread([this] { worker(); });
  logger().info("ObjectTracker: ready (topic=objects/tracked, detect=%s, fixed=%s)", options_.detect_url.c_str(),
                options_.fixed_frame.c_str());
}

ObjectTracker::~ObjectTracker() {
  stop_.store(true);
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  shutdown();
}

double ObjectTracker::gate(const std::string& category) {
  if (category == "bin") return 0.30;
  if (category == "obstacle") return 0.25;
  return 0.10;  // 물품: 이보다 멀면 다른 물체
}

std::optional<srf::msgs::Transform> ObjectTracker::camera_in_fixed(std::optional<double> stamp) const {
  try {
    srf::msgs::Transform base_from_camera, fixed_from_base;
    try {
      base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
      fixed_from_base = tf_buffer_.lookup_transform(options_.fixed_frame, "base_link", stamp).transform;
    } catch (const std::exception&) {  // 영상이 TF 보다 몇 ms 앞서면 가장 최근 자세
      base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame).transform;
      fixed_from_base = tf_buffer_.lookup_transform(options_.fixed_frame, "base_link").transform;
    }
    return srf::tfmath::compose(fixed_from_base, base_from_camera);
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void ObjectTracker::worker() {
  while (!stop_.load()) {
    srf::msgs::Image color, depth;
    {
      std::unique_lock<std::mutex> lock(mutex_);
      cv_.wait_for(lock, std::chrono::milliseconds(200), [this] {
        return stop_.load() || (depth_seen_ && color_.header.stamp > processed_stamp_ && !color_.data.empty());
      });
      if (stop_.load()) return;
      if (!depth_seen_ || color_.data.empty() || color_.header.stamp <= processed_stamp_) continue;
      color = color_;
      depth = depth_;
    }
    process(color, depth);
  }
}

void ObjectTracker::process(const srf::msgs::Image& color, const srf::msgs::Image& depth) {
  const double stamp = color.header.stamp;
  recycler::Frame frame;
  frame.color = color;
  frame.depth = depth;
  frame.model = options_.camera;
  srf::msgs::Transform fixed_from_camera;
  try {
    try {
      frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
    } catch (const std::exception&) {
      frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame).transform;
    }
  } catch (const std::exception&) {
    std::lock_guard<std::mutex> lock(mutex_);
    processed_stamp_ = stamp;
    return;
  }
  const auto camera_fixed = camera_in_fixed(stamp);
  if (!camera_fixed) {
    std::lock_guard<std::mutex> lock(mutex_);
    processed_stamp_ = stamp;
    return;
  }
  fixed_from_camera = *camera_fixed;
  const srf::msgs::Transform fixed_from_base = srf::tfmath::compose(fixed_from_camera, srf::tfmath::inverse(frame.base_from_camera));

  // 검출
  const auto response = srf::http::post_json(options_.detect_url, recycler::detect_request(color), options_.detect_timeout);
  std::optional<recycler::Seen> seen;
  std::string error;
  if (response.ok) {
    seen = recycler::parse_detect_reply(response.body, error);
  } else {
    error = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
  }
  if (!seen) {
    std::lock_guard<std::mutex> lock(mutex_);
    processed_stamp_ = stamp;
    if (error != last_error_) logger().warn("ObjectTracker: 검출기 서버(%s): %s", options_.detect_url.c_str(), error.c_str());
    last_error_ = error;
    return;
  }

  // 검출 → 3D (그 영상 시각의 자세로) → 고정 좌표
  struct Measured {
    recycler::Detection det;
    Vector3 odom;
    std::array<double, 2> size;
  };
  std::vector<Measured> measured;
  const auto camera = frame.base_from_camera.translation;
  for (const auto& d : seen->objects) {
    std::optional<Vector3> base;
    if (d.category == "bin" || d.category == "obstacle") {
      base = recycler::locate_point(frame, d.bbox, 0.2);  // 큰 것: 앞면
    } else if (d.category != "tag") {
      base = recycler::locate_object(frame, d.bbox, kItemRadius);
    }
    if (!base) continue;
    const double distance = std::hypot(base->x - camera.x, base->y - camera.y, base->z - camera.z);
    measured.push_back({d, srf::tfmath::apply(fixed_from_base, *base), recycler::metric_size(frame, d.bbox, distance)});
  }

  std::lock_guard<std::mutex> lock(mutex_);
  processed_stamp_ = stamp;
  last_error_.clear();
  width_ = color.width;
  height_ = color.height;
  tags_ = seen->tags;
  for (auto& t : tracks_) t.detected = false;
  // 짝짓기: 같은 종류(회수통은 같은 표지) 중 가장 가까운 추적 물체 (gate 안). 한 추적 물체에 하나만
  std::vector<bool> used(tracks_.size(), false);
  for (const auto& m : measured) {
    int best = -1;
    double best_distance = gate(m.det.category);
    for (std::size_t i = 0; i < tracks_.size(); ++i) {
      const auto& t = tracks_[i];
      if (used[i] || t.category != m.det.category || (m.det.category == "bin" && t.label != m.det.label)) continue;
      const double distance = std::hypot(t.odom.x - m.odom.x, t.odom.y - m.odom.y);
      if (distance < best_distance) {
        best_distance = distance;
        best = static_cast<int>(i);
      }
    }
    if (best < 0) {
      Track t;
      t.id = next_id_++;
      t.category = m.det.category;
      t.label = m.det.label;
      t.odom = m.odom;
      t.size = m.size;
      t.last_seen = stamp;
      t.hits = 1;
      t.detected = true;
      t.detected_bbox = m.det.bbox;
      tracks_.push_back(t);
      used.push_back(true);
      continue;
    }
    auto& t = tracks_[static_cast<std::size_t>(best)];
    used[static_cast<std::size_t>(best)] = true;
    constexpr double a = 0.5;  // 새 측정 반, 이전 반 (가까워질수록 더 정확해진다)
    t.odom = {t.odom.x + a * (m.odom.x - t.odom.x), t.odom.y + a * (m.odom.y - t.odom.y), t.odom.z + a * (m.odom.z - t.odom.z)};
    t.size = {t.size[0] + a * (m.size[0] - t.size[0]), t.size[1] + a * (m.size[1] - t.size[1])};
    t.label = m.det.label;
    t.last_seen = stamp;
    ++t.hits;
    t.misses = 0;
    t.detected = true;
    t.detected_bbox = m.det.bbox;
  }
  // 못 본 것: 이 영상에서 화면 안쪽에 있어야 했는데 안 보였으면 misses (가려졌거나 없어졌다)
  for (std::size_t i = 0; i < tracks_.size(); ++i) {
    auto& t = tracks_[i];
    if (used[i]) continue;
    const auto box = predict_box(frame, fixed_from_camera, t.odom, t.size);
    const bool in_view = box && (*box)[0] + (*box)[2] > 2 * kViewMargin && (*box)[0] + (*box)[2] < 2 * (1000 - kViewMargin) &&
                         (*box)[1] + (*box)[3] > 2 * kViewMargin && (*box)[1] + (*box)[3] < 2 * (1000 - kViewMargin);
    if (in_view) ++t.misses;
  }
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return t.misses >= kMaxMisses || stamp - t.last_seen > kForget; }),
                tracks_.end());
}

void ObjectTracker::publish_tracks() {
  const auto fixed_from_camera = camera_in_fixed(std::nullopt);  // 지금 자세
  srf::Json out = srf::Json::object();
  srf::msgs::Transform base_from_fixed;
  bool have_base = false;
  try {
    base_from_fixed = tf_buffer_.lookup_transform("base_link", options_.fixed_frame).transform;
    have_base = true;
  } catch (const std::exception&) {
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (width_ == 0) return;
  recycler::Frame frame;  // 투영만 한다 (크기·화각)
  frame.color.width = width_;
  frame.color.height = height_;
  frame.model = options_.camera;
  out["stamp"] = now();
  out["frame_stamp"] = processed_stamp_;
  out["width"] = static_cast<std::int64_t>(width_);
  out["height"] = static_cast<std::int64_t>(height_);
  out["tracks"] = srf::Json::array();
  for (const auto& t : tracks_) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["category"] = t.category;
    o["label"] = t.label;
    o["odom"] = numbers({t.odom.x, t.odom.y, t.odom.z}, 4);
    if (have_base) {
      const auto b = srf::tfmath::apply(base_from_fixed, t.odom);
      o["base"] = numbers({b.x, b.y, b.z}, 4);
    }
    o["size"] = numbers({t.size[0], t.size[1]}, 4);
    const auto box = fixed_from_camera ? predict_box(frame, *fixed_from_camera, t.odom, t.size) : std::nullopt;
    o["bbox"] = box ? box_json(*box) : srf::Json();
    o["detected"] = t.detected;
    o["detected_bbox"] = box_json(t.detected_bbox);
    o["age"] = std::max(0.0, now() - t.last_seen);
    o["hits"] = static_cast<std::int64_t>(t.hits);
    out["tracks"].push(std::move(o));
  }
  out["tags"] = srf::Json::array();
  for (const auto& tag : tags_) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(tag.id);
    o["bbox"] = box_json(tag.bbox);
    o["center"] = numbers({tag.center[0], tag.center[1]}, 0);
    out["tags"].push(std::move(o));
  }
  // 그리퍼 끝이 화면에 비친 자리 (카메라는 그리퍼 옆에 있다)
  try {
    const auto tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
    const auto base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame).transform;
    recycler::Frame f = frame;
    f.base_from_camera = base_from_camera;
    if (const auto at = recycler::project(f, tcp)) out["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
  } catch (const std::exception&) {
  }
  publish<srf::msgs::String>("objects/tracked", srf::msgs::String{out.dump()});
}

}  // namespace srf_recycling_ws
