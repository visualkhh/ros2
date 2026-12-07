#include "object_detector.hpp"

#include <chrono>
#include <cmath>
#include <utility>

#include "srf/qos.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kItemRadius = 0.033;  // 물품: 깊이 보이는 면 → 중심

srf::Json numbers(std::initializer_list<double> values, int digits) {
  const double scale = std::pow(10.0, digits);
  srf::Json out = srf::Json::array();
  for (const double v : values) out.push(std::round(v * scale) / scale);
  return out;
}

srf::Json box_json(const std::array<double, 4>& b) { return numbers({b[0], b[1], b[2], b[3]}, 0); }

}  // namespace

ObjectDetector::ObjectDetector(srf::Context& context, Options options)
    : Node(context, "object_detector"), options_(std::move(options)) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  const auto keep = [this](srf::msgs::Image& slot, bool& seen) {
    return [this, &slot, &seen](const srf::msgs::Image& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      slot = m;
      seen = true;
    };
  };
  pi_subscription_ = subscribe<srf::msgs::Image>(options_.pi_topic, keep(pi_, pi_seen_), srf::QOS_SENSOR_DATA);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, keep(color_, color_seen_));
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, keep(depth_, depth_seen_));
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("object_detector/watch", [this](const srf::msgs::TriggerRequest&) {
    const bool on = !watching_.load();  // 토글
    set_watch(on);
    return srf::msgs::TriggerResponse{true, on ? "검출 보기 켬" : "검출 보기 끔"};
  });
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_watch", [this](const srf::msgs::SetBoolRequest& r) {
    set_watch(r.data);
    return srf::msgs::SetBoolResponse{true, r.data ? "검출 보기 켬" : "검출 보기 끔"};
  });
  publish_status("");
  {
    // 두 카메라의 방향·화각 (viz 가 TF·URDF 로 구한 카메라 자리에서 지도엔 부채꼴, 3D 엔 사각뿔로 그린다). 세로 화각 = 영상 비율 (RealSense 16:9, Pi 4:3)
    const auto vfov = [](double hfov_deg, double aspect) { return 2.0 * std::atan(std::tan(hfov_deg * kDeg / 2.0) * aspect) / kDeg; };
    srf::Json cameras = srf::Json::array();
    const auto add = [&](const char* name, const std::string& frame, double hfov_deg, double aspect, double range_m) {
      srf::Json c = srf::Json::object();
      c["name"] = name;
      c["frame"] = frame;
      c["hfov_deg"] = hfov_deg;
      c["vfov_deg"] = vfov(hfov_deg, aspect);
      c["range_m"] = range_m;
      cameras.push(c);
    };
    add("RealSense", options_.camera_frame, options_.camera.color_hfov_deg, 9.0 / 16.0, 1.6);
    add("Pi", options_.pi_frame, options_.pi_hfov_deg, 3.0 / 4.0, 1.6);
    srf::Json out = srf::Json::object();
    out["cameras"] = cameras;
    publish<srf::msgs::String>("camera/fov", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
  }
  logger().info("ObjectDetector: ready (service=object_detector/watch, topic=object_detector/seen, detect=%s)", options_.detect_url.c_str());
}

ObjectDetector::~ObjectDetector() {
  watching_.store(false);
  if (watcher_rs_.joinable()) watcher_rs_.join();
  if (watcher_pi_.joinable()) watcher_pi_.join();
}

void ObjectDetector::set_watch(bool on) {
  std::lock_guard<std::mutex> guard(watch_mutex_);
  if (watching_.load() == on) return;
  watching_.store(on);
  if (watcher_rs_.joinable()) watcher_rs_.join();
  if (watcher_pi_.joinable()) watcher_pi_.join();
  if (on) {
    watcher_rs_ = std::thread([this] { watch_loop(false); });
    watcher_pi_ = std::thread([this] { watch_loop(true); });
  }
  publish_status("");
}

void ObjectDetector::set_lock(std::optional<std::string> category) {
  std::lock_guard<std::mutex> lock(mutex_);
  lock_ = std::move(category);
}

void ObjectDetector::publish_status(const std::string& error) {
  srf::Json out = srf::Json::object();
  out["watching"] = watching_.load();
  out["error"] = error;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    srf::Json rate = srf::Json::object(), round = srf::Json::object();
    rate["realsense"] = rate_rs_.shown_rate;
    rate["pi"] = rate_pi_.shown_rate;
    round["realsense"] = rate_rs_.shown_ms;
    round["pi"] = rate_pi_.shown_ms;
    out["rate"] = rate;
    out["round_ms"] = round;
  }
  publish<srf::msgs::String>("object_detector/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

void ObjectDetector::watch_loop(bool pi) {
  double after = 0.0;
  std::string last_error;
  auto window = std::chrono::steady_clock::now();
  while (watching_.load()) {
    std::string error;
    const auto t0 = std::chrono::steady_clock::now();
    const bool done = look(pi, after, error);
    const auto t1 = std::chrono::steady_clock::now();
    bool show = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto& r = pi ? rate_pi_ : rate_rs_;
      if (done) ++r.frames, r.round_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double span = std::chrono::duration<double>(t1 - window).count();
      if (span >= 2.0) {  // 2 s 마다 장/s · 평균 왕복을 status 로
        r.shown_rate = std::round(r.frames / span * 10.0) / 10.0;
        r.shown_ms = r.frames ? std::round(r.round_ms / r.frames) : 0.0;
        r = Rate{0, 0.0, r.shown_rate, r.shown_ms};
        window = t1;
        show = true;
      }
    }
    if (error != last_error) {  // 검출기가 끊기면 한 번만 알린다
      if (!error.empty()) logger().warn("ObjectDetector: [%s] %s", pi ? "pi" : "realsense", error.c_str());
      last_error = error;
      show = true;
    }
    if (show) publish_status(error);
    if (!done) std::this_thread::sleep_for(std::chrono::milliseconds(error.empty() ? 10 : 500));
  }
}

bool ObjectDetector::look(bool pi, double& after, std::string& error) {
  detector::Frame frame;
  std::optional<std::string> lock_on;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pi ? !pi_seen_ : !(color_seen_ && depth_seen_)) return false;
    const auto& color = pi ? pi_ : color_;
    if (color.header.stamp < after) return false;  // 새 영상이 아직 없다
    frame.color = color;
    if (!pi) frame.depth = depth_;
    lock_on = lock_;
  }
  after = frame.color.header.stamp + 1e-6;  // 같은 영상을 두 번 보내지 않는다
  frame.model = options_.camera;
  if (pi) frame.model.color_hfov_deg = options_.pi_hfov_deg;
  const std::string& camera_frame = pi ? options_.pi_frame : options_.camera_frame;
  bool has_tf = true;
  try {
    const double stamp = frame.color.header.stamp;
    const auto at = [&](const std::string& child) {
      try {
        return tf_buffer_.lookup_transform("base_link", child, stamp).transform;
      } catch (const std::exception&) {  // 영상이 TF 보다 몇 ms 앞서면 가장 최근 자세
        return tf_buffer_.lookup_transform("base_link", child).transform;
      }
    };
    frame.base_from_camera = at(camera_frame);
    if (!pi) {
      frame.base_from_depth = at(options_.depth_frame);
      frame.gripper_z = at("end_effector_link").translation.z;
    }
  } catch (const std::exception&) {
    has_tf = false;  // TF 가 없으면 3D 없이 상자만 낸다
  }
  const auto request = pi ? detector::detect_request(frame.color, std::nullopt, options_.pi_hfov_deg, options_.tag_size)
                          : detector::detect_request(frame.color);
  const auto response = srf::http::post(options_.detect_url, request.content_type, request.body, options_.detect_timeout);
  if (!response.ok) {
    error = "검출기 서버(" + options_.detect_url + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return false;
  }
  auto seen = detector::parse_detect_reply(response.body, error);
  if (!seen) return false;

  // lock on: 정한 종류 중 가장 큰 것
  const detector::Detection* locked = nullptr;
  if (lock_on) {
    for (const auto& d : seen->objects) {
      if (d.category == *lock_on && (!locked || d.area() > locked->area())) locked = &d;
    }
  }
  srf::Json out = srf::Json::object();
  out["camera"] = pi ? "pi" : "realsense";
  out["stamp"] = frame.color.header.stamp;
  out["objects"] = srf::Json::array();
  for (const auto& d : seen->objects) {
    srf::Json o = srf::Json::object();
    o["category"] = d.category;
    o["label"] = d.label;
    o["bbox"] = box_json(d.bbox);
    if (d.image_angle_deg) {  // 화면 속 긴 축 (도) — 기울기
      o["angle"] = *d.image_angle_deg;
      o["angle_confidence"] = d.image_angle_confidence;
    }
    if (&d == locked) o["locked"] = true;
    // 깊이로 3D (RealSense 물품): 바닥 위 덩어리의 중심 · 긴 축 · 크기
    if (!pi && has_tf && d.category != "tag" && d.category != "bin" && d.category != "obstacle") {
      if (const auto shape = detector::locate_shape(frame, d.bbox, kItemRadius)) {
        o["base"] = numbers({shape->center.x, shape->center.y, shape->center.z}, 3);
        if (shape->pixels > 0) {
          o["axis_yaw"] = std::round(shape->axis_yaw / kDeg * 10.0) / 10.0;
          o["elongation"] = std::round(shape->elongation * 100.0) / 100.0;
          o["size"] = numbers({shape->footprint[0], shape->footprint[1]}, 3);
        }
      }
    }
    out["objects"].push(std::move(o));
  }
  out["tags"] = srf::Json::array();
  for (const auto& t : seen->tags) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["bbox"] = box_json(t.bbox);
    out["tags"].push(std::move(o));
  }
  if (!pi && has_tf) {
    try {  // 그리퍼 끝이 화면에 비친 자리 (카메라는 그리퍼 옆에 있다)
      const auto tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link").transform.translation;
      if (const auto at = detector::project(frame, tcp)) out["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
    } catch (const std::exception&) {
    }
  }
  publish<srf::msgs::String>("object_detector/seen", srf::msgs::String{out.dump()});
  return true;
}

}  // namespace srf_recycling_ws
