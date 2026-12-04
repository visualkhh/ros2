#include "vlm.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../ai/step_policy.hpp"
#include "../ai/vocabulary.hpp"
#include "srf/msgs.hpp"
#include "srf/nodes/map/map_marker.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

namespace {

// sidecar /query 요청 본문
std::string query_body(const srf::msgs::Image& image, const std::string& question) {
  srf::Json body = srf::Json::object();
  body["image_b64"] = srf::base64::encode(image.data);
  body["encoding"] = image.encoding;
  body["width"] = static_cast<std::int64_t>(image.width);
  body["height"] = static_cast<std::int64_t>(image.height);
  body["question"] = question;
  return body.dump();
}

std::string sidecar_base(const std::string& url) {
  const auto slash = url.rfind('/');
  return slash == std::string::npos ? url : url.substr(0, slash);
}

srf::msgs::String http_error(const srf::http::Response& response) {
  srf::Json out = srf::Json::object();
  out["ok"] = false;
  out["error"] = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
  return srf::msgs::String{out.dump()};
}

}  // namespace

std::optional<FoundObject> find_object(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera,
                                       const srf::msgs::Transform& base_from_optical, const std::array<int, 4>& box,
                                       double floor_z, double radius, FindStats* stats) {
  FindStats local;
  FindStats& st = stats != nullptr ? *stats : local;
  const int w = camera.width, h = camera.height;
  if (w <= 0 || h <= 0 || depth_mm.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) return std::nullopt;
  // 찾는 창: bbox 를 가로세로 60 % 씩 넓힌다 (bbox 가 빗나가도 옆의 덩어리를 잡도록)
  const int bw = box[2] - box[0], bh = box[3] - box[1];
  const int pad = std::max({bw, bh, 60});  // VLM bbox 가 빗나가도 옆의 덩어리가 창 안에 들어오게
  const int x0 = std::max(0, box[0] - pad), x1 = std::min(w, box[2] + pad);
  const int y0 = std::max(0, box[1] - pad), y1 = std::min(h, box[3] + pad);
  if (x1 - x0 < 3 || y1 - y0 < 3) return std::nullopt;
  const int cw = x1 - x0, ch = y1 - y0;
  st.window_pixels = cw * ch;
  constexpr double kMinHeight = 0.015, kMaxHeight = 0.25;  // 바닥 위 1.5~25 cm: 물품 (더 높은 것은 팔·사람·벽)
  std::vector<srf::msgs::Vector3> point(static_cast<std::size_t>(cw) * static_cast<std::size_t>(ch));
  std::vector<char> solid(point.size(), 0);
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      const double z = depth_mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] / 1000.0;
      if (z < 0.10 || z > 2.5) continue;
      const srf::msgs::Vector3 optical{(x - camera.cx) * z / camera.fx, (y - camera.cy) * z / camera.fy, z};
      const auto p = srf::tfmath::apply(base_from_optical, optical);
      const std::size_t i = static_cast<std::size_t>(y - y0) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(x - x0);
      point[i] = p;
      solid[i] = p.z - floor_z >= kMinHeight && p.z - floor_z <= kMaxHeight;
      ++st.valid;
      st.solid += solid[i];
      st.min_z = std::min(st.min_z, p.z);
      st.max_z = std::max(st.max_z, p.z);
    }
  }
  // 덩어리: 4 이웃, 이웃끼리 깊이 차 4 cm 이하
  std::vector<int> label(point.size(), -1);
  struct Blob {
    std::vector<std::size_t> cells;
    int inside = 0;
  };
  std::vector<Blob> blobs;
  for (std::size_t seed = 0; seed < point.size(); ++seed) {
    if (!solid[seed] || label[seed] >= 0) continue;
    Blob blob;
    std::vector<std::size_t> stack{seed};
    label[seed] = static_cast<int>(blobs.size());
    while (!stack.empty()) {
      const std::size_t i = stack.back();
      stack.pop_back();
      blob.cells.push_back(i);
      const int px = static_cast<int>(i % static_cast<std::size_t>(cw)) + x0, py = static_cast<int>(i / static_cast<std::size_t>(cw)) + y0;
      if (px >= box[0] && px < box[2] && py >= box[1] && py < box[3]) ++blob.inside;
      const int dx[4] = {1, -1, 0, 0}, dy[4] = {0, 0, 1, -1};
      for (int k = 0; k < 4; ++k) {
        const int nx = px + dx[k] - x0, ny = py + dy[k] - y0;
        if (nx < 0 || ny < 0 || nx >= cw || ny >= ch) continue;
        const std::size_t j = static_cast<std::size_t>(ny) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(nx);
        if (!solid[j] || label[j] >= 0) continue;
        if (std::abs(point[j].x - point[i].x) > 0.04 && std::abs(point[j].y - point[i].y) > 0.04) continue;
        label[j] = label[i];
        stack.push_back(j);
      }
    }
    blobs.push_back(std::move(blob));
  }
  // bbox 안에 가장 많이 들어 있는 덩어리 (너무 작으면 잡음)
  const Blob* best = nullptr;
  for (const auto& blob : blobs) {
    if (blob.cells.size() < 12) continue;
    if (best == nullptr || blob.inside > best->inside || (blob.inside == best->inside && blob.cells.size() > best->cells.size())) best = &blob;
  }
  st.blobs = static_cast<int>(blobs.size());
  if (best != nullptr) {
    st.best_inside = best->inside;
    st.best_size = static_cast<int>(best->cells.size());
  }
  // bbox 와 겹치는 덩어리가 없으면 (VLM 위치가 빗나갔다) bbox 중심에서 가장 가까운 큰 덩어리를 쓴다
  if (best == nullptr || best->inside < 6) {
    const double bcx = (box[0] + box[2]) / 2.0, bcy = (box[1] + box[3]) / 2.0;
    const double reach = std::max(100.0, 2.0 * std::max(bw, bh));
    double nearest = 1e18;
    best = nullptr;
    for (const auto& blob : blobs) {
      if (blob.cells.size() < 40) continue;
      double sx = 0.0, sy = 0.0;
      for (const std::size_t i : blob.cells) {
        sx += static_cast<double>(i % static_cast<std::size_t>(cw)) + x0;
        sy += static_cast<double>(i / static_cast<std::size_t>(cw)) + y0;
      }
      const double d = std::hypot(sx / static_cast<double>(blob.cells.size()) - bcx, sy / static_cast<double>(blob.cells.size()) - bcy);
      if (d < reach && d < nearest) {
        nearest = d;
        best = &blob;
      }
    }
    if (best == nullptr) return std::nullopt;
  }
  std::vector<double> xs, ys, zs;
  FoundObject out;
  out.box = {1 << 30, 1 << 30, -1, -1};
  for (const std::size_t i : best->cells) {
    xs.push_back(point[i].x);
    ys.push_back(point[i].y);
    zs.push_back(point[i].z);
    const int px = static_cast<int>(i % static_cast<std::size_t>(cw)) + x0, py = static_cast<int>(i / static_cast<std::size_t>(cw)) + y0;
    out.box = {std::min(out.box[0], px), std::min(out.box[1], py), std::max(out.box[2], px + 1), std::max(out.box[3], py + 1)};
  }
  const auto median = [](std::vector<double>& v) {
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
  };
  const double mx = median(xs), my = median(ys);
  std::sort(zs.begin(), zs.end());
  const double top = zs[zs.size() * 9 / 10];  // 윗면 (잡음 한 점에 흔들리지 않게 90 백분위)
  // 보이는 것은 앞면 → 중심은 시선 방향(수평)으로 반지름만큼 안쪽
  const double norm = std::hypot(mx, my);
  out.center.x = norm > 1e-6 ? mx + radius * mx / norm : mx;
  out.center.y = norm > 1e-6 ? my + radius * my / norm : my;
  out.center.z = (top + floor_z) / 2.0;  // 바닥~윗면의 가운데 = 물체 중심 높이
  out.pixels = static_cast<int>(best->cells.size());
  return out;
}

int norm_coord(double value, double size) { return static_cast<int>(std::floor(value * 1000.0 / size + 0.5)); }

std::optional<std::array<int, 4>> project_marker(const srf::msgs::MapMarker& m, const srf::msgs::Transform& optical_from_map,
                                                 double fx, double fy, double cx, double cy, int width, int height) {
  // dataset.cpp 6) 와 같다: 작은 마커도 6 cm 상자, 꼭짓점 8 + 중심 2, 바닥 아래는 0
  const double sx = std::max(m.scale.x, 0.06), sy = std::max(m.scale.y, 0.06), sz = std::max(m.scale.z, 0.06);
  const double yaw = srf::tfmath::yaw_of(m.pose.orientation);
  int x0 = 1 << 30, y0 = 1 << 30, x1 = -1, y1 = -1, inside = 0;
  for (int a = -1; a <= 1; ++a) {
    for (int b = -1; b <= 1; ++b) {
      for (int c = -1; c <= 1; c += 2) {
        if ((a == 0) != (b == 0)) continue;
        const double lx = a * sx / 2, ly = b * sy / 2;
        const srf::msgs::Point w{m.pose.position.x + lx * std::cos(yaw) - ly * std::sin(yaw),
                                 m.pose.position.y + lx * std::sin(yaw) + ly * std::cos(yaw),
                                 std::max(0.0, m.pose.position.z + c * sz / 2)};
        const auto p = srf::tfmath::apply(optical_from_map, w);
        if (p.z < 0.05) continue;
        const int px = static_cast<int>(fx * p.x / p.z + cx);
        const int py = static_cast<int>(fy * p.y / p.z + cy);
        if (px < 0 || py < 0 || px >= width || py >= height) continue;
        ++inside;
        x0 = std::min(x0, px);
        y0 = std::min(y0, py);
        x1 = std::max(x1, px);
        y1 = std::max(y1, py);
      }
    }
  }
  if (inside == 0) return std::nullopt;
  return std::array<int, 4>{x0, y0, x1 + 1, y1 + 1};
}

std::string marker_context(std::vector<MarkerBox> boxes) {
  if (boxes.empty()) return "Map markers in view: none.";
  std::sort(boxes.begin(), boxes.end(), [](const MarkerBox& a, const MarkerBox& b) { return a.name < b.name; });
  std::string out = "Map markers in view: ";
  for (std::size_t i = 0; i < boxes.size(); ++i) {
    const auto& b = boxes[i];
    out += (i ? "; " : "") + b.name + " (" + b.kind + ") [" + std::to_string(b.bbox[0]) + "," + std::to_string(b.bbox[1]) +
           "," + std::to_string(b.bbox[2]) + "," + std::to_string(b.bbox[3]) + "]";
  }
  return out + ".";
}

std::string Vlm::context_for(const srf::msgs::Image& image) {
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  if (image.width == 0 || image.height == 0) return marker_context({});
  srf::msgs::Transform optical_from_map;
  try {
    optical_from_map = tf_buffer_
                           .lookup_transform(camera_.color_frame, "map",
                                             image.header.stamp > 0.0 ? image.header.stamp - 0.05 : now())
                           .transform;
  } catch (const std::exception&) {
    return marker_context({});  // map TF 가 아직 없다 (SLAM 시작 직후)
  }
  const double w = image.width, h = image.height;
  const double fx = (w / 2.0) / std::tan(camera_.color_hfov_deg * M_PI / 360.0);  // 정사각 화소
  std::vector<MarkerBox> boxes;
  for (const auto& m : markers.markers) {
    if (m.kind != "pick" && m.kind != "drop" && m.kind != "panel" && m.kind != "button") continue;  // vqa.py CONTEXT_KINDS
    if (const auto px = project_marker(m, optical_from_map, fx, fx, w / 2.0, h / 2.0, static_cast<int>(w), static_cast<int>(h))) {
      boxes.push_back({m.name, m.kind,
                       {norm_coord((*px)[0], w), norm_coord((*px)[1], h), norm_coord((*px)[2], w), norm_coord((*px)[3], h)}});
    }
  }
  return marker_context(std::move(boxes));
}

Vlm::Vlm(srf::Context& context, std::string url, std::string camera_topic, double timeout_s, Camera camera)
    : Node(context, "vlm"),
      url_(std::move(url)),
      camera_(std::move(camera)),
      camera_topic_(std::move(camera_topic)),
      timeout_s_(timeout_s > 0.0 ? timeout_s : 60.0) {
  // 기본은 model (VLM 이 step 을 추론한다: v9 test 96 %). 모델과 모순되는 step 은 inconsistent() 가 규칙으로 대신한다.
  // 환경변수 SRF_RECYCLING_WS_STEP_POLICY=rule 로 규칙 정책으로 되돌린다 (비교·VLM 서버가 없을 때).
  const char* policy_env = std::getenv("SRF_RECYCLING_WS_STEP_POLICY");
  step_policy_ = declare_parameter<std::string>("step_policy", policy_env != nullptr ? policy_env : "model",
                                                [](const std::string& v) { return v == "rule" || v == "model"; });
  observe_period_ = declare_parameter<double>("observe_period", 5.0, [](double v) { return v >= 0.0; });
  boxes_period_ = declare_parameter<double>("boxes_period", 0.5, [](double v) { return v >= 0.0; });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  scan_subscription_ = subscribe<srf::msgs::LaserScan>("scan", [this](const srf::msgs::LaserScan& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    scan_ = m;
    scan_seen_ = true;
  }, srf::QOS_SENSOR_DATA);
  camera_subscription_ = subscribe<srf::msgs::Image>(camera_topic_, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    image_ = m;
    image_seen_ = true;
  });
  if (!camera_.extra_image_topic.empty()) {
    extra_subscription_ = subscribe<srf::msgs::Image>(camera_.extra_image_topic, [this](const srf::msgs::Image& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      extra_image_ = m;
      extra_seen_ = true;
    });
  }
  depth_subscription_ = subscribe<srf::msgs::Image>(camera_.depth_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depth_ = m;
    depth_seen_ = true;
  });
  truth_subscription_ = subscribe<srf::msgs::String>("recycling/truth", [this](const srf::msgs::String& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    truth_ = m.data;
  });
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  const auto serve = [this, &context](const std::string& name, srf::msgs::String (Vlm::*handler)(const srf::msgs::String&)) {
    servers_.push_back(std::make_unique<Server>(context, name, [this, handler](auto& handle) {
      handle.publish_feedback(srf::msgs::String{R"({"stage":"asking"})"});
      srf::msgs::String result = (this->*handler)(handle.goal());
      if (handle.is_cancel_requested()) result.data = R"({"ok":false,"error":"취소"})";
      return result;
    }));
  };
  serve("vlm/step", &Vlm::handle_step);
  serve("vlm/detect", &Vlm::handle_detect);
  create_service<srf::msgs::String, srf::msgs::String>("vlm/models", [this](const srf::msgs::String&) {
    const auto response = srf::http::get(sidecar_base(url_) + "/models", timeout_s_);
    return response.ok ? srf::msgs::String{response.body} : http_error(response);
  });
  create_service<srf::msgs::String, srf::msgs::String>("vlm/model", [this](const srf::msgs::String& request) {
    srf::Json body = srf::Json::parse(request.data).value_or(srf::Json::object());
    if (!body.contains("name")) body["name"] = request.data;
    const auto response = srf::http::post_json(sidecar_base(url_) + "/model", body.dump(), timeout_s_);
    return response.ok ? srf::msgs::String{response.body} : http_error(response);
  });
  // 검출기 서버(detect_server)의 모델 목록·교체: vlm/models · vlm/model 과 같은 방식 (viz AI 패널의 Detect model 드롭다운)
  create_service<srf::msgs::String, srf::msgs::String>("detect/models", [this](const srf::msgs::String&) {
    if (camera_.detect_url.empty()) return srf::msgs::String{R"({"ok":false,"error":"검출기 서버 주소가 없다"})"};
    const auto response = srf::http::get(sidecar_base(camera_.detect_url) + "/models", timeout_s_);
    return response.ok ? srf::msgs::String{response.body} : http_error(response);
  });
  create_service<srf::msgs::String, srf::msgs::String>("detect/model", [this](const srf::msgs::String& request) {
    if (camera_.detect_url.empty()) return srf::msgs::String{R"({"ok":false,"error":"검출기 서버 주소가 없다"})"};
    srf::Json body = srf::Json::parse(request.data).value_or(srf::Json::object());
    if (!body.contains("name")) body["name"] = request.data;
    const auto response = srf::http::post_json(sidecar_base(camera_.detect_url) + "/model", body.dump(), timeout_s_);
    return response.ok ? srf::msgs::String{response.body} : http_error(response);
  });
  observe_thread_ = std::thread([this] { observe_loop(); });
  boxes_thread_ = std::thread([this] { boxes_loop(); });
  logger().info("Vlm: ready action=vlm/step|detect policy=%s observe=%.1fs sidecar=%s", step_policy_.value().c_str(),
                observe_period_.value(), url_.c_str());
}

Vlm::~Vlm() {
  stop_.store(true);
  if (observe_thread_.joinable()) observe_thread_.join();
  if (boxes_thread_.joinable()) boxes_thread_.join();
  if (object_markers_call_.valid()) object_markers_call_.wait();
  servers_.clear();
  shutdown();
}

void Vlm::status(const std::string& stage, srf::Json fields) {
  srf::Json out = fields.is_object() ? std::move(fields) : srf::Json::object();
  out["stage"] = stage;
  publish<srf::msgs::String>("vlm/status", srf::msgs::String{out.dump()});
}

std::optional<srf::msgs::Image> Vlm::latest_image() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!image_seen_) return std::nullopt;
  return image_;
}

// 스스로 주기적으로 본다 → vlm/objects 가 늘 "몇 초 전에 본 것"
void Vlm::observe_loop() {
  double waited = 0.0;
  while (!stop_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    waited += 0.1;
    const double period = observe_period_.value();
    if (period <= 0.0 || waited < period) continue;
    waited = 0.0;
    if (busy_.load() > 0) continue;  // step·detect 가 sidecar 를 쓰는 중
    if (const auto image = latest_image()) (void)detect(*image);
  }
}

// 카메라 방향·화각 (viz 가 TF·URDF 로 구한 카메라 위치에서 부채꼴·사각뿔로 그린다). 세로 화각 = 가로 화각과 영상 비율 (정사각 화소).
void Vlm::publish_fov(const std::optional<srf::msgs::Image>& primary, const std::optional<srf::msgs::Image>& extra) {
  const auto entry = [](const std::string& name, const std::string& frame, const std::string& image_topic, double hfov_deg,
                        const srf::msgs::Image& image, double range_m) {
    srf::Json item = srf::Json::object();
    item["name"] = name;
    item["frame"] = frame;
    item["image"] = image_topic;
    item["hfov_deg"] = hfov_deg;
    item["vfov_deg"] = 2.0 * std::atan(std::tan(hfov_deg * M_PI / 360.0) * image.height / std::max<double>(image.width, 1.0)) * 180.0 / M_PI;
    item["range_m"] = range_m;
    return item;
  };
  srf::Json out = srf::Json::object();
  out["cameras"] = srf::Json::array();
  if (primary) out["cameras"].push(entry(camera_.name, camera_.color_frame, camera_topic_, camera_.color_hfov_deg, *primary, camera_.fov_range_m));
  if (extra && camera_.extra_hfov_deg > 0.0) {
    out["cameras"].push(entry(camera_.extra_name, camera_.extra_frame, camera_.extra_image_topic, camera_.extra_hfov_deg, *extra, camera_.extra_fov_range_m));
  }
  publish<srf::msgs::String>("camera/fov", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

// 새 영상이 올 때마다 (boxes_period 초 이내는 건너뜀) 검출기에 물어 카메라별 토픽으로 상자를 낸다. 마커·위치와 무관 (viz 박스용)
void Vlm::boxes_loop() {
  double last_primary = -1.0, last_extra = -1.0, last_fov = -1e9;
  while (!stop_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(std::max(0.05, boxes_period_.value()) * 1000.0)));
    std::optional<srf::msgs::Image> primary, extra;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (image_seen_) primary = image_;
      if (extra_seen_) extra = extra_image_;
    }
    if ((primary || extra) && now() - last_fov > 5.0) {  // 5 초마다 (latched 만으로는 gateway 재접속 후 못 받을 수 있다)
      last_fov = now();
      publish_fov(primary, extra);
    }
    if (boxes_period_.value() <= 0.0 || camera_.detect_url.empty()) continue;
    if (primary && primary->header.stamp != last_primary) {
      last_primary = primary->header.stamp;
      detect_boxes(*primary, camera_.objects_topic, camera_topic_);
    }
    if (extra && extra->header.stamp != last_extra) {
      last_extra = extra->header.stamp;
      detect_boxes(*extra, camera_.extra_objects_topic, camera_.extra_image_topic);
    }
  }
}

// 다른 카메라 영상의 물체 상자만 낸다 (영상에 직접 그리는 용도). 위치·마커는 만들지 않는다. 맥락은 detect 와 같이 항상 "none"
void Vlm::detect_boxes(const srf::msgs::Image& image, const std::string& objects_topic, const std::string& image_topic) {
  const auto answer = ask_detector(image);
  if (!answer) return;  // 검출기 서버가 없으면 상자는 없다 (VLM 에 자주 묻지 않는다)
  const srf::Json reply = srf::Json::parse(*answer).value_or(srf::Json());
  if (!reply.is_array()) return;
  srf::Json seen = srf::Json::object();
  seen["stamp"] = now();
  seen["image"] = image_topic;
  seen["objects"] = srf::Json::array();
  for (const auto& item : reply.as_array()) {
    const auto& box = item["bbox"].as_array();
    if (box.size() != 4 || !(box[2].as_double() > box[0].as_double()) || !(box[3].as_double() > box[1].as_double())) continue;
    srf::Json object = srf::Json::object();
    object["category"] = item["category"].as_string("unknown");
    object["label"] = item["label"].as_string();
    object["bbox"] = item["bbox"];
    seen["objects"].push(std::move(object));
  }
  publish<srf::msgs::String>(objects_topic, srf::msgs::String{seen.dump()}, srf::QOS_LATCHED);
}

std::optional<std::string> Vlm::ask(const srf::msgs::Image& image, const std::string& question, std::string& error,
                                    const std::string& context) {
  ++busy_;
  struct Done {
    std::atomic<int>& n;
    ~Done() { --n; }
  } done{busy_};
  const srf::http::Response response =
      srf::http::post_json(url_, query_body(image, (context.empty() ? context_for(image) : context) + "\n" + question), timeout_s_);
  if (!response.ok) {
    error = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
    return std::nullopt;
  }
  const auto reply = srf::Json::parse(response.body);
  if (!reply || !(*reply)["answer"].is_string()) {
    error = "sidecar 응답에 answer 가 없다";
    return std::nullopt;
  }
  return (*reply)["answer"].as_string();
}

std::optional<std::string> Vlm::ask_detector(const srf::msgs::Image& image) {
  if (camera_.detect_url.empty()) return std::nullopt;
  const srf::http::Response response = srf::http::post_json(camera_.detect_url, query_body(image, ""), timeout_s_);
  if (!response.ok) {
    // 조용히 VLM 서버로 넘어가면 검출기 서버가 안 닿는 것을 모른다: 사유가 바뀔 때만 한 번 알린다
    const std::string reason = response.error.empty() ? "http " + std::to_string(response.status) : response.error;
    if (reason != last_detect_error_) {
      last_detect_error_ = reason;
      logger().warn("Vlm: 검출기 서버(%s) 실패: %s — VLM 서버로 대신 묻는다", camera_.detect_url.c_str(), reason.c_str());
    }
    return std::nullopt;
  }
  last_detect_error_.clear();
  const auto reply = srf::Json::parse(response.body);
  if (!reply || !(*reply)["answer"].is_string()) return std::nullopt;
  return (*reply)["answer"].as_string();
}

std::optional<std::string> Vlm::ask_detect(const srf::msgs::Image& image, const std::string& question, std::string& error,
                                           const std::string& context) {
  if (const auto answer = ask_detector(image)) return answer;  // 검출기 서버가 없다 (다른 구성) 면 아래 VLM 서버로
  return ask(image, question, error, context);
}

// Pi 카메라(depth 없음): bbox 아래 변 가운데가 물체가 바닥에 닿는 점이라고 보고, 그 화소의 광선이 바닥 평면과 만나는 곳을 구한다.
// 물체 중심은 그 점에서 광선 방향으로 반 두께(bbox 폭 → 미터) 더 간 곳, 높이는 bbox 높이로 가늠한다. 카메라가 낮아(약 7 cm)
// 거리 오차가 커서 1.5 m 밖은 믿지 않는다.
std::optional<srf::msgs::Vector3> Vlm::locate_on_ground(const srf::msgs::Image& color, const std::array<double, 4>& bbox,
                                                        bool half_width) {
  constexpr double kPi = 3.14159265358979323846;
  if (color.width == 0 || color.height == 0) return std::nullopt;
  const double cw = color.width, ch = color.height;
  const double fx = (cw * 0.5) / std::tan(camera_.color_hfov_deg * kPi / 360.0);
  const double x0 = bbox[0] / 1000.0 * cw, y0 = bbox[1] / 1000.0 * ch, x1 = bbox[2] / 1000.0 * cw, y1 = bbox[3] / 1000.0 * ch;
  const srf::msgs::Vector3 ray{((x0 + x1) * 0.5 - cw * 0.5) / fx, (y1 - ch * 0.5) / fx, 1.0};
  try {
    const auto transform = tf_buffer_.lookup_transform("base_link", camera_.color_frame,
                                                       color.header.stamp > 0.0 ? color.header.stamp - 0.05 : now());
    const auto origin = srf::tfmath::apply(transform.transform, srf::msgs::Vector3{0, 0, 0});
    const auto tip = srf::tfmath::apply(transform.transform, ray);
    const srf::msgs::Vector3 dir{tip.x - origin.x, tip.y - origin.y, tip.z - origin.z};
    if (dir.z > -1e-3) return std::nullopt;  // 광선이 수평선 위를 본다
    const double t = (camera_.floor_z - origin.z) / dir.z;
    const double along = t * std::sqrt(1.0 + ray.x * ray.x + ray.y * ray.y);  // 카메라에서 바닥점까지 거리
    srf::msgs::Vector3 point{origin.x + t * dir.x, origin.y + t * dir.y, camera_.floor_z};
    const double reach = std::hypot(point.x - origin.x, point.y - origin.y);
    if (reach > 1.5 || reach < 0.05) {
      logger().info("Vlm: 바닥 투영 거리 %.2f m — 믿을 수 있는 범위(0.05~1.5 m) 밖", reach);
      return std::nullopt;
    }
    const double width = (x1 - x0) * along / fx, height = (y1 - y0) * along / fx;
    const double half = half_width ? std::clamp(width * 0.5, 0.01, 0.06) : 0.0;
    point.x += half * (point.x - origin.x) / reach;
    point.y += half * (point.y - origin.y) / reach;
    point.z = camera_.floor_z + std::clamp(height * 0.5, 0.015, 0.09);
    return point;
  } catch (const std::exception& exception) {
    logger().warn("Vlm: TF base_link<-%s 없음: %s", camera_.color_frame.c_str(), exception.what());
    return std::nullopt;
  }
}

std::optional<srf::msgs::Vector3> Vlm::locate_by_scan(const srf::msgs::Image& color, const std::array<double, 4>& bbox,
                                                      const std::vector<std::pair<double, double>>& points) {
  constexpr double kPi = 3.14159265358979323846;
  if (color.width == 0 || points.empty()) return std::nullopt;
  const double cw = color.width;
  const double fx = (cw * 0.5) / std::tan(camera_.color_hfov_deg * kPi / 360.0);
  // 가장자리는 배경이 섞인다 → bbox 가운데 70 % 폭만
  const double x0 = bbox[0] / 1000.0 * cw, x1 = bbox[2] / 1000.0 * cw, inset = (x1 - x0) * 0.15;
  try {
    const auto transform = tf_buffer_.lookup_transform("base_link", camera_.color_frame,
                                                       color.header.stamp > 0.0 ? color.header.stamp - 0.05 : now());
    const auto origin = srf::tfmath::apply(transform.transform, srf::msgs::Vector3{0, 0, 0});
    const auto bearing = [&](double px) {
      const auto tip = srf::tfmath::apply(transform.transform, srf::msgs::Vector3{(px - cw * 0.5) / fx, 0.0, 1.0});
      return std::atan2(tip.y - origin.y, tip.x - origin.x);
    };
    const double a0 = bearing(x1 - inset), a1 = bearing(x0 + inset);  // 화면 오른쪽 = 로봇 오른쪽(음의 각)
    const double lo = std::min(a0, a1), hi = std::max(a0, a1);
    std::vector<double> ranges;
    for (const auto& [x, y] : points) {
      const double a = std::atan2(y - origin.y, x - origin.x), r = std::hypot(x - origin.x, y - origin.y);
      if (a >= lo && a <= hi && r > 0.1 && r < 4.0) ranges.push_back(r);
    }
    if (ranges.size() < 2) return std::nullopt;
    std::sort(ranges.begin(), ranges.end());
    const double r = ranges[ranges.size() / 4] + 0.05;  // 앞면 (가까운 쪽 1/4) + 반 두께쯤
    const double a = 0.5 * (lo + hi);
    return srf::msgs::Vector3{origin.x + r * std::cos(a), origin.y + r * std::sin(a), camera_.floor_z + 0.10};
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

bool Vlm::depth_mm_ok(const srf::msgs::Image& depth) const { return depth.encoding == "16UC1" && depth.width > 0 && depth.height > 0; }

// blob=false: 솟은 덩어리 찾기를 건너뛰고 bbox 가운데 깊이만 쓴다 (매트처럼 평평한 것). half_width=false: 앞면 → 중심 보정을 뺀다 (매트)
std::optional<srf::msgs::Vector3> Vlm::locate(const srf::msgs::Image& color, const std::array<double, 4>& bbox, bool blob,
                                              bool half_width) {
  if (camera_.ground_plane) return locate_on_ground(color, bbox, half_width);
  return locate_depth(color, bbox, blob, half_width, camera_.color_frame, camera_.color_hfov_deg);
}

// RealSense color + depth 로 3D (frame·hfov: 그 color 영상의 카메라 — Pi 가 주 카메라일 때도 손목 RealSense 로 쓴다)
std::optional<srf::msgs::Vector3> Vlm::locate_depth(const srf::msgs::Image& color, const std::array<double, 4>& bbox, bool blob,
                                                    bool half_width, const std::string& frame, double color_hfov_deg) {
  constexpr double kPi = 3.14159265358979323846;
  srf::msgs::Image depth;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!depth_seen_) return std::nullopt;
    depth = depth_;
  }
  const int dw = static_cast<int>(depth.width), dh = static_cast<int>(depth.height);
  if (depth.encoding != "16UC1" || dw <= 0 || dh <= 0 || color.width == 0 || color.height == 0) return std::nullopt;
  const int step = depth.step > 0 ? static_cast<int>(depth.step) : dw * 2;
  const double cw = color.width, ch = color.height;
  const double c_fx = (cw * 0.5) / std::tan(color_hfov_deg * kPi / 360.0);
  const double d_fx = (dw * 0.5) / std::tan(camera_.depth_hfov_deg * kPi / 360.0);
  const double d_fy = (dh * 0.5) / std::tan(camera_.depth_vfov_deg * kPi / 360.0);
  // 1) 깊이에서 bbox 가 가리키는 덩어리를 잡는다 (VLM bbox 는 위치가 부정확하다). 못 잡으면 2) 아래 bbox 안 깊이로.
  if (blob && depth_mm_ok(depth)) {
    std::array<int, 4> box{};  // bbox(0~1000, color) → 깊이 화소: color 광선을 깊이 화소로
    const double bx[2] = {bbox[0] / 1000.0 * cw, bbox[2] / 1000.0 * cw}, by[2] = {bbox[1] / 1000.0 * ch, bbox[3] / 1000.0 * ch};
    for (int k = 0; k < 2; ++k) {
      box[static_cast<std::size_t>(2 * k)] = static_cast<int>(dw * 0.5 + d_fx * (bx[k] - cw * 0.5) / c_fx);
      box[static_cast<std::size_t>(2 * k + 1)] = static_cast<int>(dh * 0.5 + d_fy * (by[k] - ch * 0.5) / c_fx);
    }
    box = {std::clamp(box[0], 0, dw - 1), std::clamp(box[1], 0, dh - 1), std::clamp(box[2], 1, dw), std::clamp(box[3], 1, dh)};
    try {
      const auto transform = tf_buffer_.lookup_transform("base_link", frame,
                                                         color.header.stamp > 0.0 ? color.header.stamp - 0.05 : now());
      std::vector<std::uint16_t> mm(static_cast<std::size_t>(dw) * static_cast<std::size_t>(dh));
      const std::size_t stride = static_cast<std::size_t>(step);
      for (int y = 0; y < dh; ++y) {
        for (int x = 0; x < dw; ++x) {
          const std::size_t at = static_cast<std::size_t>(y) * stride + static_cast<std::size_t>(x) * 2;
          mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(dw) + static_cast<std::size_t>(x)] =
              static_cast<std::uint16_t>(depth.data[at] | (depth.data[at + 1] << 8));
        }
      }
      DepthCamera dc;
      dc.fx = d_fx;
      dc.fy = d_fy;
      dc.cx = dw * 0.5;
      dc.cy = dh * 0.5;
      dc.width = dw;
      dc.height = dh;
      FindStats stats;
      if (const auto found = find_object(mm, dc, transform.transform, box, -0.010, 0.035, &stats)) return found->center;
      logger().info("Vlm: 깊이에서 물체 덩어리를 못 찾음 box=[%d,%d,%d,%d] 창 %d 화소 · 깊이 있음 %d · 솟은 점 %d · 덩어리 %d (최대 %d 화소, bbox 안 %d) · 높이 %.2f~%.2f m",
                    box[0], box[1], box[2], box[3], stats.window_pixels, stats.valid, stats.solid, stats.blobs, stats.best_size,
                    stats.best_inside, stats.min_z, stats.max_z);
    } catch (const std::exception& exception) {
      logger().warn("Vlm: TF base_link<-%s 없음: %s", frame.c_str(), exception.what());
    }
  }
  // bbox 가운데 60% 의 깊이를 모아 가까운 면(20 백분위)을 물체 앞면으로 본다
  const double x0 = bbox[0] / 1000.0 * cw, y0 = bbox[1] / 1000.0 * ch, x1 = bbox[2] / 1000.0 * cw, y1 = bbox[3] / 1000.0 * ch;
  const double mx = (x1 - x0) * 0.2, my = (y1 - y0) * 0.2;
  std::vector<double> depths;
  for (double y = y0 + my; y <= y1 - my; y += 1.0) {
    for (double x = x0 + mx; x <= x1 - mx; x += 1.0) {
      const double tx = (x - cw * 0.5) / c_fx, ty = (y - ch * 0.5) / c_fx;  // color 광선 → depth 픽셀
      const int du = static_cast<int>(dw * 0.5 + d_fx * tx), dv = static_cast<int>(dh * 0.5 + d_fy * ty);
      if (du < 0 || du >= dw || dv < 0 || dv >= dh) continue;
      const std::size_t at = static_cast<std::size_t>(dv) * static_cast<std::size_t>(step) + static_cast<std::size_t>(du) * 2;
      const double meters = (depth.data[at] | (depth.data[at + 1] << 8)) / 1000.0;
      if (meters > 0.10 && meters < 2.5) depths.push_back(meters);
    }
  }
  if (depths.size() < 5) {
    logger().info("Vlm: bbox [%.0f,%.0f,%.0f,%.0f] 안에 쓸 깊이가 %zu 개뿐 (0.10~2.5 m)", bbox[0], bbox[1], bbox[2], bbox[3], depths.size());
    return std::nullopt;
  }
  std::sort(depths.begin(), depths.end());
  const double surface = depths[depths.size() / 5];
  const double width = (x1 - x0) * surface / c_fx;
  const double z = surface + (half_width ? width * 0.5 : 0.0);  // 앞면 → 중심 (원기둥·상자 반 두께)
  const double u = (x0 + x1) * 0.5, v = (y0 + y1) * 0.5;
  srf::msgs::Vector3 point{(u - cw * 0.5) * z / c_fx, (v - ch * 0.5) * z / c_fx, z};
  try {
    const auto transform = tf_buffer_.lookup_transform("base_link", frame,
                                                       color.header.stamp > 0.0 ? color.header.stamp - 0.05 : now());
    return srf::tfmath::apply(transform.transform, point);
  } catch (const std::exception& exception) {
    logger().warn("Vlm: TF base_link<-%s 없음: %s", frame.c_str(), exception.what());
    return std::nullopt;
  }
}

// 관측: 가까운 마커 · 쥔 것 · 바구니 채움 · 화면 안 마커 (step 정책 입력, ai/step_policy.hpp)
srf::Json Vlm::observation(const srf::msgs::Image& image) {
  srf::msgs::MapMarkers markers;
  std::string truth;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
    truth = truth_;
  }
  srf::Json out = srf::Json::object();
  out["near"] = "";
  try {
    const auto t = tf_buffer_.lookup_transform("map", "base_footprint", std::nullopt, 0.2);
    double best = 0.35;  // 이보다 멀면 "어느 마커 앞도 아니다"
    for (const auto& m : markers.markers) {
      if (m.kind == "dynamic") continue;  // 본 물체(seen_*)는 "어디 앞"이 아니다 — 학습 때 못 본 값이라 모델이 빈 답을 낸다
      const double d = std::hypot(m.pose.position.x - t.transform.translation.x, m.pose.position.y - t.transform.translation.y);
      if (d < best) {
        best = d;
        out["near"] = m.name;
      }
    }
  } catch (const std::exception&) {
  }
  srf::Json bins = srf::Json::object();
  for (const char* bin : {"bin_can", "bin_pet", "bin_paper"}) {
    if (const auto* m = srf::nodes::find_marker(markers, bin)) {
      bins[bin]["capacity"] = static_cast<std::int64_t>(srf::nodes::marker_property_number(m->properties, "capacity").value_or(5));
    }
  }
  // 시뮬레이터 진실이 있으면 쥔 것·바구니 채움은 그것으로 (실기는 이력으로 추정한다 — ai::holding_of · bins_of)
  if (const auto doc = srf::Json::parse(truth); doc && doc->is_object()) {
    std::string held;
    for (const auto& item : (*doc)["items"].as_array()) {
      if (item["state"].as_string() == "held") held = item["category"].as_string();
    }
    out["holding"] = held;
    for (const auto& b : (*doc)["bins"].as_array()) {
      const std::string bin = "bin_" + b["bin"].as_string();
      bins[bin]["capacity"] = b["capacity"].as_int(5);
      bins[bin]["count"] = b["count"].as_int();
    }
  }
  out["bins"] = bins;
  out["explore"] = true;  // 실제 로봇은 제자리에서 돌며 찾을 수 있다 (규칙 정책이 turn 을 쓴다. 프롬프트에는 들어가지 않는다)
  (void)image;  // 화면 마커 맥락은 ask() 가 질문 앞에 붙인다
  return out;
}

// Pi 가 주 카메라일 때 손목 RealSense 영상의 집을 물체 (깊이로 3D). 가까이 붙으면 낮은 Pi 화면 아래로 빠지는 것을 손목 카메라가 본다
srf::Json Vlm::wrist_objects() {
  srf::Json out = srf::Json::array();
  std::optional<srf::msgs::Image> image;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (extra_seen_) image = extra_image_;
  }
  if (!camera_.ground_plane || !image || camera_.extra_frame.empty()) return out;
  const auto answer = ask_detector(*image);
  if (!answer) return out;
  const srf::Json reply = srf::Json::parse(*answer).value_or(srf::Json());
  for (const auto& item : reply.as_array()) {
    const std::string category = item["category"].as_string();
    const auto& box = item["bbox"].as_array();
    if ((category != "can" && category != "pet" && category != "paper") || box.size() != 4) continue;
    const auto base = locate_depth(*image, {box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()}, true, true,
                                   camera_.extra_frame, camera_.extra_hfov_deg);
    if (!base) continue;
    srf::Json object = srf::Json::object();
    object["category"] = category;
    object["label"] = item["label"].as_string();
    object["bbox"] = item["bbox"];
    object["camera"] = camera_.extra_name;
    object["base_xyz"].push(base->x);
    object["base_xyz"].push(base->y);
    object["base_xyz"].push(base->z);
    out.push(std::move(object));
  }
  return out;
}

// 이번 영상에 집을 물체가 없으면 지도에 기억된 물체 (object_marker 의 seen_*: 여러 번 본 것을 합친 위치) 를 넣는다.
// 검출은 같은 장면에서도 됐다 안 됐다 한다: 한 번 안 보였다고 떠나지 않고 그 자리로 다가가 (가까우면 손목 카메라로) 다시 본다.
srf::Json Vlm::with_memory(srf::Json objects) {
  for (const auto& o : objects.as_array()) {
    const std::string c = o["category"].as_string();
    if (c == "can" || c == "pet" || c == "paper") return objects;
  }
  srf::msgs::MapMarkers markers;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    markers = markers_;
  }
  try {
    const auto t = tf_buffer_.lookup_transform("base_link", "map", now());
    for (const auto& m : markers.markers) {
      const std::string category = srf::nodes::marker_property(m.properties, "category").value_or("");
      if (m.kind != "dynamic" || (category != "can" && category != "pet" && category != "paper")) continue;
      const auto p = srf::tfmath::apply(t.transform, m.pose.position);
      if (std::hypot(p.x, p.y) > 2.5) continue;
      srf::Json object = srf::Json::object();
      object["category"] = category;
      object["label"] = m.name;
      object["bbox"] = srf::Json::parse("[0,0,0,0]").value_or(srf::Json());
      object["camera"] = "map";  // 영상이 아니라 기억: 방향·거리만 쓴다 (손목 기울이기·집기에는 안 쓴다)
      object["base_xyz"].push(p.x);
      object["base_xyz"].push(p.y);
      object["base_xyz"].push(p.z);
      objects.push(std::move(object));
    }
  } catch (const std::exception&) {
  }
  return objects;
}

// 물체마다 손목 카메라가 그 물체를 화면 세로 가운데에 두려면 손목을 몇 도 숙여야 하나 (+ = 아래). 다가갈수록 커진다 → 점점 내려다본다
void Vlm::aim_wrist(srf::Json& objects) {
  if (camera_.extra_frame.empty() || !camera_.ground_plane) return;
  try {
    const auto t = tf_buffer_.lookup_transform(camera_.extra_frame, "base_link", now());
    srf::Json out = srf::Json::array();
    for (srf::Json o : objects.as_array()) {
      const auto& b = static_cast<const srf::Json&>(o)["base_xyz"].as_array();
      if (b.size() == 3) {
        const auto p = srf::tfmath::apply(t.transform, srf::msgs::Vector3{b[0].as_double(), b[1].as_double(), b[2].as_double()});
        if (p.z > 0.05) o["wrist_tilt_deg"] = std::atan2(p.y, p.z) * 180.0 / 3.14159265358979323846;  // optical: y 아래, z 앞 (뒤면 없음)
      }
      out.push(std::move(o));
    }
    objects = std::move(out);
  } catch (const std::exception&) {
  }
}

srf::msgs::String Vlm::handle_step(const srf::msgs::String& request) {
  const srf::Json goal = srf::Json::parse(request.data).value_or(srf::Json::object());
  const srf::Json& task = goal["task"];
  const srf::Json history = goal["history"].is_array() ? goal["history"] : srf::Json::array();
  srf::Json out = srf::Json::object();
  const auto image = latest_image();
  if (!image) {
    out["ok"] = false;
    out["error"] = "카메라 프레임이 없다";
    return srf::msgs::String{out.dump()};
  }
  srf::Json obs = observation(*image);
  srf::Json steps;
  std::string source = "rule";
  if (step_policy_.value() == "model") {
    std::string error;
    const auto answer = ask(*image, ai::step_prompt(task, history, obs), error);
    if (answer) {
      out["answer"] = *answer;
      if (auto parsed = ai::parse_steps(*answer, error)) {
        if (const auto bad = ai::inconsistent(parsed->as_array().front(), history, obs)) {
          error = "모델 답이 상태와 맞지 않는다: " + *bad;  // → 아래에서 규칙으로 대신한다
        } else {
          steps = *parsed;
          source = "model";
          // 모델은 "무슨 step 인가"를 고르고, 물체 위치는 검출기가 안다: 모델이 pick 이면 bbox 를 검출 결과로 바로잡고,
          // 보이는 물체가 있는데 wait(look_again) 만 반복하면 (모델이 bbox 를 못 내서 망설인다) 규칙의 선택으로 대신한다.
          const std::string first = steps.as_array().front()["step"].as_string();
          const std::string first_reason = steps.as_array().front()["reason"].as_string();
          const bool looking = (first == "wait" && first_reason == "look_again") || (first == "done" && first_reason == "absent");
          if (first == "pick" || looking) {  // looking: 모델이 망설이거나 "없다"고 한 경우 — 검출기가 본 것으로 다시 정한다
            const srf::Json seen = detect(*image, false);
            if (!seen.contains("error")) {
              srf::Json with_objects = obs;
              with_objects["objects"] = seen["objects"];
              if (srf::Json wrist = wrist_objects(); !wrist.as_array().empty()) with_objects["objects"] = std::move(wrist);  // 가까이는 손목 카메라
              with_objects["objects"] = with_memory(with_objects["objects"]);
              aim_wrist(with_objects["objects"]);
              const srf::Json by_rule = ai::rule_steps(task, history, with_objects);
              const std::string rule_first = by_rule.as_array().front()["step"].as_string();
              if (first == "pick" && rule_first == "pick") {
                steps = by_rule;
                source = "model+detector";
              } else if (first == "pick") {
                // 모델은 집으라는데 검출기 기준으로는 집을 물체가 없다 (보이는 것이 전부 이미 회수통 안이거나 대상이 아니다):
                // 모델의 pick 을 그대로 실행하면 통에 넣은 물체를 다시 집는다. 규칙 (in_bin 을 아는 쪽) 의 답으로 대신한다.
                steps = by_rule;
                source = "rule(model pick 거부)";
              } else if (looking && rule_first != "wait" && !(first == "done" && rule_first == "done")) {
                steps = by_rule;
                source = "rule(detector)";
              }
              obs = with_objects;
            }
          }
        }
      }
    }
    if (steps.is_null()) {
      out["model_error"] = error;
      source = "rule_fallback";
    }
  }
  if (steps.is_null()) {
    // 규칙: 물체 고르기는 detect 로 (같은 영상 → 같은 bbox 로 3D)
    srf::Json seen = detect(*image, false);
    if (seen.contains("error")) {  // 못 본 것을 "없다"로 바꾸지 않는다
      out["ok"] = false;
      out["error"] = "vlm/detect: " + seen["error"].as_string();
      return srf::msgs::String{out.dump()};
    }
    obs["objects"] = seen["objects"];
    if (srf::Json wrist = wrist_objects(); !wrist.as_array().empty()) obs["objects"] = std::move(wrist);  // 가까이는 손목 카메라
    obs["objects"] = with_memory(obs["objects"]);
    aim_wrist(obs["objects"]);
    steps = ai::rule_steps(task, history, obs);
  }
  // 첫 step 이 pick 이면 bbox 안 깊이 → base_link 3D
  srf::Json fixed = srf::Json::array();
  for (std::size_t i = 0; i < steps.as_array().size(); ++i) {
    srf::Json s = steps.as_array()[i];
    const srf::Json& readonly = s;  // 읽기만: 비-const operator[] 는 없는 키를 null 로 만든다 ("bbox": null)
    const auto& box = readonly["bbox"].as_array();
    if (i == 0 && s["step"].as_string() == "pick" && box.size() == 4) {
      bool from_wrist = false;  // 손목 카메라에서 고른 물체면 bbox 가 그 영상 기준이다: 이미 구한 3D 를 쓴다
      for (const auto& o : obs["objects"].as_array()) {
        if (!from_wrist && o.contains("camera") && o["camera"].as_string() != "map" && o["bbox"].dump() == readonly["bbox"].dump() && o["base_xyz"].as_array().size() == 3) {
          s["target_xyz"] = o["base_xyz"];
          from_wrist = true;
        }
      }
      if (from_wrist) {
        fixed.push(std::move(s));
        continue;
      }
      if (const auto point = locate(*image, {box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()})) {
        s["target_xyz"].push(point->x);
        s["target_xyz"].push(point->y);
        s["target_xyz"].push(point->z);
      }
    }
    fixed.push(std::move(s));
  }
  out["ok"] = true;
  out["source"] = source;
  out["steps"] = fixed;
  out["observation"] = obs;
  status("step", out);
  return srf::msgs::String{out.dump()};
}

srf::msgs::String Vlm::handle_detect(const srf::msgs::String&) {
  const auto image = latest_image();
  if (!image) return srf::msgs::String{R"({"objects":[],"error":"카메라 프레임이 없다"})"};
  return srf::msgs::String{detect(*image).dump()};
}

// 가장 최근 스캔의 맺힌 점들을 base_link 의 (x, y) 로. 스캔이나 TF 가 없으면 빈 목록
std::vector<std::pair<double, double>> Vlm::scan_points_in_base() {
  srf::msgs::LaserScan scan;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!scan_seen_) return {};
    scan = scan_;
  }
  std::vector<std::pair<double, double>> points;
  try {
    const auto t = tf_buffer_.lookup_transform("base_link", scan.header.frame_id, std::nullopt, 0.05);
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
      const double r = scan.ranges[i];
      if (!std::isfinite(r) || r < scan.range_min || r > scan.range_max) continue;
      const double a = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
      const auto p = srf::tfmath::apply(t.transform, srf::msgs::Vector3{r * std::cos(a), r * std::sin(a), 0.0});
      points.emplace_back(p.x, p.y);
    }
  } catch (const std::exception&) {
    return {};
  }
  return points;
}

bool Vlm::scan_hit_near(const std::vector<std::pair<double, double>>& points, double x, double y) {
  constexpr double kMatch = 0.12;  // Pi 바닥 투영 위치가 수 cm 틀리고, 라이다는 물체 앞면에 맺힌다
  return std::any_of(points.begin(), points.end(), [&](const auto& p) { return std::hypot(p.first - x, p.second - y) <= kMatch; });
}

// 어느 회수통 (map_markers 의 bin_*, drop) 이든 그 영역 안에 있나. 이미 분리수거된 물체라 다시 집으면 안 된다.
// 통 영역 = 마커 크기 (scale 의 x·y) 의 반 + 여유 (Pi 바닥 투영 위치가 수 cm 틀린다). 마커 크기를 모르면 통 중심 12 cm 안.
bool Vlm::in_any_bin(double map_x, double map_y) {
  constexpr double kMargin = 0.06;
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& m : markers_.markers) {
    if (m.kind != "drop") continue;
    const double yaw = std::atan2(2.0 * (m.pose.orientation.w * m.pose.orientation.z + m.pose.orientation.x * m.pose.orientation.y),
                                  1.0 - 2.0 * (m.pose.orientation.y * m.pose.orientation.y + m.pose.orientation.z * m.pose.orientation.z));
    const double dx = map_x - m.pose.position.x, dy = map_y - m.pose.position.y;
    const double lx = std::cos(yaw) * dx + std::sin(yaw) * dy, ly = -std::sin(yaw) * dx + std::cos(yaw) * dy;  // 통 좌표
    const double hx = (m.scale.x > 0.0 ? m.scale.x / 2.0 : 0.06) + kMargin, hy = (m.scale.y > 0.0 ? m.scale.y / 2.0 : 0.06) + kMargin;
    if (std::abs(lx) <= hx && std::abs(ly) <= hy) return true;
  }
  return false;
}

srf::Json Vlm::detect(const srf::msgs::Image& image, bool with_fixtures) {
  // ml/vlm/vqa.py 의 detect 문장과 같게
  const std::string question = "List every object you can see on the work mat in JSON.";
  std::string error;
  srf::Json out = srf::Json::object();
  out["objects"] = srf::Json::array();
  const auto answer = ask_detect(image, question, error);
  if (!answer) {
    out["error"] = error;
    return out;
  }
  out["answer"] = *answer;
  const srf::Json reply = srf::Json::parse(*answer).value_or(srf::Json());
  if (!reply.is_array()) {
    out["error"] = "답이 JSON 목록이 아니다";
    return out;
  }
  int dropped = 0;
  const auto scan_points = scan_points_in_base();
  for (const auto& item : reply.as_array()) {
    const auto& box = item["bbox"].as_array();
    if (box.size() != 4 || !(box[2].as_double() > box[0].as_double()) || !(box[3].as_double() > box[1].as_double())) continue;
    srf::Json object = srf::Json::object();
    object["category"] = item["category"].as_string("unknown");
    object["label"] = item["label"].as_string();
    object["bbox"] = item["bbox"];
    const std::array<double, 4> bbox{box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()};
    const std::string category = object["category"].as_string();
    // 상자·회수통은 라이다 높이까지 솟아 있다: Pi 바닥 투영(멀수록 크게 틀린다) 대신 그 방향의 라이다 거리
    std::optional<srf::msgs::Vector3> base;
    if (camera_.ground_plane && (category == "obstacle" || category == "bin")) base = locate_by_scan(image, bbox, scan_points);
    if (!base) base = locate(image, bbox);
    if (!base) {
      ++dropped;  // 깊이로 확인 못 한 검출은 믿지 않는다
      continue;
    }
    {
      object["base_xyz"].push(base->x);
      object["base_xyz"].push(base->y);
      object["base_xyz"].push(base->z);
      try {
        const auto t = tf_buffer_.lookup_transform("map", "base_link",
                                                   image.header.stamp > 0.0 ? image.header.stamp - 0.05 : now());
        const auto map = srf::tfmath::apply(t.transform, *base);
        object["map_xyz"].push(map.x);
        object["map_xyz"].push(map.y);
        object["map_xyz"].push(map.z);
        object["in_bin"] = in_any_bin(map.x, map.y);  // 이미 통에 들어간 물체 (다시 집지 않는다)
      } catch (const std::exception&) {
        // map TF 가 아직 없다 (SLAM 시작 직후) — base_xyz 만
      }
      // 라이다가 이 물체 가까이에 맺혔나: 지도에 없는 장애물로 보여 내비게이션이 피해 다니는 물체 = 길을 막는 물체 (먼저 치운다).
      // 라이다 높이보다 낮은 (눕힌·찌그러진·종이팩) 물체는 안 걸려서 내비게이션이 그냥 지나간다.
      // shortcut: 정적 지도의 벽·상자와 구분하지 않는다 (물체는 벽에서 멀리 놓여 문제가 적다). 상자 옆 물체가 잘못 걸리면 지도와 비교하게.
      object["lidar"] = scan_hit_near(scan_points, base->x, base->y);
    }
    out["objects"].push(std::move(object));
  }
  out["dropped"] = dropped;
  if (with_fixtures && !out["objects"].as_array().empty()) {  // 관찰 주기 (5 s) 마다 한 줄: 어느 물체가 라이다에 걸렸고 통에서 얼마나 먼지
    std::string line;
    for (const auto& o : out["objects"].as_array()) {
      char piece[96];
      std::snprintf(piece, sizeof(piece), " %s(lidar=%d%s)", o["category"].as_string().c_str(), o["lidar"].as_bool(false) ? 1 : 0,
                    o["in_bin"].as_bool(false) ? " 통안" : "");
      line += piece;
    }
    logger().info("Vlm: 물체%s", line.c_str());
  }
  // 마커는 물체 검출만으로 바로 만든다 — 느린 fixtures(VLM 서버) 를 기다리지 않는다. fixtures 는 끝나는 대로 한 번 더 낸다.
  const auto emit = [&](bool with_fix) {
    srf::Json seen = srf::Json::object();
    seen["stamp"] = now();
    seen["image"] = camera_topic_;  // 이 bbox 가 그려진 영상 토픽 (viz 가 그 화면 위에 박스를 그린다)
    seen["objects"] = out["objects"];
    seen["dropped"] = dropped;
    if (with_fix) seen["fixtures"] = out["fixtures"];
    const srf::msgs::String seen_message{seen.dump()};
    publish<srf::msgs::String>("vlm/objects", seen_message, srf::QOS_LATCHED);
    std::lock_guard<std::mutex> lock(object_markers_mutex_);
    if (object_markers_call_.valid()) object_markers_call_.wait();  // 앞 호출이 끝난 뒤 (순서 유지)
    object_markers_call_ = std::async(std::launch::async, [this, seen_message] {
      try {
        (void)context().services().call<srf::msgs::String, srf::msgs::Bool>("object_marker/observe", seen_message);
      } catch (const std::exception&) {  // object_marker 가 없으면(다른 구성) 그냥 넘어간다
      }
    });
  };
  emit(false);
  if (with_fixtures) {
    out["fixtures"] = fixtures(image);
    emit(true);
  }
  return out;
}

// 바구니·매트 (ml/vlm/vqa.py 의 fixtures 과제와 같은 질문, 맥락은 항상 "none" — 지도 없이도 찾게 학습했다)
srf::Json Vlm::fixtures(const srf::msgs::Image& image) {
  srf::Json found = srf::Json::array();
  std::string error;
  const auto answer = ask(image, "List every bin and the work mat you can see in JSON.", error, "Map markers in view: none.");
  if (!answer) return found;
  const srf::Json reply = srf::Json::parse(*answer).value_or(srf::Json());
  if (!reply.is_array()) return found;
  std::set<std::string> seen_names;
  for (const auto& item : reply.as_array()) {
    const std::string name = item["name"].as_string();
    const auto& box = item["bbox"].as_array();
    if ((name != "bin_can" && name != "bin_pet" && name != "bin_paper") || !seen_names.insert(name).second) continue;
    if (box.size() != 4 || !(box[2].as_double() > box[0].as_double()) || !(box[3].as_double() > box[1].as_double())) continue;
    const std::array<double, 4> bbox{box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()};
    const auto base = locate(image, bbox, true, true);  // 바구니(낮은 상자)는 솟은 덩어리 → 없으면 앞면 깊이
    if (!base) continue;
    srf::Json fixture = srf::Json::object();
    fixture["name"] = name;
    fixture["bbox"] = item["bbox"];
    try {
      const auto t = tf_buffer_.lookup_transform("map", "base_link", image.header.stamp > 0.0 ? image.header.stamp - 0.05 : now());
      const auto map = srf::tfmath::apply(t.transform, *base);
      fixture["map_xyz"].push(map.x);
      fixture["map_xyz"].push(map.y);
      fixture["map_xyz"].push(map.z);
      fixture["robot_xy"].push(t.transform.translation.x);
      fixture["robot_xy"].push(t.transform.translation.y);
    } catch (const std::exception&) {
      continue;  // map TF 가 아직 없다
    }
    found.push(std::move(fixture));
  }
  return found;
}

}  // namespace srf_recycling_ws
