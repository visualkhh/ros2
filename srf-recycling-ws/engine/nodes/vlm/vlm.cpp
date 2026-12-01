#include "vlm.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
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
  // 학습한 step 모델이 생기기 전에는 rule (ml/vlm 에서 step 과제로 학습 → model)
  step_policy_ = declare_parameter<std::string>("step_policy", "rule",
                                                [](const std::string& v) { return v == "rule" || v == "model"; });
  observe_period_ = declare_parameter<double>("observe_period", 5.0, [](double v) { return v >= 0.0; });
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  camera_subscription_ = subscribe<srf::msgs::Image>(camera_topic_, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    image_ = m;
    image_seen_ = true;
  });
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
  observe_thread_ = std::thread([this] { observe_loop(); });
  logger().info("Vlm: ready action=vlm/step|detect policy=%s observe=%.1fs sidecar=%s", step_policy_.value().c_str(),
                observe_period_.value(), url_.c_str());
}

Vlm::~Vlm() {
  stop_.store(true);
  if (observe_thread_.joinable()) observe_thread_.join();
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

std::optional<std::string> Vlm::ask(const srf::msgs::Image& image, const std::string& question, std::string& error) {
  ++busy_;
  struct Done {
    std::atomic<int>& n;
    ~Done() { --n; }
  } done{busy_};
  const srf::http::Response response =
      srf::http::post_json(url_, query_body(image, context_for(image) + "\n" + question), timeout_s_);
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

std::optional<srf::msgs::Vector3> Vlm::locate(const srf::msgs::Image& color, const std::array<double, 4>& bbox) {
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
  const double c_fx = (cw * 0.5) / std::tan(camera_.color_hfov_deg * kPi / 360.0);
  const double d_fx = (dw * 0.5) / std::tan(camera_.depth_hfov_deg * kPi / 360.0);
  const double d_fy = (dh * 0.5) / std::tan(camera_.depth_vfov_deg * kPi / 360.0);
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
  if (depths.size() < 5) return std::nullopt;
  std::sort(depths.begin(), depths.end());
  const double surface = depths[depths.size() / 5];
  const double width = (x1 - x0) * surface / c_fx;
  const double z = surface + width * 0.5;  // 앞면 → 중심 (원기둥·상자 반 두께)
  const double u = (x0 + x1) * 0.5, v = (y0 + y1) * 0.5;
  srf::msgs::Vector3 point{(u - cw * 0.5) * z / c_fx, (v - ch * 0.5) * z / c_fx, z};
  try {
    const auto transform = tf_buffer_.lookup_transform("base_link", camera_.color_frame,
                                                       color.header.stamp > 0.0 ? color.header.stamp - 0.05 : now());
    return srf::tfmath::apply(transform.transform, point);
  } catch (const std::exception& exception) {
    logger().warn("Vlm: TF base_link<-%s 없음: %s", camera_.color_frame.c_str(), exception.what());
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
    for (const auto& b : (*doc)["cell"]["bins"].as_array()) {
      const std::string bin = "bin_" + b["bin"].as_string();
      bins[bin]["capacity"] = b["capacity"].as_int(5);
      bins[bin]["count"] = b["count"].as_int();
    }
  }
  out["bins"] = bins;
  (void)image;  // 화면 마커 맥락은 ask() 가 질문 앞에 붙인다
  return out;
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
        steps = *parsed;
        source = "model";
      }
    }
    if (steps.is_null()) {
      out["model_error"] = error;
      source = "rule_fallback";
    }
  }
  if (steps.is_null()) {
    // 규칙: 물체 고르기는 detect 로 (같은 영상 → 같은 bbox 로 3D)
    srf::Json seen = detect(*image);
    if (seen.contains("error")) {  // 못 본 것을 "없다"로 바꾸지 않는다
      out["ok"] = false;
      out["error"] = "vlm/detect: " + seen["error"].as_string();
      return srf::msgs::String{out.dump()};
    }
    obs["objects"] = seen["objects"];
    steps = ai::rule_steps(task, history, obs);
  }
  // 첫 step 이 pick 이면 bbox 안 깊이 → base_link 3D
  srf::Json fixed = srf::Json::array();
  for (std::size_t i = 0; i < steps.as_array().size(); ++i) {
    srf::Json s = steps.as_array()[i];
    const auto& box = s["bbox"].as_array();
    if (i == 0 && s["step"].as_string() == "pick" && box.size() == 4) {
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

srf::Json Vlm::detect(const srf::msgs::Image& image) {
  // ml/vlm/vqa.py 의 detect 문장과 같게
  const std::string question = "List every object you can see on the work mat in JSON.";
  std::string error;
  srf::Json out = srf::Json::object();
  out["objects"] = srf::Json::array();
  const auto answer = ask(image, question, error);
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
  for (const auto& item : reply.as_array()) {
    const auto& box = item["bbox"].as_array();
    if (box.size() != 4 || !(box[2].as_double() > box[0].as_double()) || !(box[3].as_double() > box[1].as_double())) continue;
    srf::Json object = srf::Json::object();
    object["category"] = item["category"].as_string("unknown");
    object["label"] = item["label"].as_string();
    object["bbox"] = item["bbox"];
    const std::array<double, 4> bbox{box[0].as_double(), box[1].as_double(), box[2].as_double(), box[3].as_double()};
    const auto base = locate(image, bbox);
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
      } catch (const std::exception&) {
        // map TF 가 아직 없다 (SLAM 시작 직후) — base_xyz 만
      }
    }
    out["objects"].push(std::move(object));
  }
  out["dropped"] = dropped;
  srf::Json seen = srf::Json::object();
  seen["stamp"] = now();
  seen["objects"] = out["objects"];
  seen["dropped"] = dropped;
  publish<srf::msgs::String>("vlm/objects", srf::msgs::String{seen.dump()}, srf::QOS_LATCHED);
  return out;
}

}  // namespace srf_recycling_ws
