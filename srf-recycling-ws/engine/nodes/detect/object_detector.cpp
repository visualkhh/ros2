#include "object_detector.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <map>
#include <sstream>
#include <random>
#include <thread>
#include <tuple>
#include <utility>

#include "srf/nodes/map/map_marker.hpp"
#include "srf/qos.hpp"
#include "srf/util/http.hpp"
#include "srf/util/json.hpp"
#include "nodes/model_config.hpp"
#include "nodes/server_health.hpp"
#include <set>

namespace srf_recycling_ws {

namespace {

constexpr double kDeg = 3.14159265358979323846 / 180.0;
constexpr double kItemRadius = 0.033;  // 물품: 깊이 보이는 면 → 중심
constexpr double kStandingTopM = 0.08;       // 윗면이 이보다 높으면 서 있다 (mission pick.standing_top_m 과 같은 값)
constexpr double kLyingElongation = 1.6;     // depth 발자국 긴/짧은 축 비가 이만큼이면 긴 축을 믿는다 (pick.lying_elongation)
constexpr double kAngleConfidenceMin = 0.5;  // 검출 화면 각도를 믿는 신뢰도 (pick.angle_confidence_min)
constexpr double kItemMaxSize = 0.25;  // 물품 실제 크기 위 끝 (m) — 넘으면 박스를 잘못 본 것

srf::Json numbers(std::initializer_list<double> values, int digits) {
  const double scale = std::pow(10.0, digits);
  srf::Json out = srf::Json::array();
  for (const double v : values) out.push(std::round(v * scale) / scale);
  return out;
}

srf::Json box_json(const std::array<double, 4>& b) { return numbers({b[0], b[1], b[2], b[3]}, 0); }

}  // namespace

ObjectDetector::ObjectDetector(srf::Context& context, Options options)
    : Node(context, "object_detector"), options_(std::move(options)), gripper_mask_(options_.gripper_mask_path) {
  tf_listener_ = std::make_unique<srf::TransformListener>(tf_buffer_, *this);
  // 쓸 서버 · 모델: model.json 이 있으면 그것 (viz 에서 고른 것 — 다시 켜도 그대로. 서버에 기본 모델이 없다 — 주소 끝 /detect/<모델>)
  default_base_ = server_base(options_.detect_url);
  {
    const auto chosen = configured_value("detector", "url");
    const std::string base = chosen.empty() ? default_base_ : server_base(chosen);
    if (const auto model = configured_model("detector"); !model.empty()) options_.detect_url = base + "/detect/" + model;
    else if (!chosen.empty()) options_.detect_url = base + "/detect";
  }
  const auto load_ignore = [this](const std::string& path, const char* camera) {
    detector::DetectIgnore d;
    if (path.empty()) return d;
    std::ifstream in(path);
    std::stringstream text;
    text << in.rdbuf();
    if (const auto json = in ? srf::Json::parse(text.str()) : std::nullopt) {
      d = detector::DetectIgnore::from_file(*json);
      logger().info("ObjectDetector: 거르기 %s %s — 클래스 %zu 개, default 넓이 %.0f, 마스크 덮임 %.2f", camera, path.c_str(), d.classes.size(), d.fallback.min_area, d.mask_cover);
    } else {
      logger().warn("ObjectDetector: 거르기 %s %s 를 못 읽었다 — 넓이로 거르지 않는다", camera, path.c_str());
    }
    return d;
  };
  ignore_realsense_ = load_ignore(options_.ignore_path_realsense, "realsense");
  const auto keep = [this](srf::msgs::Image& slot, bool& seen) {
    return [this, &slot, &seen](const srf::msgs::Image& m) {
      std::lock_guard<std::mutex> lock(mutex_);
      slot = m;
      seen = true;
    };
  };
  lock_subscription_ = subscribe<srf::msgs::String>("object_detector/lock", [this](const srf::msgs::String& m) {
    set_lock(m.data.empty() ? std::nullopt : std::optional<std::string>(m.data));
  });
  map_subscription_ = subscribe<srf::msgs::OccupancyGrid>("map", [this](const srf::msgs::OccupancyGrid& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    map_ = m;
  }, srf::QOS_LATCHED);
  markers_subscription_ = subscribe<srf::msgs::MapMarkers>("map_markers", [this](const srf::msgs::MapMarkers& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    markers_ = m;
  }, srf::QOS_LATCHED);
  color_subscription_ = subscribe<srf::msgs::Image>(options_.color_topic, keep(color_, color_seen_));
  depth_subscription_ = subscribe<srf::msgs::Image>(options_.depth_topic, [this](const srf::msgs::Image& m) {
    std::lock_guard<std::mutex> lock(mutex_);
    depths_.push_back(m);
    if (depths_.size() > 12) depths_.pop_front();  // ~0.4 s (30 장/s)
    depth_seen_ = true;
  });
  create_service<srf::msgs::TriggerRequest, srf::msgs::TriggerResponse>("object_detector/watch", [this](const srf::msgs::TriggerRequest&) {
    const bool on = !watching_.load();  // 토글
    set_watch(on);
    return srf::msgs::TriggerResponse{true, on ? "검출 보기 켬" : "검출 보기 끔"};
  });
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_watch", [this](const srf::msgs::SetBoolRequest& r) {
    set_watch(r.data);
    return srf::msgs::SetBoolResponse{true, r.data ? "검출 보기 켬" : "검출 보기 끔"};
  });
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_shape_watch", [this](const srf::msgs::SetBoolRequest& r) {
    set_shape_watch(r.data);
    return srf::msgs::SetBoolResponse{true, r.data ? "형태 감지 켬" : "형태 감지 끔"};
  });
  // 형태 마커에 종류 적기 (미션이 접근해서 검출기에 여러 번 물어 정한다): {"name": "shape_3", "class": "can"} — class "" 이면 지운다
  // 형태 마커 새로 재기 (미션이 팔로 밀거나 휘저어 물체가 움직였다): {"name": "shape_3"} — 모은 점을 비우고 지금 보이는 깊이로 다시 쌓는다 (이름은 그대로)
  //   안 비우면 예전 자리의 점과 섞여 가운데가 5.7 cm 어긋났고 그 자리를 쥐어 빈손이었다 (seed 42, 2026-12-13)
  // 형태 마커 lock on (미션이 다가가는 대상): {"name": "shape_3"} — 그 마커를 진한 색 · locked 로 낸다. name "" 이면 푼다
  // 바닥 평면 맞춤 켜고 끄기 (viz RealSense 패널 — 전후 비교, 사용자 2026-12-14). 끄면 모델 카메라 자세 그대로. 설정 파일 (floor_fit) 값을 덮는다
  create_service<srf::msgs::SetBoolRequest, srf::msgs::SetBoolResponse>("object_detector/set_floor_fit", [this](const srf::msgs::SetBoolRequest& r) {
    floor_fit_override_ = r.data ? 1 : 0;
    logger().info("ObjectDetector: [바닥 맞춤] %s (viz)", r.data ? "켬" : "끔");
    return srf::msgs::SetBoolResponse{true, r.data ? "바닥 맞춤 켬" : "바닥 맞춤 끔"};
  });
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_lock", [this](const srf::msgs::String& r) {
    const auto j = srf::Json::parse(r.data).value_or(srf::Json::object());
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    shape_lock_ = j["name"].as_string();
    return srf::msgs::String{"{\"ok\":true}"};
  });
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/shape_reset", [this](const srf::msgs::String& r) {
    const auto j = srf::Json::parse(r.data).value_or(srf::Json::object());
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    shape_reset_.insert(j["name"].as_string());
    return srf::msgs::String{"{\"ok\":true}"};
  });
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/set_shape_class", [this](const srf::msgs::String& r) {
    const auto j = srf::Json::parse(r.data).value_or(srf::Json::object());
    const std::string name = j["name"].as_string(), klass = j["class"].as_string();
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    if (klass.empty()) shape_class_.erase(name);
    else shape_class_[name] = klass;
    return srf::msgs::String{"{\"ok\":true}"};
  });
  // 모델은 노드가 고른다 (서버에 기본 모델이 없다): 그 뒤 요청은 POST <서버>/detect/<모델>
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/model", [this](const srf::msgs::String& r) {
    const auto req = srf::Json::parse(r.data).value_or(srf::Json::object());
    srf::Json out = srf::Json::object();
    if (req["url"].is_string() && !req.contains("name")) {  // 서버만 바꾼다 ({"url"}) — 모델은 그대로, model.json detector.url 에 남긴다 (사용자 2026-12-11)
      const std::string base = server_base(req["url"].as_string());
      {
        std::lock_guard<std::mutex> lock(mutex_);
        const auto at = options_.detect_url.find("/detect/");
        options_.detect_url = base + (at == std::string::npos ? std::string("/detect") : options_.detect_url.substr(at));
      }
      std::string error;
      out["ok"] = set_configured_value("detector", "url", base, error);
      if (!error.empty()) out["error"] = error;
      out["url"] = base;
      publish_status(std::nullopt);
      return srf::msgs::String{out.dump()};
    }
    const std::string name = req.contains("name") ? req["name"].as_string() : "";
    const bool valid = !name.empty() && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-' || c == '.'; });
    out["ok"] = valid;
    if (!valid) {
      out["error"] = "모델 이름이 틀렸다: " + name;
      return srf::msgs::String{out.dump()};
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      options_.detect_url = server_base(options_.detect_url) + "/detect/" + name;
    }
    std::string error;
    if (!set_configured_model("detector", name, error)) logger().warn("ObjectDetector: model.json: %s", error.c_str());  // 이번 실행에는 바뀌었다
    out["name"] = name;
    publish_status(std::nullopt);
    return srf::msgs::String{out.dump()};
  });
  // 기억 마커 (미션 "기억" 스킬): 트랙과 같은 목록 · 같은 발행 길 (map_marker), 자동으로 지우지 않는다
  const auto memory_reply = [this](bool ok, const std::string& error) {
    srf::Json out = srf::Json::object(), memory = srf::Json::array();
    std::string tracks;
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      const auto all = detector::tracks_json(marks_);
      for (const auto& t : all.as_array())
        if (t["state"].as_string() == "memory") memory.push(t);
      tracks = all.dump();
    }
    publish<srf::msgs::String>("object_detector/tracks", srf::msgs::String{tracks}, srf::QOS_LATCHED);
    out["ok"] = ok;
    if (!error.empty()) out["error"] = error;
    out["memory"] = std::move(memory);
    return srf::msgs::String{out.dump()};
  };
  // 이름: 1~40 바이트, 영문 · 숫자 · _ · - · 한글 (마커 이름 memory_<name> 이 된다)
  const auto valid_name = [](const std::string& name) {
    return !name.empty() && name.size() <= 40 && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isalnum(c) || c == '_' || c == '-' || c >= 0x80; });
  };
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/remember", [this, memory_reply, valid_name](const srf::msgs::String& r) {
    const auto req = srf::Json::parse(r.data).value_or(srf::Json::object());
    const std::string name = req["name"].as_string();
    if (!valid_name(name)) return memory_reply(false, "이름이 틀렸다 (1~40 바이트, 영문 · 숫자 · _ · - · 한글): " + name);
    if (!req["x"].is_number() || !req["y"].is_number()) return memory_reply(false, "x · y (map, m) 가 없다");
    srf::msgs::MapMarkers out;
    out.header = srf::msgs::Header{now(), "map"};
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      const auto k = detector::remember_mark(marks_, next_mark_id_, name, req["category"].as_string("place"),
                                             {req["x"].as_double(), req["y"].as_double(), req["z"].as_double(0.0)}, req["yaw"].as_double(0.0));
      out.markers.push_back(detector::map_marker(marks_[k]));
    }
    try {
      (void)call_service<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", out);
    } catch (const std::exception& e) {
      return memory_reply(false, std::string("map_marker 에 못 넣었다: ") + e.what());
    }
    return memory_reply(true, "");
  });
  create_service<srf::msgs::String, srf::msgs::String>("object_detector/forget", [this, memory_reply](const srf::msgs::String& r) {
    const auto req = srf::Json::parse(r.data).value_or(srf::Json::object());
    const std::string name = req["name"].as_string();
    bool gone = false;
    {
      std::lock_guard<std::mutex> guard(marks_mutex_);
      gone = detector::forget_mark(marks_, name);
    }
    if (!gone) return memory_reply(false, "기억 마커가 없다: " + name);
    try {
      (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{"memory_" + name});
    } catch (const std::exception& e) {
      return memory_reply(false, std::string("map_marker 에서 못 지웠다: ") + e.what());
    }
    return memory_reply(true, "");
  });
  publish<srf::msgs::String>("object_detector/tracks", srf::msgs::String{"[]"}, srf::QOS_LATCHED);
  publish_status("");
  health_ = std::thread([this] {
    while (!closing_.load()) {
      // 고를 수 있는 서버: 실행 옵션의 서버 · 이 PC (시뮬레이터와 서버를 한 PC 에서) · 지금 쓰는 서버
      const std::string current = server_base(detect_url());
      std::set<std::string> bases{default_base_, "http://127.0.0.1:8768", current};
      srf::Json all = srf::Json::object();
      std::string health = "null";
      for (const auto& base : bases) {
        auto h = server_health(base);
        if (base == current) health = h.dump();
        all[base] = std::move(h);
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        server_ = health;
        servers_ = all.dump();
      }
      publish_status(std::nullopt);
      for (int i = 0; i < 30 && !closing_.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
  });
  {
    // 카메라 방향·화각 (viz 가 TF·URDF 로 구한 카메라 자리에서 지도엔 부채꼴, 3D 엔 사각뿔로 그린다). 세로 화각 = 영상 비율 (RealSense 16:9)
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
    srf::Json out = srf::Json::object();
    out["cameras"] = cameras;
    publish<srf::msgs::String>("camera/fov", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
  }
  logger().info("ObjectDetector: ready (service=object_detector/watch, topic=object_detector/seen, detect=%s)", options_.detect_url.c_str());
}

ObjectDetector::~ObjectDetector() {
  closing_.store(true);
  if (health_.joinable()) health_.join();
  watching_.store(false);
  for (auto& t : watchers_) t.join();
  shaping_.store(false);
  if (shape_thread_.joinable()) shape_thread_.join();
}

void ObjectDetector::set_shape_watch(bool on) {
  std::lock_guard<std::mutex> guard(shape_mutex_);
  if (shaping_.load() == on) return;
  shaping_.store(on);
  if (shape_thread_.joinable()) shape_thread_.join();
  if (on) shape_thread_ = std::thread([this] { shape_loop(); });
}

void ObjectDetector::shape_loop() {
  // 마커 하나 = 지도 좌표 3 cm 격자에 모은 덩어리 점들. 여러 방향에서 볼수록 면이 더해져 형태가 정확해진다 (장마다 평균 내지 않는다)
  struct Shape {
    int id = 0;
    std::set<std::tuple<int, int, int>> cells;
    srf::msgs::Vector3 at, scale;  // 지도 · (긴 축, 짧은 축, 높이)
    double yaw = 0.0, last_seen = 0.0, floor_z = 0.0, height = 0.0;
    int seen = 1;
    std::set<std::tuple<int, int, int>> views;  // 본 자리 (카메라 높이 6 cm · 방위 22.5° · 거리 10 cm 칸) — 팔로 높이 · 각도를 바꿔 본 만큼 는다
    bool top = false;                           // 윗면 위에서 본 적 있다
    double fresh_until = -1.0;                  // 새로 재는 중 (이 시각까지는 비어도 안 지우고, 가까운 새 덩어리를 이어받는다)
  };
  constexpr double kCell = 0.03;
  const auto key = [](const srf::msgs::Point& p) {
    return std::make_tuple(static_cast<int>(std::floor(p.x / kCell)), static_cast<int>(std::floor(p.y / kCell)), static_cast<int>(std::floor(p.z / kCell)));
  };
  // 모은 점 → 크기 · 방향 · 자리: 바닥 위 xy 주축을 잡고 그 축으로 끝에서 끝까지 (보이는 만큼)
  const auto refit = [&](Shape& m) {
    double mx = 0, my = 0;
    for (const auto& c : m.cells) mx += std::get<0>(c) + 0.5, my += std::get<1>(c) + 0.5;
    mx = mx / static_cast<double>(m.cells.size()) * kCell, my = my / static_cast<double>(m.cells.size()) * kCell;
    double sxx = 0, syy = 0, sxy = 0;
    for (const auto& c : m.cells) {
      const double dx = (std::get<0>(c) + 0.5) * kCell - mx, dy = (std::get<1>(c) + 0.5) * kCell - my;
      sxx += dx * dx, syy += dy * dy, sxy += dx * dy;
    }
    m.yaw = 0.5 * std::atan2(2 * sxy, sxx - syy);
    const double cs = std::cos(m.yaw), sn = std::sin(m.yaw);
    // 끝에서 끝이 아니라 2 ~ 98 백분위 — 튀는 점 몇 개가 크기를 키우지 않게
    std::vector<double> as, bs;
    for (const auto& c : m.cells) {
      const double dx = (std::get<0>(c) + 0.5) * kCell - mx, dy = (std::get<1>(c) + 0.5) * kCell - my;
      as.push_back(dx * cs + dy * sn), bs.push_back(-dx * sn + dy * cs);
    }
    std::sort(as.begin(), as.end()), std::sort(bs.begin(), bs.end());
    const std::size_t lo_i = as.size() * 2 / 100, hi_i = as.size() - 1 - as.size() * 2 / 100;
    const double lo_a = as[lo_i], hi_a = as[hi_i], lo_b = bs[lo_i], hi_b = bs[hi_i];
    m.scale = {std::max(hi_a - lo_a, kCell), std::max(hi_b - lo_b, kCell), std::max(m.height, 0.02)};  // 격자 한 칸이 최소
    const double ca = (lo_a + hi_a) / 2, cb = (lo_b + hi_b) / 2;
    m.at = {mx + ca * cs - cb * sn, my + ca * sn + cb * cs, m.floor_z + m.scale.z / 2};
  };
  // 두 마커의 점이 (이웃 칸 포함) 겹치는 수
  const auto overlap = [](const Shape& a, const Shape& b) {
    const Shape& small = a.cells.size() <= b.cells.size() ? a : b;
    const Shape& big = &small == &a ? b : a;
    int hits = 0;
    for (const auto& c : small.cells) {
      bool hit = false;
      for (int dx = -1; dx <= 1 && !hit; ++dx)
        for (int dy = -1; dy <= 1 && !hit; ++dy)
          for (int dz = -1; dz <= 1 && !hit; ++dz) hit = big.cells.count({std::get<0>(c) + dx, std::get<1>(c) + dy, std::get<2>(c) + dz}) > 0;
      hits += hit;
    }
    // 작은 쪽 칸의 절반 넘게 겹쳐야 센다 — 닿기만 한 옆 물체 (가장자리 몇 칸) 는 합치지 않는다 (2026-12-14)
    return hits * 2 >= static_cast<int>(small.cells.size()) ? hits : 0;
  };
  const auto center_inside = [&](const Shape& a, const Shape& b) {
    const auto& small = a.scale.x * a.scale.y <= b.scale.x * b.scale.y ? a : b;
    const auto& big = &small == &a ? b : a;
    const double dx = small.at.x - big.at.x, dy = small.at.y - big.at.y, c = std::cos(big.yaw), s = std::sin(big.yaw);
    return std::abs(c * dx + s * dy) <= big.scale.x / 2 + 0.02 && std::abs(-s * dx + c * dy) <= big.scale.y / 2 + 0.02;
  };
  std::vector<Shape> shapes;
  int next_id = 0;
  double claimed = 0.0;
  const auto name_of = [](const Shape& m) { return "shape_" + std::to_string(m.id); };
  const auto remove = [this](const std::string& name) {
    try {
      (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name});
      (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{name + "_keepout"});  // 같이 올린 keepout 구역
      keepout_on_.erase(name);
    } catch (const std::exception& e) {
      logger().warn("ObjectDetector: map_marker 에서 못 지웠다: %s", e.what());
    }
  };
  while (shaping_.load() && !closing_.load()) {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    detector::Frame frame;
    std::optional<srf::msgs::OccupancyGrid> map;
    std::vector<srf::msgs::MapZone> bins;  // 회수통 구역 — 안의 덩어리는 회수통이라 뺀다
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!(color_seen_ && depth_seen_) || color_.header.stamp <= claimed) continue;
      claimed = color_.header.stamp;
      frame.color = color_;
      frame.depth = *std::min_element(depths_.begin(), depths_.end(), [&](const auto& a, const auto& b) {
        return std::abs(a.header.stamp - color_.header.stamp) < std::abs(b.header.stamp - color_.header.stamp);
      });
      map = map_;
      bins.clear();
      for (const auto& z : markers_.zones)
        if (z.kind == "bin") bins.push_back(z);
    }
    frame.model = options_.camera;
    const double stamp = frame.color.header.stamp;
    try {
      frame.base_from_camera = tf_buffer_.lookup_transform("base_link", options_.camera_frame, stamp).transform;
      frame.base_from_depth = tf_buffer_.lookup_transform("base_link", options_.depth_frame, stamp).transform;
      frame.tcp = tf_buffer_.lookup_transform("base_link", "end_effector_link", stamp).transform.translation;
      frame.gripper_z = frame.tcp->z;
      frame.map_from_base = tf_buffer_.lookup_transform("map", "base_link", stamp).transform;
    } catch (const std::exception&) {
      continue;  // 영상 시각 TF 가 아직 없다 — 다음 장에
    }
    const auto& map_from_base = *frame.map_from_base;
    const auto cam = srf::tfmath::apply(map_from_base, srf::msgs::Point{frame.base_from_camera.translation.x, frame.base_from_camera.translation.y, frame.base_from_camera.translation.z});
    {  // 새로 잴 마커: 모은 점을 비운다 (자리는 둔다 — 가까운 새 덩어리를 이어받을 기준)
      std::lock_guard<std::mutex> lock(shape_class_mutex_);
      for (auto& m : shapes)
        if (shape_reset_.erase(name_of(m)) > 0) {
          m.cells.clear(), m.views.clear(), m.seen = 0, m.height = 0.0, m.fresh_until = stamp + 3.0;
          logger().info("ObjectDetector: [형태] %s 를 새로 잰다 (모은 점을 비웠다)", name_of(m).c_str());
        }
    }
    std::vector<char> matched(shapes.size(), 0);
    // 거르기 (*_realsense_ignore.json 의 depth 항목): 자기 그리퍼 마스크 · 벽 · 긴 것
    const auto& cfg = ignore_realsense_.depth;
    std::vector<detector::Polygon> gripper;
    if (cfg.gripper_mask && !gripper_mask_.empty()) {
      try {
        gripper = gripper_mask_.depth_at(tf_buffer_.lookup_transform("link5", "gripper_left_link", stamp).transform.translation.y - 0.021);
      } catch (const std::exception&) {
      }
    }
    // 이 장의 덩어리 상자 (depth 영상 0~1000) — object_detector/shapes 로 낸다 (viz Camera 탭이 depth 위에 그린다). 거른 것은 까닭과 함께
    srf::Json boxes = srf::Json::array();
    const double dw = std::max<double>(1.0, frame.depth.width), dh = std::max<double>(1.0, frame.depth.height);
    const auto note = [&](const detector::FoundObject& f, const std::string& why, int id) {
      srf::Json one = srf::Json::object();
      one["box"] = numbers({f.box[0] / dw * 1000.0, f.box[1] / dh * 1000.0, f.box[2] / dw * 1000.0, f.box[3] / dh * 1000.0}, 0);
      one["size"] = numbers({f.footprint[1], f.footprint[0], f.height}, 3);
      // 이 장에서 잰 그대로 (마커는 여러 장을 모은 것): 가운데 (base_link — 이 영상 시각) · 긴 축 (base_link) · 길쭉함 — 미션이 lock on 한 것을 지금 깊이로 쓴다
      one["base"] = numbers({f.center.x, f.center.y, f.center.z}, 4);
      one["axis"] = std::round(f.axis_yaw * 1e4) / 1e4;
      one["elongation"] = std::round(f.elongation * 100) / 100;
      if (!why.empty()) one["rejected"] = why;
      else one["id"] = static_cast<std::int64_t>(id);
      boxes.push(std::move(one));
    };
    if (frame.tcp) {  // 손끝 둘레 5 cm 의 깊이 점 수 — 미션이 쥐고 있나 계속 본다 (그리퍼 사이에 든 것은 손가락 마스크 밖에 점으로 보인다)
      const int n = detector::points_near(frame, gripper, *frame.tcp, 0.05);
      publish<srf::msgs::String>("object_detector/held", srf::msgs::String{"{\"stamp\":" + std::to_string(stamp) + ",\"points\":" + std::to_string(n) + "}"});
    }
    // 바닥 평면 맞춤 (floor_fit): 장마다 한 번 맞춰 고친 깊이 카메라 자세를 이 장의 모든 계산 (덩어리 · 빈 칸 지우기 · YOLO 상자 깊이) 에 쓴다 — 덩어리만
    //   고친 자세로 재면 고치기 전 자세로 본 칸 지우기와 2 ~ 3 cm 어긋났다. 켜고 끄기는 object_detector/set_floor_fit (viz RealSense 패널, 사용자 2026-12-14)
    const int fit_override = floor_fit_override_.load();
    const bool fit_on = fit_override < 0 ? cfg.floor_fit : fit_override > 0;
    srf::Json fit = srf::Json::object();
    fit["on"] = fit_on;
    fit["applied"] = false;
    if (fit_on && frame.base_from_depth) {
      if (const auto fixed = detector::fit_floor_frame(frame, gripper, {cfg.body_x_min, cfg.body_x_max, cfg.body_y_abs})) {
        const auto& a0 = frame.base_from_depth->rotation;
        const auto& a1 = fixed->rotation;
        const double dot = std::min(1.0, std::abs(a0.x * a1.x + a0.y * a1.y + a0.z * a1.z + a0.w * a1.w));
        fit["applied"] = true;
        fit["angle_deg"] = std::round(2.0 * std::acos(dot) / kDeg * 100.0) / 100.0;
        fit["dz_cm"] = std::round((fixed->translation.z - frame.base_from_depth->translation.z) * 1000.0) / 10.0;
        frame.base_from_depth = *fixed;
      }
    }
    if (stamp - fit_logged_ > 5.0) {  // 5 s 마다 — 실기에서 잘 맞고 있나
      fit_logged_ = stamp;
      if (!fit_on) logger().info("ObjectDetector: [바닥 맞춤] 꺼짐");
      else if (fit["applied"].as_bool()) logger().info("ObjectDetector: [바닥 맞춤] %.2f° · %+.1f cm 고쳤다", fit["angle_deg"].as_double(), fit["dz_cm"].as_double());
      else logger().info("ObjectDetector: [바닥 맞춤] 안 맞췄다 (바닥 점이 모자라거나 5° · 4 cm 넘는다 — 모델 자세 그대로)");
    }
    const auto found = detector::locate_shapes(frame, cfg.max_height, cfg.min_pixels, gripper, {cfg.body_x_min, cfg.body_x_max, cfg.body_y_abs});
    for (const auto& f : found) {
      if (cfg.max_footprint > 0.0 && f.footprint[1] > cfg.max_footprint) {  // 벽 같은 긴 것
        note(f, "긴 것 (벽?)", -1);
        continue;
      }
      // 손에 든 것 (손끝 10 cm 안 덩어리) 은 바닥 물체가 아니다 — 든 종이팩이 옆 상자 마커에 붙어 상자가 로봇만큼 커졌다 (사용자 2026-12-14). YOLO 도 같은 10 cm 로 거른다
      if (frame.tcp && std::hypot(f.center.x - frame.tcp->x, f.center.y - frame.tcp->y, f.center.z - frame.tcp->z) < 0.10) {
        note(f, "손에 든 것", -1);
        continue;
      }
      const auto center = srf::tfmath::apply(map_from_base, srf::msgs::Point{f.center.x, f.center.y, f.center.z});
      if (map && !detector::on_floor(*map, center.x, center.y)) {  // 벽 속
        note(f, "벽 속", -1);
        continue;
      }
      // 회수통 구역 + 8 cm (회수통 테두리 · 바깥 벽은 구역 밖에 걸친다)
      if (std::any_of(bins.begin(), bins.end(), [&](const auto& z) {
            const double yaw = srf::tfmath::yaw_of(z.pose.orientation), dx = center.x - z.pose.position.x, dy = center.y - z.pose.position.y;
            return std::abs(std::cos(yaw) * dx + std::sin(yaw) * dy) <= z.size.x / 2.0 + 0.08 && std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) <= z.size.y / 2.0 + 0.08;
          })) {
        note(f, "회수통 둘레", -1);
        continue;
      }
      std::vector<std::tuple<int, int, int>> keys;
      int walls = 0;
      for (const auto& p : f.points) {
        const auto q = srf::tfmath::apply(map_from_base, srf::msgs::Point{p.x, p.y, p.z});
        walls += map && detector::near_blocked(*map, q.x, q.y, cfg.wall_margin_m);
        keys.push_back(key(q));
      }
      if (cfg.wall_ratio > 0.0 && map && static_cast<double>(walls) > cfg.wall_ratio * static_cast<double>(f.points.size())) {  // 벽에 붙은 덩어리
        note(f, "벽에 붙음", -1);
        continue;
      }
      // 같은 물체: 이 덩어리 칸의 절반 넘게가 모은 점과 (이웃 칸 포함) 겹치거나, 이 덩어리 가운데가 그 마커 상자 안 (2 cm 여유 — 다른 면을 본 것).
      //   겹친 칸 수로만 세면 닿기만 한 옆 물체 (상자 옆 캔 · 페트 — 가장자리 몇 칸만 겹친다) 가 상자 마커에 붙어 캔은 마커가 안 생기고 상자는 엄청 커졌다.
      //   같은 칸만 세면 다가가 1~2 cm 어긋나 보인 같은 캔이 새 마커가 되어 lock on 이 풀렸다 (사용자 2026-12-14)
      std::size_t best = shapes.size();
      int most = 1;
      for (std::size_t k = 0; k < shapes.size(); ++k) {
        int hits = 0;
        for (const auto& c : keys) {
          bool hit = false;
          for (int dx = -1; dx <= 1 && !hit; ++dx)
            for (int dy = -1; dy <= 1 && !hit; ++dy)
              for (int dz = -1; dz <= 1 && !hit; ++dz) hit = shapes[k].cells.count({std::get<0>(c) + dx, std::get<1>(c) + dy, std::get<2>(c) + dz}) > 0;
          hits += hit;
        }
        if (hits * 2 < static_cast<int>(keys.size())) hits = 0;  // 절반이 안 겹친다 — 옆 물체
        const double c = std::cos(shapes[k].yaw), s = std::sin(shapes[k].yaw), dx = center.x - shapes[k].at.x, dy = center.y - shapes[k].at.y;
        const bool inside = !shapes[k].cells.empty() && std::abs(c * dx + s * dy) <= shapes[k].scale.x / 2 + 0.02 && std::abs(-s * dx + c * dy) <= shapes[k].scale.y / 2 + 0.02;
        if (inside) hits += 1000;  // 상자 안이 겹침보다 앞선다
        // 높이가 두 배 넘게 다르면 다른 물체 — 상자 안이어도 (상자 21 cm 옆에 누운 투명 페트 6 cm: 조각이 상자에 붙어 상자가 커지고, 그 뒤로는 페트가 "상자 안" 이 돼
        //   페트 마커가 영영 안 생겼다). 비슷한 크기끼리만 뭉친다 (사용자 2026-12-14)
        //   예외: 낮은 덩어리 가운데가 높은 마커 바닥 상자 안쪽 (여유 없이) 이면 그 물체의 일부 (상자를 일부만 본 조각 8 ~ 10 cm — 따로 마커가 됐다, 사용자 2026-12-14)
        if (const double a = std::max(f.height, 0.01), b = std::max(shapes[k].height, 0.01); std::max(a, b) > 2.0 * std::min(a, b)) {
          const bool part = f.height < shapes[k].height && !shapes[k].cells.empty() && std::abs(c * dx + s * dy) <= shapes[k].scale.x / 2 && std::abs(-s * dx + c * dy) <= shapes[k].scale.y / 2;
          if (!part) hits = 0;
        }
        if (hits > most) most = hits, best = k;
      }
      if (best == shapes.size()) {  // 겹친 곳이 없으면 새로 재는 마커 중 가까운 것 (20 cm 안) 이 이어받는다
        double near = 0.20;
        for (std::size_t k = 0; k < shapes.size(); ++k)
          if (const double d = std::hypot(shapes[k].at.x - center.x, shapes[k].at.y - center.y); shapes[k].cells.empty() && stamp < shapes[k].fresh_until && d < near) near = d, best = k;
      }
      if (best == shapes.size()) {
        Shape s;
        s.id = next_id++;
        s.floor_z = center.z - f.height / 2;
        {  // lock on 마커가 지워진 뒤 그 자리 (15 cm 안) 에 새로 생기면 lock on 을 이어받는다 — 다가가 서면 가까워 지워졌다 새로 생겨 lock on 이 풀렸다
          std::lock_guard<std::mutex> lock(shape_class_mutex_);
          const bool lost = !shape_lock_.empty() && std::none_of(shapes.begin(), shapes.end(), [&](const Shape& o) { return name_of(o) == shape_lock_; });
          // 예전 lock on 상자 (긴 축 방향, 여유 3 cm) 와 겹치거나 가운데가 15 cm 안이면 같은 물체
          const double ly = srf::tfmath::yaw_of(shape_lock_at_.orientation), dx = center.x - shape_lock_at_.position.x, dy = center.y - shape_lock_at_.position.y;
          const bool inside = std::abs(std::cos(ly) * dx + std::sin(ly) * dy) <= shape_lock_size_.x / 2 + 0.03 + f.footprint[1] / 2 &&
                              std::abs(-std::sin(ly) * dx + std::cos(ly) * dy) <= shape_lock_size_.y / 2 + 0.03 + f.footprint[0] / 2;
          if (lost && (inside || std::hypot(dx, dy) < 0.15)) {
            logger().info("ObjectDetector: [형태] lock on 한 %s 가 없어졌다 → 같은 자리의 shape_%d 가 이어받는다", shape_lock_.c_str(), s.id);
            if (const auto it = shape_class_.find(shape_lock_); it != shape_class_.end()) shape_class_["shape_" + std::to_string(s.id)] = it->second;  // 적어 둔 종류도
            shape_lock_ = "shape_" + std::to_string(s.id);
          }
        }
        shapes.push_back(std::move(s));
        matched.push_back(0);
      }
      Shape& m = shapes[best];
      matched[best] = 1;
      note(f, "", m.id);
      m.cells.insert(keys.begin(), keys.end());
      m.height = std::max(m.height, f.height);
      m.last_seen = stamp;
      m.top = m.top || cam.z > m.floor_z + m.height + 0.03;
      refit(m);
      const double bearing = std::atan2(cam.y - m.at.y, cam.x - m.at.x), away = std::hypot(cam.x - m.at.x, cam.y - m.at.y);
      m.views.insert({static_cast<int>(std::floor(cam.z / 0.06)), static_cast<int>(std::floor(bearing / (3.14159265358979 / 8))), static_cast<int>(std::floor(away / 0.10))});
      ++m.seen;
    }
    // 지운 칸 (움직인 물체가 떠난 자리 — 안 지우면 지나간 길만큼 마커가 길게 번진다): 지금 깊이가 그 칸 뒤까지 비어 보이면 뺀다
    {
      const auto base_from_map = srf::tfmath::inverse(map_from_base);
      for (std::size_t k = 0; k < shapes.size(); ++k) {
        std::vector<std::tuple<int, int, int>> ks(shapes[k].cells.begin(), shapes[k].cells.end());
        std::vector<srf::msgs::Vector3> pts;
        for (const auto& c : ks) {
          const auto q = srf::tfmath::apply(base_from_map, srf::msgs::Point{(std::get<0>(c) + 0.5) * kCell, (std::get<1>(c) + 0.5) * kCell, (std::get<2>(c) + 0.5) * kCell});
          pts.push_back({q.x, q.y, q.z});
        }
        const auto free = detector::seen_through(frame, pts, 0.06);
        std::size_t carved = 0;
        for (std::size_t i = 0; i < ks.size(); ++i)
          if (free[i]) shapes[k].cells.erase(ks[i]), ++carved;
        if (carved == 0) continue;
        if (carved * 4 >= ks.size())  // 4 분의 1 넘게 지웠을 때만 (움직인 물체) — 프레임마다 몇 칸씩은 잡음
          logger().info("ObjectDetector: [형태] %s 칸 %zu 개를 지웠다 (깊이로 비어 보인다) → 남은 %zu", name_of(shapes[k]).c_str(), carved, shapes[k].cells.size());
        if (shapes[k].cells.size() >= 3) refit(shapes[k]);
        else shapes[k].cells.clear();  // 남은 게 거의 없다 — 아래에서 지운다
      }
    }
    // 못 본 마커: 지금 화면 안이고 1.5 s 넘게 못 봤으면 지운다 (화면 밖은 둔다)
    std::vector<std::string> gone;
    // 몸 안 마커: 상자 네 모서리가 다 로봇 몸 (Nav2 footprint, base_link xy = base_footprint xy) 안에 들면 지운다 — 몸 아래 물체는 없다.
    //   카메라 40 cm 안 · 깊이 0 (손가락 그림자) 이라 위 두 규칙이 못 지운 몸 위 마커 (사용자 2026-12-14). 몸에 붙은 물체는 상자가 몸 밖으로 나와 남는다
    const auto base_from_map_now = srf::tfmath::inverse(map_from_base);
    const auto inside_body = [&](const Shape& s) {
      // engine.cpp footprint 그대로 — 3 cm 줄였더니 몸 위 마커 (앞 끝 5.9 cm · 옆 12.6 cm) 가 안 걸렸다 (2026-12-14). 몸에 붙은 진짜 물체는 몸보다 커서 통째로 들 수 없다
      constexpr double kFront = 0.069, kBack = -0.197, kSide = 0.133;
      const double c = std::cos(s.yaw), sn = std::sin(s.yaw);
      for (const auto& [u, v] : {std::pair{1, 1}, std::pair{1, -1}, std::pair{-1, -1}, std::pair{-1, 1}}) {
        const double dx = u * s.scale.x / 2, dy = v * s.scale.y / 2;
        const auto q = srf::tfmath::apply(base_from_map_now, srf::msgs::Point{s.at.x + dx * c - dy * sn, s.at.y + dx * sn + dy * c, s.at.z});
        if (q.x > kFront || q.x < kBack || std::abs(q.y) > kSide) return false;
      }
      return true;
    };
    for (std::size_t k = shapes.size(); k-- > 0;) {
      if (inside_body(shapes[k])) {  // 이번 장에 보였어도 (몸 · 손가락을 본 것) — 다시 생겨도 min_seen 전에는 안 낸다
        logger().info("ObjectDetector: [형태] %s 가 통째로 로봇 몸 안이다 → 지운다", name_of(shapes[k]).c_str());
        gone.push_back(name_of(shapes[k]));
        shapes.erase(shapes.begin() + static_cast<std::ptrdiff_t>(k));
        continue;
      }
      if (k < matched.size() && matched[k] && !shapes[k].cells.empty()) continue;
      const auto base = srf::tfmath::apply(srf::tfmath::inverse(map_from_base), srf::msgs::Point{shapes[k].at.x, shapes[k].at.y, shapes[k].at.z});
      const auto uv = detector::project(frame, srf::msgs::Vector3{base.x, base.y, base.z});
      // 카메라 40 cm 안은 "못 봤다" 로 지우지 않는다 — 다가가 선 물체 (22 cm) 는 그리퍼 마스크 · 화각에 깊이가 가려 1.5 s 만에 지워졌고,
      //   바로 다음 종류 확인이 "형태 마커가 없다" 로 4 번 실패했다 (seed 42, 2026-12-13). 떠난 물체는 깊이로 비어 보이는 칸 지우기가 맡는다
      const bool near_camera = std::hypot(shapes[k].at.x - cam.x, shapes[k].at.y - cam.y, shapes[k].at.z - cam.z) < 0.40;
      const bool in_view = !near_camera && uv && (*uv)[0] > 50 && (*uv)[0] < 950 && (*uv)[1] > 50 && (*uv)[1] < 950;
      if (shapes[k].cells.empty() && stamp < shapes[k].fresh_until) continue;  // 새로 재는 중 — 아직 안 보였을 뿐
      if (shapes[k].cells.empty() || (in_view && stamp - shapes[k].last_seen > 1.5)) {
        gone.push_back(name_of(shapes[k]));
        shapes.erase(shapes.begin() + static_cast<std::ptrdiff_t>(k));
      }
    }
    // 겹친 마커는 하나로 — 처음 한 면만 보고 만든 마커와 나중에 여러 면이 모인 마커가 같은 물체일 때. 번호가 작은 쪽에 합친다
    for (std::size_t i = 0; cfg.merge_overlap && i < shapes.size(); ++i) {  // depth 설정 merge_overlap
      for (std::size_t j = shapes.size(); j-- > i + 1;) {
        // 바닥에서 본 상자 (긴 축 방향 사각형) 가 겹치거나, 모은 점이 3 칸 넘게 겹치면 같은 물체 — 다른 면을 따로 본 마커는 칸은 안 겹쳐도 상자는 겹친다
        // 닿기만 한 이웃 (종이 옆 상자) 을 합치지 않는다 — 작은 쪽 가운데가 큰 쪽 상자 안 (2 cm 여유) 에 들거나, 모은 점이 3 칸 넘게 겹쳐야 같은 물체
        if (!center_inside(shapes[i], shapes[j]) && overlap(shapes[i], shapes[j]) < 3) continue;
        // 높이가 두 배 넘게 다르면 합치지 않는다 — 상자 안이어도 (상자 옆 누운 페트, 사용자 2026-12-14: 비슷한 크기끼리만)
        if (const double ha = std::max(shapes[i].height, 0.01), hb = std::max(shapes[j].height, 0.01); std::max(ha, hb) > 2.0 * std::min(ha, hb)) {
          // 예외: 낮은 쪽 가운데가 높은 쪽 바닥 상자 안쪽 (여유 없이) 이면 같은 물체 (상자 조각, 사용자 2026-12-14)
          const auto& lo = ha < hb ? shapes[i] : shapes[j];
          const auto& hi = &lo == &shapes[i] ? shapes[j] : shapes[i];
          const double dx = lo.at.x - hi.at.x, dy = lo.at.y - hi.at.y, cc = std::cos(hi.yaw), ss = std::sin(hi.yaw);
          if (std::abs(cc * dx + ss * dy) > hi.scale.x / 2 || std::abs(-ss * dx + cc * dy) > hi.scale.y / 2) continue;
        }
        auto& a = shapes[i];
        const auto& b = shapes[j];
        a.cells.insert(b.cells.begin(), b.cells.end());
        a.views.insert(b.views.begin(), b.views.end());
        a.height = std::max(a.height, b.height);
        a.seen += b.seen;
        a.last_seen = std::max(a.last_seen, b.last_seen);
        a.top = a.top || b.top;
        refit(a);
        {  // lock on 한 마커가 합쳐지면 합친 쪽이 넘겨받는다 — 크기가 조금씩 바뀌어 겹쳐도 같은 물체로 계속 lock on
          std::lock_guard<std::mutex> lock(shape_class_mutex_);
          if (shape_lock_ == name_of(b)) shape_lock_ = name_of(a);
          // YOLO 표 · 종류도 넘겨받는다 — 안 넘기면 표 받은 조각이 합쳐질 때 표가 지워져 require_yolo 가 진짜 물체를 숨겼다 (pet 표 받은 shape_229, 2026-12-14)
          if (const auto it = shape_votes_.find(name_of(b)); it != shape_votes_.end())
            for (const auto& [k, n] : it->second) shape_votes_[name_of(a)][k] += n;
          if (const auto it = shape_class_.find(name_of(b)); it != shape_class_.end()) shape_class_.emplace(name_of(a), it->second);
        }
        gone.push_back(name_of(b));
        shapes.erase(shapes.begin() + static_cast<std::ptrdiff_t>(j));
      }
    }
    srf::msgs::MapMarkers out;
    std::map<int, std::string> hidden;  // 작아서 마커로 안 낸 것 — 이 장의 상자도 "제외" 로 (viz 가 회색으로, 미션은 안 쓴다)
    for (const auto& m : shapes) {
      // 작은 것은 마커로 내지 않는다 (합친 뒤의 크기 · 본 장 수 — depth 설정 min_*). shortcut: 이미 낸 마커가 작아져도 지우지 않는다 — 그런 일이 보이면 remove 로
      const double longest = std::max(m.scale.x, m.scale.y);
      const auto cm = [](double v) { return std::to_string(static_cast<int>(std::round(v * 100))); };
      if (longest < cfg.min_footprint) hidden[m.id] = "작음 (긴 변 " + cm(longest) + " cm)";
      else if (cfg.max_footprint > 0.0 && longest > cfg.max_footprint) hidden[m.id] = "큼 (긴 변 " + cm(longest) + " cm)";
      else if (m.scale.z < cfg.min_height) hidden[m.id] = "낮음 (" + cm(m.scale.z) + " cm)";
      else if (cfg.max_marker_height > 0.0 && m.scale.z > cfg.max_marker_height) hidden[m.id] = "높음 (" + cm(m.scale.z) + " cm)";
      else if (m.seen < cfg.min_seen) hidden[m.id] = "덜 봄 (" + std::to_string(m.seen) + " 장)";
      if (hidden.count(m.id)) continue;
      if (cfg.require_yolo) {  // YOLO 표는 shape_at_ (바닥 상자) 로 센다 — 안 낸 마커도 자리를 적어 둬야 표가 모인다
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        srf::msgs::Pose at;
        at.position = srf::msgs::Point{m.at.x, m.at.y, m.at.z};
        at.orientation = srf::tfmath::from_yaw(m.yaw);
        shape_at_[name_of(m)] = {at, m.scale};
        if (!shape_votes_.count(name_of(m)) && name_of(m) != shape_lock_) hidden[m.id] = "YOLO 안 겹침";
      }
      if (hidden.count(m.id)) continue;
      srf::msgs::MapMarker marker;
      marker.name = name_of(m);
      marker.kind = "dynamic";
      marker.owner = "object_detector";
      marker.persistent = false;
      marker.pose.position = srf::msgs::Point{m.at.x, m.at.y, m.at.z};
      marker.pose.orientation = srf::tfmath::from_yaw(m.yaw);
      marker.scale = m.scale;
      const auto mm = [](double v) { return std::to_string(std::round(v * 1000.0) / 1000.0).substr(0, 5); };
      const std::size_t views = m.views.size();
      marker.properties = {{"color", "#7cff7c"}, {"category", "shape"}, {"pose", m.scale.z > m.scale.x && m.scale.z > 0.08 ? "standing" : "lying"}, {"height", mm(m.scale.z)},
                           {"seen", std::to_string(m.seen)}, {"views", std::to_string(views)}, {"top", m.top ? "yes" : "no"}};
      {
        std::lock_guard<std::mutex> lock(shape_class_mutex_);
        if (const auto it = shape_class_.find(marker.name); it != shape_class_.end()) marker.properties.push_back({"class", it->second});  // 종류 (YOLO 표 · 미션이 정했다)
        shape_at_[marker.name] = {marker.pose, marker.scale};
        if (marker.name == shape_lock_)  // lock on: 진한 초록 · 자리를 적어 둔다 (지워져도 그 자리에 새로 생기는 마커가 이어받게)
          marker.properties[0].value = "#0a8f2a", marker.properties.push_back({"locked", "yes"}), shape_lock_at_ = marker.pose, shape_lock_size_ = marker.scale;
      }
      out.markers.push_back(marker);
      // 물품만 한 형태 마커는 keepout 구역도 (nav costmap 의 keepout_filter) — 길 계획이 물체를 돌아간다. 누운 캔은 라이다보다 낮아 탐색 지점으로 가는 길이
      //   그 위를 지나 몸으로 밀고 다녔다 (사용자 2026-12-14). 상자는 넣지 않는다 (길을 막으면 팔로 쳐낸다)
      //   몸 가까이 (몸 중심 50 cm 안 — 뒤 모서리 24 cm + 팽창 7 cm + 구역) 는 넣지 않는다 — 로봇 자리가 keepout (+ 팽창) 에 걸려 "시작이 벽 안이다" 로 길 계획이 다 실패했다 (2026-12-14)
      if (cfg.keepout && marker.scale.z <= 0.22 && std::max(marker.scale.x, marker.scale.y) <= 0.25 &&  // depth 설정 keepout
          std::hypot(marker.pose.position.x - map_from_base.translation.x, marker.pose.position.y - map_from_base.translation.y) > 0.50) {
        srf::msgs::MapZone zone;
        zone.name = marker.name + "_keepout";
        zone.kind = "keepout";
        zone.owner = "object_detector";
        zone.shape = "box";
        zone.persistent = false;
        zone.pose = marker.pose;
        zone.size = {marker.scale.x + 0.04, marker.scale.y + 0.04, std::max(0.05, marker.scale.z)};
        out.zones.push_back(zone);
        keepout_on_.insert(marker.name);
      } else if (keepout_on_.erase(marker.name) > 0) {
        try {  // 몸 가까이 왔다 (또는 커졌다) — 올려 둔 keepout 을 내린다
          (void)call_service<srf::msgs::String, srf::msgs::Bool>("map_marker/remove", srf::msgs::String{marker.name + "_keepout"});
        } catch (const std::exception&) {
        }
      }
    }
    try {
      if (!out.markers.empty()) (void)call_service<srf::msgs::MapMarkers, srf::msgs::Bool>("map_marker/upsert", out);
    } catch (const std::exception& e) {
      logger().warn("ObjectDetector: map_marker 에 못 넣었다: %s", e.what());
    }
    {
      std::lock_guard<std::mutex> lock(shape_class_mutex_);
      for (const auto& name : gone)
        if (shape_at_.erase(name), shape_votes_.erase(name), name != shape_lock_) shape_class_.erase(name);  // lock on 한 것의 종류는 남긴다 — 같은 자리에 새로 생기는 마커가 이어받는다
    }
    for (const auto& name : gone) remove(name);
    srf::Json report = srf::Json::object(), mask = srf::Json::array();
    for (const auto& poly : gripper) {
      srf::Json one = srf::Json::array();
      for (const auto& q : poly) one.push(numbers({q[0], q[1]}, 0));
      mask.push(std::move(one));
    }
    report["stamp"] = stamp;
    if (frame.tcp)  // 손끝 사이가 깊이 영상에 비치는 자리 — 정렬 (미션) 과 십자 표시 (viz) 가 쓴다
      if (const auto at = detector::project_depth(frame, *frame.tcp)) report["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
    {  // 이 장의 상자도: 마커를 안 낸 것 · 이 장에서 긴 변이 min_footprint 보다 작은 조각 — 마커에는 그대로 모은다 (사용자 2026-12-14: 4×1×3 cm 가 초록으로 보였다)
      srf::Json kept = srf::Json::array();
      for (auto one : boxes.as_array()) {  // size 는 as_array()[0] — Json["size"][0] 은 0 이 const char* (null) 로 읽혀 엔진이 죽었다 (54b7069)
        if (one["id"].is_number() && !one["rejected"].is_string()) {
          if (const auto it = hidden.find(static_cast<int>(one["id"].as_int())); it != hidden.end()) one["rejected"] = it->second;
          else if (const double longest = one["size"].as_array()[0].as_double(); longest < cfg.min_footprint)
            one["rejected"] = "작음 (이 장 긴 변 " + std::to_string(static_cast<int>(std::round(longest * 100))) + " cm)";
        }
        kept.push(std::move(one));
      }
      boxes = std::move(kept);
    }
    report["floor_fit"] = std::move(fit);
    report["shapes"] = std::move(boxes);
    report["ignore_mask"] = std::move(mask);  // depth 영상 좌표 — 이 안의 깊이는 지웠다
    publish<srf::msgs::String>("object_detector/shapes", srf::msgs::String{report.dump()});
  }
  for (const auto& m : shapes) remove(name_of(m));  // 휘발성: 끄면 같이 지운다
}

void ObjectDetector::set_watch(bool on) {
  std::lock_guard<std::mutex> guard(watch_mutex_);
  if (watching_.load() == on) return;
  watching_.store(on);
  for (auto& t : watchers_) t.join();
  watchers_.clear();
  if (on) {
    for (int i = 0; i < kInFlight; ++i) {
      watchers_.emplace_back([this] { watch_loop(); });
    }
  }
  publish_status("");
}

void ObjectDetector::set_lock(std::optional<std::string> category) {
  std::lock_guard<std::mutex> lock(mutex_);
  lock_ = std::move(category);
}

void ObjectDetector::publish_status(std::optional<std::string> error) {
  srf::Json out = srf::Json::object();
  out["watching"] = watching_.load();
  {
    std::lock_guard<std::mutex> lock(mutex_);
    out["detect_url"] = options_.detect_url;
    const auto at = options_.detect_url.find("/detect/");
    out["model"] = at == std::string::npos ? "" : options_.detect_url.substr(at + 8);  // 고른 검출기 모델 (없으면 "" — 검출 요청이 400)
    if (error) status_error_ = *error;
    out["error"] = status_error_;
    out["server"] = srf::Json::parse(server_).value_or(srf::Json());
    out["servers"] = srf::Json::parse(servers_).value_or(srf::Json::object());
    out["chosen"] = server_base(options_.detect_url);  // 지금 쓰는 서버
    srf::Json rate = srf::Json::object(), round = srf::Json::object();
    rate["realsense"] = rate_rs_.shown_rate;
    round["realsense"] = rate_rs_.shown_ms;
    out["rate"] = rate;
    out["round_ms"] = round;
    srf::Json last = srf::Json::object();
    {
      srf::Json one = srf::Json::object();
      one["at"] = rate_rs_.last_at_ms;
      one["ms"] = rate_rs_.last_ms;
      one["body"] = rate_rs_.last_body;
      last["realsense"] = one;
    }
    out["last"] = last;
    srf::Json stats = srf::Json::object();
    {
      srf::Json one = srf::Json::object();
      one["requests"] = static_cast<std::int64_t>(rate_rs_.requests);
      one["sent_kb"] = std::round(rate_rs_.sent_bytes / 1024.0);
      one["responses"] = static_cast<std::int64_t>(rate_rs_.responses);
      one["mean_ms"] = rate_rs_.responses ? std::round(rate_rs_.response_ms / static_cast<double>(rate_rs_.responses)) : 0.0;
      stats["realsense"] = one;
    }
    out["stats"] = stats;
  }
  publish<srf::msgs::String>("object_detector/status", srf::msgs::String{out.dump()}, srf::QOS_LATCHED);
}

void ObjectDetector::watch_loop() {
  std::string last_error;
  while (watching_.load()) {
    std::string error;
    const auto t0 = std::chrono::steady_clock::now();
    const bool done = look(error);
    const auto t1 = std::chrono::steady_clock::now();
    bool show = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      auto& r = rate_rs_;
      if (done) ++r.frames, r.round_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
      const double span = std::chrono::duration<double>(t1 - r.window).count();
      if (span >= 2.0) {  // 2 s 마다 장/s · 평균 왕복을 status 로
        r.shown_rate = std::round(r.frames / span * 10.0) / 10.0;
        r.shown_ms = r.frames ? std::round(r.round_ms / r.frames) : 0.0;
        r.frames = 0;
        r.round_ms = 0.0;
        r.window = t1;
        show = true;
      }
    }
    if (error != last_error) {  // 검출기가 끊기면 한 번만 알린다
      if (!error.empty()) logger().warn("ObjectDetector: [realsense] %s", error.c_str());
      last_error = error;
      show = true;
    }
    if (show) publish_status(error);
    if (!done) std::this_thread::sleep_for(std::chrono::milliseconds(error.empty() ? 10 : 500));
  }
}

bool ObjectDetector::look(std::string& error) {
  const auto claimed_at = std::chrono::steady_clock::now();
  detector::Frame frame;
  std::optional<std::string> lock_on;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!(color_seen_ && depth_seen_)) return false;
    auto& r = rate_rs_;
    if (color_.header.stamp <= r.claimed) return false;  // 새 영상이 아직 없다 (또는 다른 스레드가 맡았다)
    r.claimed = color_.header.stamp;
    frame.color = color_;
    frame.depth = *std::min_element(depths_.begin(), depths_.end(), [&](const auto& a, const auto& b) {
      return std::abs(a.header.stamp - color_.header.stamp) < std::abs(b.header.stamp - color_.header.stamp);
    });
    lock_on = lock_;  // 트래킹이 쥔 트랙 id
  }
  frame.model = options_.camera;
  // 영상 시각의 TF (없으면 가장 최근) — 영상은 ~0.5 s 전이라 최신 TF 로 팔 · 그리퍼를 투영하면 팔이 움직일 때 튀었다 (노란 + 가 화면 밖까지)
  //   영상이 TF 보다 몇 ms 앞서면 그 시각 TF 가 올 때까지 (모두 합쳐 0.1 s 까지) 기다리고, 그래도 없으면 가장 최근 자세
  const auto tf_wait_until = std::chrono::steady_clock::now() + std::chrono::milliseconds(100);
  const auto tf_at = [&](const std::string& parent, const std::string& child) {
    for (;;) {
      try {
        return tf_buffer_.lookup_transform(parent, child, frame.color.header.stamp).transform;
      } catch (const std::exception&) {
        if (std::chrono::steady_clock::now() >= tf_wait_until) return tf_buffer_.lookup_transform(parent, child).transform;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
    }
  };
  bool has_tf = true;
  try {
    const auto at = [&](const std::string& child) { return tf_at("base_link", child); };
    frame.base_from_camera = at(options_.camera_frame);
    frame.base_from_depth = at(options_.depth_frame);
    frame.tcp = at("end_effector_link").translation;
    frame.gripper_z = frame.tcp->z;
  } catch (const std::exception&) {
    has_tf = false;  // TF 가 없으면 3D 없이 상자만 낸다
  }
  // 찍은 때 TF 묶음 → 요청 meta (서버가 그대로 돌려준다). 답이 오면 frame 에 든 이 값으로 마커를 찍는다
  if (has_tf) {
    try {
      frame.map_from_base = tf_at("map", "base_link");
    } catch (const std::exception&) {  // 지도 TF 가 아직 없다 (SLAM 시작 직후)
    }
  }
  srf::Json meta = srf::Json::object();
  meta["stamp"] = frame.color.header.stamp;
  if (has_tf) {
    const auto pose = [](const srf::msgs::Transform& t) {
      srf::Json j = srf::Json::array();
      for (const double v : {t.translation.x, t.translation.y, t.translation.z, t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w}) j.push(v);
      return j;
    };
    srf::Json tf = srf::Json::object();  // [x, y, z, qx, qy, qz, qw]
    tf["base_link<-" + options_.camera_frame] = pose(frame.base_from_camera);
    if (frame.base_from_depth) tf["base_link<-" + options_.depth_frame] = pose(*frame.base_from_depth);
    if (frame.map_from_base) tf["map<-base_link"] = pose(*frame.map_from_base);
    if (frame.tcp) tf["base_link<-end_effector_link"] = pose(srf::msgs::Transform{*frame.tcp, {0.0, 0.0, 0.0, 1.0}});
    meta["tf"] = tf;
  }
  const auto request = detector::detect_request(frame.color, std::nullopt, 0.0, 0.0, &meta);
  const auto sent = std::chrono::steady_clock::now();
  const double sent_at_ms = std::chrono::duration<double, std::milli>(std::chrono::system_clock::now().time_since_epoch()).count();
  const std::string url = detect_url();
  const auto response = srf::http::post(url, request.content_type, request.body, options_.detect_timeout);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& r = rate_rs_;
    ++r.requests;
    r.sent_bytes += static_cast<double>(request.body.size());
    r.last_at_ms = sent_at_ms, r.last_ms = std::round(std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - sent).count());
    r.last_body = !response.body.empty() ? response.body.substr(0, 8192) : "(응답 없음) " + response.error;
    if (response.ok) ++r.responses, r.response_ms += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - sent).count();
  }
  if (!response.ok) {
    error = "검출기 서버(" + url + "): " + (response.error.empty() ? "http " + std::to_string(response.status) : response.error);
    return false;
  }
  const std::string body = response.body;
  auto seen = detector::parse_detect_reply(body, error);
  if (!seen) return false;
  if (frame.color.width > 0 && frame.color.height > 0)  // 서버 윤곽은 영상 px → 다른 좌표처럼 0~1000
    for (auto& d : seen->objects)
      for (const auto& p : d.raw["polygon"].as_array())
        if (p.is_array() && p.as_array().size() >= 2)
          d.polygon.push_back({p.as_array()[0].as_double() * 1000.0 / frame.color.width, p.as_array()[1].as_double() * 1000.0 / frame.color.height});
  // 시뮬레이터만: 실기 검출처럼 늦게 · 덜 · 헷갈리게 (실기 2026-12-08 측정 — simulator/main.cpp)
  if (options_.item_drop_rate > 0.0 || options_.item_flip_rate > 0.0) {
    thread_local std::mt19937 rng(static_cast<std::uint32_t>(std::hash<std::thread::id>{}(std::this_thread::get_id())));
    std::uniform_real_distribution<double> u(0.0, 1.0);
    static const std::array<std::string, 3> kItems{"can", "pet", "paper"};
    std::vector<detector::Detection> kept;
    for (auto& d : seen->objects) {
      const auto it = std::find(kItems.begin(), kItems.end(), d.category);
      if (it != kItems.end()) {
        if (u(rng) < options_.item_drop_rate) continue;
        if (u(rng) < options_.item_flip_rate) d.category = kItems[(static_cast<std::size_t>(it - kItems.begin()) + 1 + (u(rng) < 0.5 ? 0 : 1)) % 3];
      }
      kept.push_back(std::move(d));
    }
    seen->objects = std::move(kept);
  }
  // 손목 RealSense 에 비친 자기 그리퍼: 지금 벌림의 측정 다각형 안에 대부분 든 검출은 버린다 — 발행하지 않는다 (viz 에는 ignore_mask 다각형만)
  std::vector<detector::Polygon> ignore;
  double ignore_grip = 0.0;
  if (has_tf && !gripper_mask_.empty()) {
    try {
      const double grip = tf_at("link5", "gripper_left_link").translation.y - 0.021;  // URDF: 관절 원점 y 0.021, 축 +y
      ignore = gripper_mask_.at(grip);
      ignore_grip = grip;
      std::erase_if(seen->objects, [&](const detector::Detection& d) { return detector::covered(d.bbox, ignore, d.polygon) >= ignore_realsense_.mask_cover; });  // 윤곽이 있으면 윤곽 안만 센다
    } catch (const std::exception&) {
    }
  }
  // 클래스별: 너무 작은 상자 (먼 · 헛 검출) · 버리기로 한 클래스도 버린다
  std::erase_if(seen->objects, [&](const detector::Detection& d) { return ignore_realsense_.drop(d.category, d.label, (d.bbox[2] - d.bbox[0]) * (d.bbox[3] - d.bbox[1])); });
  if (options_.min_latency > 0.0) std::this_thread::sleep_until(claimed_at + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(options_.min_latency)));

  std::vector<Sighting> sightings;  // 이 영상의 물품·박스 (base_link) → 지도 마커
  std::vector<srf::Json> objects;   // seen 의 objects — 트랙 id 를 붙인 뒤 싣는다
  srf::Json out = srf::Json::object();
  out["camera"] = "realsense";
  out["stamp"] = frame.color.header.stamp;
  // 팔 링크를 화면 좌표 (0~1000) 로: 링크 원점 사이를 8 점씩 — 검출 상자가 팔 위에 앉았는지 본다
  std::vector<std::array<double, 2>> arm_pixels;
  if (has_tf) {
    static const std::array<const char*, 5> kChain{"link2", "link3", "link4", "link5", "end_effector_link"};
    std::vector<srf::msgs::Vector3> joints;
    try {
      for (const auto* link : kChain) joints.push_back(tf_at("base_link", link).translation);
      for (const auto* finger : {"gripper_left_link", "gripper_right_link"}) {
        const auto f = tf_at("base_link", finger).translation;
        for (int k = 0; k <= 8; ++k) {
          const double s = k / 8.0;
          const srf::msgs::Vector3 p{joints.back().x + s * (f.x - joints.back().x), joints.back().y + s * (f.y - joints.back().y), joints.back().z + s * (f.z - joints.back().z)};
          if (const auto at = detector::project(frame, p)) arm_pixels.push_back(*at);
        }
      }
      for (std::size_t i = 1; i < joints.size(); ++i)
        for (int k = 0; k <= 8; ++k) {
          const double s = k / 8.0;
          const srf::msgs::Vector3 p{joints[i - 1].x + s * (joints[i].x - joints[i - 1].x), joints[i - 1].y + s * (joints[i].y - joints[i - 1].y), joints[i - 1].z + s * (joints[i].z - joints[i - 1].z)};
          if (const auto at = detector::project(frame, p)) arm_pixels.push_back(*at);
        }
    } catch (const std::exception&) {
    }
  }
  // 박스 자리 (이 장): 자기 팔 위가 아닌 obstacle 검출마다. 상자 아래 끝의 바닥 투영 + 반 깊이. 화면 가장자리에 잘린 상자는 아래 끝이 박스 끝이 아니라
  //   (31 cm 까지 틀렸다, 2026-12-10 시뮬) depth 덩어리 (바닥 위 45 cm 까지) 가운데 (보이는 면에서 시선 쪽으로 반 깊이) 로, 덩어리도 박스만 하지 않으면 버린다
  //   solid: 덩어리가 박스만 하다 (폭 12 cm · 높이 16 cm 넘음) — 물품을 박스로 부른 것이 아니다
  struct BoxSpot {
    srf::msgs::Vector3 at;
    double ray = 0.0;
    bool solid = false;
  };
  const auto on_arm = [&](const detector::Detection& d) {
    // 자기 팔·그리퍼: TF 로 팔 링크 (link2 → … → 손끝 · 두 손가락) 를 화면에 그려 그 선 위 점이 상자 안에 둘 넘게 들면 버린다
    //   (실기 2026-12-08: 앞으로 뻗은 팔을 박스로 불러 마커가 로봇을 따라다녔다 — 사용자: "TF 확인해서 매니퓰레이터 · 그리퍼는 알아서 걸러라")
    return std::count_if(arm_pixels.begin(), arm_pixels.end(), [&](const auto& a) { return a[0] >= d.bbox[0] && a[0] <= d.bbox[2] && a[1] >= d.bbox[1] && a[1] <= d.bbox[3]; }) >= 2;
  };
  std::map<const detector::Detection*, std::optional<BoxSpot>> box_spots;
  if (has_tf) {
    const auto camera = frame.base_from_camera.translation;
    for (const auto& d : seen->objects) {
      if (d.category != "obstacle" || on_arm(d)) continue;
      auto& spot = box_spots[&d];
      const auto shape = detector::locate_shape(frame, d.bbox, 0.10, 0.45);
      const bool solid = shape && shape->pixels > 0 && (std::max(shape->footprint[0], shape->footprint[1]) >= 0.12 || 2.0 * shape->center.z + 0.02 >= 0.16);  // center.z = (윗면 + 바닥) / 2
      if (d.bbox[0] > 5.0 && d.bbox[2] < 995.0 && d.bbox[3] < 995.0) {  // 다 보인다: 아래 끝이 박스 끝 (depth 덩어리 가운데보다 맞다 — 시뮬 중앙값 1.5 vs 5 cm)
        if (const auto floor = detector::floor_point(frame, 0.5 * (d.bbox[0] + d.bbox[2]), d.bbox[3])) {
          const double ray = std::atan2(floor->y - camera.y, floor->x - camera.x);
          spot = BoxSpot{{floor->x + 0.10 * std::cos(ray), floor->y + 0.10 * std::sin(ray), 0.1025}, ray, solid};
        }
      } else if (solid) {
        spot = BoxSpot{{shape->center.x, shape->center.y, 0.1025}, std::atan2(shape->center.y - camera.y, shape->center.x - camera.x), true};
      }
    }
  }
  // 이 장의 박스 위 물품: 상자 대부분 (60 %) 이 박스 상자 안이고 3D 가 그 박스 20 cm 안 — 박스 모서리를 pet · paper 로 부른 것 (2026-12-10 시뮬: 박스 위 헛 물품 마커 6번 중 5번)
  const auto on_box = [&](const detector::Detection& d, const srf::msgs::Vector3& at) {
    return std::any_of(box_spots.begin(), box_spots.end(), [&](const auto& kv) {
      const auto& b = kv.first->bbox;
      const double w = std::max(0.0, std::min(d.bbox[2], b[2]) - std::max(d.bbox[0], b[0])), h = std::max(0.0, std::min(d.bbox[3], b[3]) - std::max(d.bbox[1], b[1]));
      return kv.second && w * h >= 0.6 * d.area() && std::hypot(at.x - kv.second->at.x, at.y - kv.second->at.y) < 0.20;
    });
  };
  for (const auto& d : seen->objects) {
    srf::Json o = d.raw.is_object() ? d.raw : srf::Json::object();  // 서버가 낸 것은 다 싣고, 엔진이 아는 것 (상자 · 3D …) 은 아래에서 덮는다
    if (!d.polygon.empty()) {  // 0~1000 (서버 raw 의 px 를 덮는다)
      srf::Json polygon = srf::Json::array();
      for (const auto& p : d.polygon) polygon.push(numbers({p[0], p[1]}, 1));
      o["polygon"] = std::move(polygon);
    }
    o["category"] = d.category;
    o["label"] = d.label;
    o["bbox"] = box_json(d.bbox);
    if (d.image_angle_deg) {  // 화면 속 긴 축 (도) — 기울기
      o["angle"] = *d.image_angle_deg;
      o["angle_confidence"] = d.image_angle_confidence;
    }
    const bool item = d.category == "can" || d.category == "pet" || d.category == "paper";
    // 깊이로 3D (RealSense 물품): 바닥 위 덩어리의 중심 · 긴 축 · 크기
    if (has_tf && item) {
      if (const auto shape = detector::locate_shape(frame, d.bbox, kItemRadius)) {
        o["base"] = numbers({shape->center.x, shape->center.y, shape->center.z}, 3);
        // 상자 가운데를 물체 중심 높이 수평면에 투영한 자리 (base_link) — 투명 페트는 깊이가 끝 (뚜껑 · 라벨) 조각만 나와 가운데가 8 cm 틀렸다, 컬러 상자는 병 전체 (사용자 2026-12-14)
        if (const auto fp = detector::floor_point(frame, 0.5 * (d.bbox[0] + d.bbox[2]), 0.5 * (d.bbox[1] + d.bbox[3]), std::max(0.0, shape->center.z)))
          o["base_bbox"] = numbers({fp->x, fp->y, fp->z}, 3);
        Sighting s{d.category, d.label, shape->center, 0.0, {}, static_cast<int>(objects.size())};
        if (shape->pixels > 0) {
          o["axis_yaw"] = std::round(shape->axis_yaw / kDeg * 10.0) / 10.0;
          o["elongation"] = std::round(shape->elongation * 100.0) / 100.0;
          o["size"] = numbers({shape->footprint[0], shape->footprint[1]}, 3);
          s.yaw = shape->axis_yaw;
          const double w = std::clamp(shape->footprint[0], 0.03, 0.25);
          s.scale = {w, shape->elongation > 1.5 ? std::max(0.03, w / shape->elongation) : w, std::clamp(shape->footprint[1], 0.03, 0.25)};
        }
        // 서 있나 누웠나 (사용자 2026-12-11: 마커에 방향까지): 덩어리 가운데 높이로 윗면 (base_link 바닥 -0.01) — 8 cm 넘으면 서 있다 (캔 선 10 · 누움 5 cm)
        s.pose = 2.0 * shape->center.z + 0.01 >= kStandingTopM ? "standing" : "lying";
        o["pose"] = s.pose;
        if (shape->pixels > 0 && shape->elongation >= kLyingElongation) {  // depth 덩어리가 길쭉하다 — 그 긴 축
          s.yaw_known = true;
          s.length = std::max(shape->footprint[0], shape->footprint[1]);
        } else if (s.pose == "lying" && d.image_angle_deg && d.image_angle_confidence >= kAngleConfidenceMin) {
          // 덩어리로 못 잼 → 검출 모델의 화면 각도를 물체 높이 바닥면으로 투영 (상자 가운데와 그 축으로 30 화소 옮긴 점)
          const double a = *d.image_angle_deg * kDeg, cx = 0.5 * (d.bbox[0] + d.bbox[2]), cy = 0.5 * (d.bbox[1] + d.bbox[3]);
          const double w = std::max(1.0, static_cast<double>(frame.color.width)), h = std::max(1.0, static_cast<double>(frame.color.height));
          const auto f0 = detector::floor_point(frame, cx, cy, shape->center.z);
          const auto f1 = detector::floor_point(frame, cx + 30.0 * std::cos(a) * 1000.0 / w, cy + 30.0 * std::sin(a) * 1000.0 / h, shape->center.z);
          if (f0 && f1) s.yaw = std::atan2(f1->y - f0->y, f1->x - f0->x), s.yaw_known = true;
        }
        if (s.yaw_known) o["axis_yaw"] = std::round(s.yaw / kDeg * 10.0) / 10.0;
        // 물품이 이렇게 클 수 없다 (박스를 잘못 본 것) · 이 장의 박스 위 — 마커로는 올리지 않는다
        if (on_box(d, shape->center)) o["on_box"] = true;
        else if (std::max(shape->footprint[0], shape->footprint[1]) <= kItemMaxSize) sightings.push_back(s);
      }
    } else if (has_tf && d.category == "obstacle") {
      //   물품은 팔 위여도 빼지 않는다 (쥐려는 것이 손가락 사이에 있다) — 박스만 거른다 (on_arm → box_spots 에 없다)
      const auto spot = box_spots.find(&d);
      if (spot == box_spots.end()) continue;
      if (spot->second) {
        Sighting s{d.category, d.label, spot->second->at, spot->second->ray, {0.20, 0.30, 0.205}, static_cast<int>(objects.size()), spot->second->solid};  // 박스 20 x 30 x 20.5 cm (실측)
        o["base"] = numbers({s.at.x, s.at.y, s.at.z}, 3);
        sightings.push_back(s);
      }
    }
    objects.push_back(std::move(o));
  }
  out["ignore_mask"] = srf::Json::array();  // 다각형마다 [[u, v], ...] (0~1000)
  out["ignore_grip_mm"] = std::round(ignore_grip * 10000.0) / 10.0;  // 그때 그리퍼 벌림 — viz 라벨
  for (const auto& poly : ignore) {
    srf::Json p = srf::Json::array();
    for (const auto& q : poly) p.push(numbers({q[0], q[1]}, 0));
    out["ignore_mask"].push(std::move(p));
  }
  out["tags"] = srf::Json::array();
  for (const auto& t : seen->tags) {
    srf::Json o = srf::Json::object();
    o["id"] = static_cast<std::int64_t>(t.id);
    o["bbox"] = box_json(t.bbox);
    out["tags"].push(std::move(o));
  }
  if (has_tf) {
    try {  // 그리퍼 끝이 화면에 비친 자리 (카메라는 그리퍼 옆에 있다)
      const auto tcp = *frame.tcp;  // 찍은 때 TF 묶음
      if (const auto at = detector::project(frame, tcp)) out["gripper"] = numbers({(*at)[0], (*at)[1]}, 0);
    } catch (const std::exception&) {
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    auto& r = rate_rs_;
    if (frame.color.header.stamp <= r.published) return true;  // 뒤에 찍힌 영상의 답이 먼저 나갔다 — 옛 답은 버린다
    r.published = frame.color.header.stamp;
  }
  MarkUpdate marks;
  if (has_tf) marks = update_marks(frame, sightings, ignore, objects);
  out["objects"] = srf::Json::array();
  for (auto& o : objects) {
    if (lock_on && o["track"].is_object() && std::to_string(o["track"]["id"].as_int(-1)) == *lock_on) o["locked"] = true;  // viz LOCK
    out["objects"].push(std::move(o));
  }
  publish<srf::msgs::String>("object_detector/seen", srf::msgs::String{out.dump()});
  if (!marks.tracks.empty()) publish<srf::msgs::String>("object_detector/tracks", srf::msgs::String{marks.tracks}, srf::QOS_LATCHED);
  // YOLO 트랙은 지도 마커 (item_* · box_*) 로 올리지 않는다 (사용자 2026-12-13): YOLO 는 집기 전에 무슨 물건인지 확인하는 데만 쓴다.
  //   물체 자리 · 모양은 깊이 형태 마커 (shape_*, shape_loop) 가 맡는다. 트랙 목록 (object_detector/tracks) · 화면 검출 (seen) 은 그대로 — 트래킹이 쓴다
  return true;
}

// 이 영상의 검출 (base_link, 영상 시각) → 지도 (영상 시각의 map←base_link) → 트랙 (마커) 합치기 → map_marker 에 바로 (휘발성)
ObjectDetector::MarkUpdate ObjectDetector::update_marks(const detector::Frame& frame, std::vector<Sighting> sightings,
                                                        const std::vector<detector::Polygon>& ignore, std::vector<srf::Json>& objects) {
  MarkUpdate result;
  if (!frame.map_from_base) return result;  // 지도 TF 가 아직 없다 (SLAM 시작 직후)
  const srf::msgs::Transform map_from_base = *frame.map_from_base;  // 찍은 때 TF 묶음 (보낼 때 찍어 둔 것)
  const srf::msgs::Vector3 tcp = frame.tcp.value_or(srf::msgs::Vector3{0.0, 0.0, 10.0});
  const double base_yaw = srf::tfmath::yaw_of(map_from_base.rotation);
  std::vector<srf::msgs::MapZone> bins, cells;
  std::optional<srf::msgs::OccupancyGrid> map;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    for (const auto& z : markers_.zones) {
      if (z.kind == "bin") bins.push_back(z);
      if (z.kind == "cell") cells.push_back(z);
    }
    map = map_;
  }
  // 벽 칸에 겹치거나, 어느 cell 구역에도 없으면 (벽 너머 — 지도 바깥쪽은 빈 칸으로 칠해져 있다) 버린다
  const auto off_floor = [&](double x, double y) {
    if (map && !detector::on_floor(*map, x, y)) return true;
    // cell 둘레 25 cm 까지는 둔다 — 회수통 앞 (cell 밖 · 벽 안) 으로 밀려난 물품까지 버려 못 찾았다 (seed 4)
    return !cells.empty() && std::none_of(cells.begin(), cells.end(), [&](const auto& z) {
      const double yaw = srf::tfmath::yaw_of(z.pose.orientation), dx = x - z.pose.position.x, dy = y - z.pose.position.y;
      const double u = std::cos(yaw) * dx + std::sin(yaw) * dy, v = -std::sin(yaw) * dx + std::cos(yaw) * dy;
      return std::abs(u) <= z.size.x / 2.0 + 0.25 && std::abs(v) <= z.size.y / 2.0 + 0.25;
    });
  };
  const auto to_map = [&](Sighting& s) {
    const auto p = srf::tfmath::apply(map_from_base, srf::msgs::Point{s.at.x, s.at.y, s.at.z});
    s.at = {p.x, p.y, s.at.z};
    s.yaw += base_yaw;
  };
  const auto in_bin = [&](const Sighting& s, double margin) {
    return std::any_of(bins.begin(), bins.end(), [&](const auto& z) {
      if (margin <= 0.0) return srf::nodes::zone_contains(z, s.at.x, s.at.y);
      return std::hypot(s.at.x - z.pose.position.x, s.at.y - z.pose.position.y) < margin;
    });
  };
  std::vector<srf::msgs::Vector3> boxes, items;  // 이미 올린 박스 · 물품 마커 자리
  {
    std::lock_guard<std::mutex> guard(marks_mutex_);
    for (const auto& m : marks_)
      if (m.seen >= 3 && m.name.empty()) (m.category == "obstacle" ? boxes : items).push_back(m.at);  // 세 번 넘게 본 것만
  }
  std::vector<Sighting> keep;
  for (auto s : sightings) {
    // 깊이로 잰 크기가 상자만 하면 물품이 아니다 (seed 8: 골판지 상자 21×21×25 cm 를 paper 로 불러 lock on 을 열 번 넘게 했다) — 물품은 페트 서 있어도 높이 ~15 cm
    if (s.category != "obstacle" && (std::max(s.scale.x, s.scale.y) > 0.16 || s.scale.z > 0.22)) s.category = "obstacle";
    bool item = s.category != "obstacle";
    const auto& b = s.at;  // 아직 base_link
    if (b.x > -0.217 && b.x < 0.09 && std::abs(b.y) < 0.16) continue;  // 로봇 몸 위 (상판에 떨어진 것 · 자기 몸)
    if (item && std::hypot(b.x - tcp.x, b.y - tcp.y) < 0.10) continue;  // 그리퍼에 쥔 것 · 쥐려는 것
    to_map(s);
    // 박스 마커 20 cm 안의 물품은 박스를 물품으로 부른 것이다 (검출기 v11: 박스 둘레에 paper 헛마커가 생겼다 지워졌다 — seed 20 에서 7번 lock on 헛수고,
    //   2026-12-10: 박스 모서리를 pet · paper 로 — 종류 가리지 않는다). paper 는 골판지라 박스로 센다, 다른 것은 버린다. 12 cm 로는 헛마커가 14~19 cm 에 남았다 (seed 22)
    if (item && std::any_of(boxes.begin(), boxes.end(), [&](const auto& o) { return std::hypot(s.at.x - o.x, s.at.y - o.y) < 0.20; })) {
      if (s.category != "paper") continue;
      s.category = "obstacle";
      item = false;
    }
    // 물품 마커 15 cm 안의 박스는 그 물품을 박스로 부른 것이다 (2026-12-09 시뮬: 캔 자리에 box_8 이 섰다 — 앞에 박스가 없다).
    //   depth 덩어리가 박스만 하면 (solid) 박스가 맞다 — 그 물품 마커가 박스 위 헛것 (아래에서 지운다). 예전엔 박스 검출을 버려 박스 트랙이 끊겼다
    if (!item && !s.solid && std::any_of(items.begin(), items.end(), [&](const auto& o) { return std::hypot(s.at.x - o.x, s.at.y - o.y) < 0.15; })) continue;
    if (off_floor(s.at.x, s.at.y)) continue;  // 지도 밖 · 벽 속 (깊이 헛것 · 벽 너머)
    if (item && in_bin(s, 0.0)) continue;  // 회수통 안 (이미 넣은 것)
    keep.push_back(s);
  }
  {  // YOLO 종류를 형태 마커에 표로 (사용자 2026-12-14): 검출 가운데가 그 마커 바닥 상자 (3 cm 여유) 안일 때만, 한 장에 마커마다 한 표 — 형태 마커 곁이 아닌 검출은 버린다.
    //   20 cm 안 가장 가까운 것으로 세면 상자 바로 옆 페트에 상자 표가 섞여 pet ↔ box 로 뒤집혔다 (217 : 216 표). 2 표 이상 · 2 등보다 많으면 그 마커의 종류 (상자는 box).
    //   lock on 한 것은 미션 (접근(depth)) 이 가까이서 센다 — 건드리지 않는다
    std::lock_guard<std::mutex> lock(shape_class_mutex_);
    std::set<std::string> voted;
    for (const auto& s : keep) {
      const std::string* best = nullptr;
      double near = 1e9;
      for (const auto& [name, at] : shape_at_) {
        const auto& [pose, scale] = at;
        const double yaw = srf::tfmath::yaw_of(pose.orientation), dx = s.at.x - pose.position.x, dy = s.at.y - pose.position.y;
        if (std::abs(std::cos(yaw) * dx + std::sin(yaw) * dy) > scale.x / 2 + 0.03 || std::abs(-std::sin(yaw) * dx + std::cos(yaw) * dy) > scale.y / 2 + 0.03) continue;
        if (const double d = std::hypot(dx, dy); d < near) near = d, best = &name;
      }
      if (best == nullptr || *best == shape_lock_ || !voted.insert(*best).second) continue;
      auto& v = shape_votes_[*best];
      ++v[s.category == "obstacle" ? "box" : s.category];
      std::string top;
      int first = 0, second = 0;
      for (const auto& [k, n] : v) {
        if (n > first) second = first, first = n, top = k;
        else if (n > second) second = n;
      }
      // 1 등이 2 등의 1.5 배 넘을 때만 그 종류, 비슷하면 모른다 (종류를 비운다 — 대상에서 빠지지 않고 다가가 접근(depth) 이 가까이서 센다).
      //   pet 82 : box 81 표로 뒤집히다 box 로 적힌 순간 분리수거가 상자로 보고 안 갔다 (사용자 2026-12-14)
      const auto it = shape_class_.find(*best);
      if (first >= 2 && first * 2 > second * 3) {
        if (it == shape_class_.end() || it->second != top) {
          shape_class_[*best] = top;
          logger().info("ObjectDetector: [형태] %s 종류 = %s (YOLO %d 표 · 2 등 %d 표)", best->c_str(), top.c_str(), first, second);
        }
      } else if (it != shape_class_.end() && first >= 2) {
        logger().info("ObjectDetector: [형태] %s 종류를 모른다로 (YOLO 1 등 %s %d 표 · 2 등 %d 표 — 비슷하다)", best->c_str(), top.c_str(), first, second);
        shape_class_.erase(it);
      }
    }
  }
  const auto base_from_map = srf::tfmath::inverse(map_from_base);
  const auto camera = frame.base_from_camera.translation;
  std::lock_guard<std::mutex> guard(marks_mutex_);
  std::vector<std::string> off;  // 이미 올린 것 중 지도 밖 · 벽 속 (지도를 바꿨다 · 밀려 나갔다) · 로봇 몸 자리 → 지운다
  for (std::size_t k = marks_.size(); k-- > 0;) {
    if (!marks_[k].name.empty()) continue;  // 기억 마커는 자동으로 지우지 않는다
    // 몸이 지금 그 자리에 있으면 거기 물체는 없다 (밀어냈거나 헛것). 카메라 0.3 m 안 · 화면 밖이라 아래 놓침으로는 영영 안 지워졌다
    //   (실기 2026-12-09: 로봇 밑에 박스 마커가 남았다 — 사용자 "앞에 박스도 없는데 박스가 마커에 있네")
    const auto b = srf::tfmath::apply(base_from_map, marks_[k].at);
    const bool under_robot = b.x > -0.217 && b.x < 0.09 && std::abs(b.y) < 0.16;
    // depth 로 박스만 한 박스 검출 15 cm 안의 물품 마커는 박스 위 헛것
    const bool on_solid_box = marks_[k].category != "obstacle" && std::any_of(keep.begin(), keep.end(), [&](const Sighting& s) {
      return s.solid && s.category == "obstacle" && std::hypot(s.at.x - marks_[k].at.x, s.at.y - marks_[k].at.y) < 0.15;
    });
    if (!under_robot && !on_solid_box && !off_floor(marks_[k].at.x, marks_[k].at.y)) continue;
    off.push_back(detector::mark_name(marks_[k]));
    marks_.erase(marks_.begin() + static_cast<std::ptrdiff_t>(k));
  }
  // 실기 검출은 영상마다 깜빡인다 (3장 중 1장) — 장 수로 놓침을 세면 진짜 물체 마커가 지워졌다 생겼다를 되풀이했다 (9 분에 450 번).
  //   그래서 놓친 장은 depth 로 그 자리를 본다: 덩어리가 있으면 본 것, 바닥만 보이면 빈 자리 증거, 모르면 시간 · 본 비율로만 (object_marks.hpp)
  const double stamp = frame.color.header.stamp;
  const double aspect = frame.color.height > 0 ? static_cast<double>(frame.color.width) / frame.color.height : 16.0 / 9.0;
  const double focal = 1000.0 / (2.0 * std::tan(options_.camera.color_hfov_deg * kDeg / 2.0));  // m/거리 → 화면 가로 (0~1000)
  auto changes = detector::merge_marks(marks_, next_mark_id_, keep, [&](const detector::Mark& m) {
    // 보여야 할 자리: 화면 안 (가장자리 6 % 빼고) · 카메라에서 0.3 ~ 1.2 m (박스는 커서 2.0 m) · 그리퍼 마스크에 안 가림
    const auto p = srf::tfmath::apply(base_from_map, srf::msgs::Point{m.at.x, m.at.y, m.at.z});
    const double distance = std::hypot(p.x - camera.x, p.y - camera.y);
    const bool box = m.category == "obstacle";
    const auto at = detector::project(frame, srf::msgs::Vector3{p.x, p.y, p.z});
    if (!(at && (*at)[0] >= 60.0 && (*at)[0] <= 940.0 && (*at)[1] >= 60.0 && (*at)[1] <= 940.0 && distance >= 0.3 && distance <= (box ? 2.0 : 1.2)))
      return detector::View::hidden;
    // 화면에 비칠 상자 (TF 예측): 마커 크기를 거리로 화면에 — lock on 이 쓰던 덩어리 다시 찾기 창과 같은 여유 (0.65 배, 40 이상)
    const double hw = std::max(40.0, 0.65 * focal * std::max({m.scale.x, m.scale.y, box ? 0.20 : 0.06}) / distance), hh = hw * aspect;
    const std::array<double, 4> window{std::max(0.0, (*at)[0] - hw), std::max(0.0, (*at)[1] - hh), std::min(1000.0, (*at)[0] + hw), std::min(1000.0, (*at)[1] + hh)};
    const double masked = ignore.empty() ? 0.0 : detector::covered(window, ignore);
    if (masked >= ignore_realsense_.mask_cover) return detector::View::hidden;
    // 빈 바닥이라 말할 수 있는 창: 화면 안에 다 들고 그리퍼 마스크에 거의 (5 %) 안 걸린다 — 가장자리에 잘린 창 · 반쯤 가린 창은 물체가 창 밖에 있을 수 있다
    //   (2026-12-10 시뮬: 돌 때 · 화면 가장자리에서 진짜 물품 마커가 지워졌다)
    //   그런 창은 안 보이는 것으로 친다 (놓침 시간도 세지 않는다 — 검출기도 잘린 물체는 못 본다)
    if (!((*at)[0] - hw >= 0.0 && (*at)[1] - hh >= 0.0 && (*at)[0] + hw <= 1000.0 && (*at)[1] + hh <= 1000.0 && masked < 0.05)) return detector::View::hidden;
    detector::FindStats stats;
    const auto shape = detector::locate_shape(frame, window, box ? 0.0 : kItemRadius, box ? 0.45 : 0.25, &stats);
    if (shape && shape->pixels > 0) {
      if (std::hypot(shape->center.x - p.x, shape->center.y - p.y) < (box ? 0.25 : 0.08)) return detector::View::present;  // 검출기만 놓쳤다
      if (std::hypot(shape->center.x - camera.x, shape->center.y - camera.y) < distance - 0.10) return detector::View::unknown;  // 앞에 다른 것이 가렸다
    }
    // 덩어리가 없고 창 절반 넘게 depth 가 있다 → 그 자리에 바닥만 보인다 (값이 없으면 · 너무 가까우면 모른다)
    if (stats.window_pixels > 0 && stats.valid * 2 >= stats.window_pixels) return detector::View::empty;
    // 0.9 m 넘은 물품은 검출기가 자주 못 본다 — depth 로 모르면 놓침 시간을 세지 않는다 (2026-12-10 시뮬: 1 m 의 누운 종이 · 캔 마커가 지워졌다)
    return !box && distance > 0.9 ? detector::View::hidden : detector::View::unknown;
  }, stamp, options_.track);
  // seen 의 물체마다 붙은 트랙
  for (std::size_t i = 0; i < keep.size() && i < changes.ids.size(); ++i) {
    const auto m = std::find_if(marks_.begin(), marks_.end(), [&](const auto& k) { return k.id == changes.ids[i]; });
    if (m == marks_.end() || keep[i].object < 0 || keep[i].object >= static_cast<int>(objects.size())) continue;
    srf::Json t = srf::Json::object();
    t["id"] = static_cast<std::int64_t>(m->id);
    t["state"] = m->state;
    t["confidence"] = std::round(m->confidence * 100.0) / 100.0;
    objects[static_cast<std::size_t>(keep[i].object)]["track"] = std::move(t);
  }
  changes.removed.insert(changes.removed.end(), off.begin(), off.end());
  result.removed = std::move(changes.removed);
  auto& out = result.upsert;
  out.header = srf::msgs::Header{now(), "map"};
  for (const auto k : changes.changed)
    if (marks_[k].state != "tentative") out.markers.push_back(detector::map_marker(marks_[k]));  // 후보는 지도에 안 올린다 (확정 · 유지 · 기억만)
  if (stamp - tracks_at_ >= 0.2 || !result.removed.empty()) tracks_at_ = stamp, result.tracks = detector::tracks_json(marks_).dump();
  return result;
}

srf::Json ObjectDetector::tracks() {
  std::lock_guard<std::mutex> guard(marks_mutex_);
  return detector::tracks_json(marks_);
}

}  // namespace srf_recycling_ws
