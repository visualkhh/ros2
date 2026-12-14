#include "perception.hpp"


#include <algorithm>
#include <cmath>
#include <random>

#include "realsense_srf/align_depth.hpp"
#include "srf/tf/math.hpp"
#include "srf/util/base64.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws::detector {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kFloorZ = -0.010;  // base_link 가 바닥 위 1 cm

std::array<double, 4> box_of(const srf::Json& value) {
  const auto& a = value.as_array();
  if (a.size() != 4) return {0, 0, 0, 0};
  return {a[0].as_double(), a[1].as_double(), a[2].as_double(), a[3].as_double()};
}

// 컬러 화소 광선 → 깊이 화소 (두 카메라가 같은 자리·같은 방향이라고 본다: D435 color·depth 는 1.5 cm 떨어져 있다)
struct Pinhole {
  double c_fx = 0.0, d_fx = 0.0, d_fy = 0.0;
  double cw = 0.0, ch = 0.0;
  int dw = 0, dh = 0, step = 0;
  srf::msgs::Transform color_from_depth = srf::tfmath::kIdentity;  // 두 렌즈 사이 (D435 15 mm) — base_from_depth 가 없으면 같은 자리
};

std::optional<Pinhole> pinhole(const Frame& frame) {
  const auto& c = frame.color;
  const auto& d = frame.depth;
  if (d.encoding != "16UC1" || d.width == 0 || d.height == 0 || c.width == 0 || c.height == 0) return std::nullopt;
  Pinhole p;
  p.cw = c.width;
  p.ch = c.height;
  p.dw = static_cast<int>(d.width);
  p.dh = static_cast<int>(d.height);
  p.step = d.step > 0 ? static_cast<int>(d.step) : p.dw * 2;
  p.c_fx = (p.cw * 0.5) / std::tan(frame.model.color_hfov_deg * kPi / 360.0);
  p.d_fx = (p.dw * 0.5) / std::tan(frame.model.depth_hfov_deg * kPi / 360.0);
  p.d_fy = (p.dh * 0.5) / std::tan(frame.model.depth_vfov_deg * kPi / 360.0);
  if (frame.base_from_depth) p.color_from_depth = srf::tfmath::compose(srf::tfmath::inverse(frame.base_from_camera), *frame.base_from_depth);
  return p;
}

// 컬러 화소 (u, v) 를 컬러 광학 z 깊이에 둔 점 → 깊이 영상 화소 (렌즈 사이 15 mm 시차 포함)
std::array<double, 2> depth_pixel_of(const Pinhole& p, double u, double v, double z) {
  const auto d = srf::tfmath::apply(srf::tfmath::inverse(p.color_from_depth),
                                    srf::msgs::Vector3{(u - p.cw * 0.5) * z / p.c_fx, (v - p.ch * 0.5) * z / p.c_fx, z});
  return {p.dw * 0.5 + p.d_fx * d.x / d.z, p.dh * 0.5 + p.d_fy * d.y / d.z};
}

// bbox 가운데 (margin 만큼 안쪽) 에 비치는 깊이들 (컬러 광학 z, 0.10~2.5 m), 오름차순.
// 깊이 화소를 3D → 컬러 카메라로 옮겨 상자 안에 들어오는 것만 — 두 렌즈가 15 mm 떨어져 30 cm 에서 깊이 영상 16 px 어긋난다
std::vector<double> depths_in(const Frame& frame, const Pinhole& p, const std::array<double, 4>& bbox, double margin) {
  const double x0 = bbox[0] / 1000.0 * p.cw, y0 = bbox[1] / 1000.0 * p.ch, x1 = bbox[2] / 1000.0 * p.cw, y1 = bbox[3] / 1000.0 * p.ch;
  const double mx = (x1 - x0) * margin, my = (y1 - y0) * margin;
  // 찾을 깊이 영상 범위: 시차가 가장 큰 가까운 끝 (0.10 m) 과 먼 끝 (2.5 m) 의 상자를 합친다
  double lo_x = 1e9, hi_x = -1e9, lo_y = 1e9, hi_y = -1e9;
  for (const double z : {0.10, 2.5})
    for (const double u : {x0, x1})
      for (const double v : {y0, y1}) {
        const auto d = depth_pixel_of(p, u, v, z);
        lo_x = std::min(lo_x, d[0]), hi_x = std::max(hi_x, d[0]), lo_y = std::min(lo_y, d[1]), hi_y = std::max(hi_y, d[1]);
      }
  const int dx0 = std::max(0, static_cast<int>(lo_x) - 1), dx1 = std::min(p.dw - 1, static_cast<int>(hi_x) + 1);
  const int dy0 = std::max(0, static_cast<int>(lo_y) - 1), dy1 = std::min(p.dh - 1, static_cast<int>(hi_y) + 1);
  std::vector<double> out;
  for (int y = dy0; y <= dy1; ++y) {
    for (int x = dx0; x <= dx1; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * static_cast<std::size_t>(p.step) + static_cast<std::size_t>(x) * 2;
      const double z = (frame.depth.data[at] | (frame.depth.data[at + 1] << 8)) / 1000.0;
      if (z <= 0.0) continue;
      const auto c = srf::tfmath::apply(p.color_from_depth, srf::msgs::Vector3{(x - p.dw * 0.5) * z / p.d_fx, (y - p.dh * 0.5) * z / p.d_fy, z});
      if (c.z < 0.10 || c.z > 2.5) continue;
      const double u = p.cw * 0.5 + p.c_fx * c.x / c.z, v = p.ch * 0.5 + p.c_fx * c.y / c.z;
      if (u >= x0 + mx && u <= x1 - mx && v >= y0 + my && v <= y1 - my) out.push_back(c.z);
    }
  }
  std::sort(out.begin(), out.end());
  return out;
}

srf::msgs::Vector3 ray_point(const Frame& frame, const Pinhole& p, double u, double v, double z) {
  const srf::msgs::Vector3 optical{(u - p.cw * 0.5) * z / p.c_fx, (v - p.ch * 0.5) * z / p.c_fx, z};
  return srf::tfmath::apply(frame.base_from_camera, optical);
}

// 16UC1 깊이 영상 → mm 배열
std::vector<std::uint16_t> depth_mm_of(const Frame& frame, const Pinhole& p) {
  std::vector<std::uint16_t> mm(static_cast<std::size_t>(p.dw) * static_cast<std::size_t>(p.dh));
  for (int y = 0; y < p.dh; ++y) {
    for (int x = 0; x < p.dw; ++x) {
      const std::size_t at = static_cast<std::size_t>(y) * static_cast<std::size_t>(p.step) + static_cast<std::size_t>(x) * 2;
      mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(p.dw) + static_cast<std::size_t>(x)] =
          static_cast<std::uint16_t>(frame.depth.data[at] | (frame.depth.data[at + 1] << 8));
    }
  }
  return mm;
}

// 다각형은 depth 영상 좌표 (0~1000): 화소 가운데를 0~1000 으로 → 짝홀 규칙으로 안이면 값을 지운다
void mask_out(std::vector<std::uint16_t>& mm, const Pinhole& p, const std::vector<Polygon>& mask) {
  if (mask.empty()) return;
  const auto inside = [&](double u, double v) {
    for (const auto& poly : mask) {
      bool in = false;
      for (std::size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++)
        if ((poly[i][1] > v) != (poly[j][1] > v) && u < (poly[j][0] - poly[i][0]) * (v - poly[i][1]) / (poly[j][1] - poly[i][1]) + poly[i][0]) in = !in;
      if (in) return true;
    }
    return false;
  };
  for (int y = 0; y < p.dh; ++y)
    for (int x = 0; x < p.dw; ++x)
      if (inside((x + 0.5) / p.dw * 1000.0, (y + 0.5) / p.dh * 1000.0)) mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(p.dw) + static_cast<std::size_t>(x)] = 0;
}

DepthCamera depth_camera_of(const Pinhole& p) {
  DepthCamera dc;
  dc.fx = p.d_fx, dc.fy = p.d_fy, dc.cx = p.dw * 0.5, dc.cy = p.dh * 0.5, dc.width = p.dw, dc.height = p.dh;
  return dc;
}

}  // namespace

DetectRequest detect_request(const srf::msgs::Image& image, const std::optional<srf::msgs::Transform>& odom_from_base, double hfov_deg, double tag_size,
                             const srf::Json* meta) {
  srf::Json info = srf::Json::object();
  info["encoding"] = image.encoding;
  info["width"] = static_cast<std::int64_t>(image.width);
  info["height"] = static_cast<std::int64_t>(image.height);
  if (hfov_deg > 0.0 && tag_size > 0.0) {
    info["hfov_deg"] = hfov_deg;
    info["tag_size"] = tag_size;
  }
  if (odom_from_base) {
    srf::Json meta = srf::Json::object();
    meta["stamp"] = image.header.stamp;
    meta["x"] = odom_from_base->translation.x;
    meta["y"] = odom_from_base->translation.y;
    meta["z"] = odom_from_base->translation.z;
    meta["qx"] = odom_from_base->rotation.x;
    meta["qy"] = odom_from_base->rotation.y;
    meta["qz"] = odom_from_base->rotation.z;
    meta["qw"] = odom_from_base->rotation.w;
    info["meta"] = meta;
  }
  if (meta) info["meta"] = *meta;  // 서버는 그대로 돌려준다 (찍은 때 TF 묶음 — object_detector)
  const std::string boundary = "srfdetect7f3a9c";
  DetectRequest request;
  request.content_type = "multipart/form-data; boundary=" + boundary;
  request.body = "--" + boundary + "\r\nContent-Disposition: form-data; name=\"info\"\r\nContent-Type: application/json\r\n\r\n" + info.dump() +
                 "\r\n--" + boundary + "\r\nContent-Disposition: form-data; name=\"image\"\r\nContent-Type: application/octet-stream\r\n\r\n";
  request.body.append(reinterpret_cast<const char*>(image.data.data()), image.data.size());
  request.body += "\r\n--" + boundary + "--\r\n";
  return request;
}

std::optional<Seen> parse_detect_reply(const std::string& body, std::string& error) {
  const auto reply = srf::Json::parse(body);
  if (!reply || !reply->is_object()) {
    error = "검출기 답이 JSON 이 아니다";
    return std::nullopt;
  }
  const srf::Json& r = *reply;
  if (!r["ok"].as_bool(false)) {
    error = "검출기: " + r["error"].as_string("ok=false");
    return std::nullopt;
  }
  Seen seen;
  if (r["meta"].is_object()) {
    const srf::Json& m = r["meta"];
    srf::msgs::Transform t;
    t.translation = {m["x"].as_double(), m["y"].as_double(), m["z"].as_double()};
    t.rotation = {m["qx"].as_double(), m["qy"].as_double(), m["qz"].as_double(), m["qw"].as_double(1.0)};
    seen.odom_from_base = t;
    seen.stamp = m["stamp"].as_double();
  }
  for (const auto& o : r["objects"].as_array()) {
    Detection d;
    d.category = o["category"].as_string();
    if (d.category == "tag") continue;  // 태그는 아래 "tags" 로 받는다
    d.label = o["label"].as_string();
    d.bbox = box_of(o["bbox"]);
    if (o["angle"].is_number()) {
      d.image_angle_deg = o["angle"].as_double();
      d.image_angle_confidence = o["angle_confidence"].as_double(1.0);
    }
    d.raw = o;
    if (d.width() <= 0.0 || d.height() <= 0.0) continue;
    seen.objects.push_back(std::move(d));
  }
  for (const auto& o : r["tags"].as_array()) {  // AprilTag (회수통 안쪽 뒷벽): 번호 · 가운데 · 상자 · (화각을 줬으면) 자세
    Tag t;
    t.id = static_cast<int>(o["id"].as_double(-1));
    if (o["center"].is_array() && o["center"].as_array().size() >= 2) {
      const auto& c = o["center"].as_array();
      t.center = {c[0].as_double(), c[1].as_double()};
    }
    t.bbox = box_of(o["bbox"]);
    const auto vec3 = [&](const char* key) -> std::optional<std::array<double, 3>> {
      if (!o[key].is_array() || o[key].as_array().size() < 3) return std::nullopt;
      const auto& v = o[key].as_array();
      return std::array<double, 3>{v[0].as_double(), v[1].as_double(), v[2].as_double()};
    };
    t.position = vec3("position");
    t.normal = vec3("normal");
    if (t.id >= 0) seen.tags.push_back(std::move(t));
  }
  return seen;
}

namespace {

struct Blob {
  std::vector<std::size_t> cells;
  int inside = 0;  // 검출기 bbox 안에 든 화소 수
};
// 창 [x0,x1)×[y0,y1) 의 깊이를 base_link 점으로 옮기고, 바닥 위로 솟은 점을 덩어리로 나눈다
struct Cloud {
  int x0 = 0, y0 = 0, cw = 0, ch = 0;
  std::vector<srf::msgs::Vector3> point;
  std::vector<Blob> blobs;
};

constexpr double kMinHeight = 0.015;  // 바닥 위 1.5 cm 부터 (바닥 잡음 빼기)

Cloud segment(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera, const srf::msgs::Transform& base_from_optical, int x0, int y0, int x1,
              int y1, const std::array<int, 4>& box, double floor_z, double top_z, double max_height, FindStats& st, const std::array<double, 3>& body = {0, 0, 0}) {
  Cloud cloud;
  cloud.x0 = x0, cloud.y0 = y0, cloud.cw = x1 - x0, cloud.ch = y1 - y0;
  const int w = camera.width, cw = cloud.cw, ch = cloud.ch;
  st.window_pixels = cw * ch;
  auto& point = cloud.point;
  point.resize(static_cast<std::size_t>(cw) * static_cast<std::size_t>(ch));
  std::vector<char> solid(point.size(), 0);
  for (int y = y0; y < y1; ++y) {
    for (int x = x0; x < x1; ++x) {
      const double z = depth_mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(w) + static_cast<std::size_t>(x)] / 1000.0;
      if (z < 0.10 || z > 2.5) continue;
      const srf::msgs::Vector3 optical{(x - camera.cx) * z / camera.fx, (y - camera.cy) * z / camera.fy, z};
      const auto p = srf::tfmath::apply(base_from_optical, optical);
      const std::size_t i = static_cast<std::size_t>(y - y0) * static_cast<std::size_t>(cw) + static_cast<std::size_t>(x - x0);
      point[i] = p;
      solid[i] = p.z - floor_z >= kMinHeight && p.z - floor_z <= max_height && p.z < top_z;
      if (body[1] > body[0] && p.x > body[0] && p.x < body[1] && std::abs(p.y) < body[2]) solid[i] = 0;  // 로봇 몸체 (base_link)
      ++st.valid;
      st.solid += solid[i];
      st.min_z = std::min(st.min_z, p.z);
      st.max_z = std::max(st.max_z, p.z);
    }
  }
  // 덩어리: 4 이웃, 이웃끼리 깊이 차 4 cm 이하
  std::vector<int> label(point.size(), -1);
  for (std::size_t seed = 0; seed < point.size(); ++seed) {
    if (!solid[seed] || label[seed] >= 0) continue;
    Blob blob;
    std::vector<std::size_t> stack{seed};
    label[seed] = static_cast<int>(cloud.blobs.size());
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
        // 이웃 점이 3D 로 4 cm 넘게 떨어지면 다른 덩어리 (화면에서 겹친 그리퍼와 그 아래 물체를 가른다)
        if (std::hypot(point[j].x - point[i].x, point[j].y - point[i].y, point[j].z - point[i].z) > 0.04) continue;
        label[j] = label[i];
        stack.push_back(j);
      }
    }
    cloud.blobs.push_back(std::move(blob));
  }
  return cloud;
}

// 덩어리 하나의 3D: 중심 · 높이 · 발자국 긴 축 · 크기
FoundObject describe(const Cloud& cloud, const Blob& blob, const srf::msgs::Transform& base_from_optical, double floor_z, double radius) {
  std::vector<double> xs, ys, zs;
  FoundObject out;
  out.box = {1 << 30, 1 << 30, -1, -1};
  for (const std::size_t i : blob.cells) {
    xs.push_back(cloud.point[i].x);
    ys.push_back(cloud.point[i].y);
    zs.push_back(cloud.point[i].z);
    const int px = static_cast<int>(i % static_cast<std::size_t>(cloud.cw)) + cloud.x0, py = static_cast<int>(i / static_cast<std::size_t>(cloud.cw)) + cloud.y0;
    out.box = {std::min(out.box[0], px), std::min(out.box[1], py), std::max(out.box[2], px + 1), std::max(out.box[3], py + 1)};
  }
  const auto median = [](std::vector<double>& v) {
    std::nth_element(v.begin(), v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2), v.end());
    return v[v.size() / 2];
  };
  std::vector<double> xs_sorted = xs, ys_sorted = ys;  // median 이 순서를 바꾼다 (주축 계산은 x·y 짝이 그대로여야 한다)
  const double mx = median(xs_sorted), my = median(ys_sorted);
  std::sort(zs.begin(), zs.end());
  const double top = zs[zs.size() * 9 / 10];  // 윗면 (잡음 한 점에 흔들리지 않게 90 백분위)
  // 보이는 면 → 중심: 옆에서 보면 앞면이라 시선 방향(수평)으로 반지름만큼 안쪽, 위에서 내려다보면 윗면이라 그대로.
  //   그 사이는 시선이 수평인 만큼 (카메라에서 물체로 가는 방향의 수평 성분 비율) 만 민다.
  const auto& cam = base_from_optical.translation;
  const double hx = mx - cam.x, hy = my - cam.y, hz = (top + floor_z) / 2.0 - cam.z;
  const double horizontal = std::hypot(hx, hy);
  const double level = horizontal / std::max(1e-6, std::hypot(horizontal, hz));  // 1 = 수평으로 봄, 0 = 바로 위에서
  out.center.x = horizontal > 1e-6 ? mx + radius * level * hx / horizontal : mx;
  out.center.y = horizontal > 1e-6 ? my + radius * level * hy / horizontal : my;
  out.center.z = (top + floor_z) / 2.0;  // 바닥~윗면의 가운데 = 물체 중심 높이
  out.height = top - floor_z;
  out.pixels = static_cast<int>(blob.cells.size());
  // 발자국 주축: xy 공분산의 고유벡터
  double sxx = 0.0, syy = 0.0, sxy = 0.0;
  for (std::size_t k = 0; k < xs.size(); ++k) {
    sxx += (xs[k] - mx) * (xs[k] - mx);
    syy += (ys[k] - my) * (ys[k] - my);
    sxy += (xs[k] - mx) * (ys[k] - my);
  }
  const double n = std::max<double>(1.0, static_cast<double>(xs.size()));
  sxx /= n;
  syy /= n;
  sxy /= n;
  const double mean = (sxx + syy) / 2, spread = std::sqrt(std::max(0.0, (sxx - syy) * (sxx - syy) / 4 + sxy * sxy));
  const double big = mean + spread, small = std::max(1e-9, mean - spread);
  out.axis_yaw = 0.5 * std::atan2(2 * sxy, sxx - syy);
  out.elongation = std::sqrt(big / small);
  out.footprint = {std::sqrt(12.0 * std::max(0.0, mean - spread)), std::sqrt(12.0 * big)};
  return out;
}

}  // namespace

std::optional<FoundObject> find_object(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera,
                                       const srf::msgs::Transform& base_from_optical, const std::array<int, 4>& box,
                                       double floor_z, double radius, FindStats* stats, double top_z, double max_height) {
  FindStats local;
  FindStats& st = stats != nullptr ? *stats : local;
  const int w = camera.width, h = camera.height;
  if (w <= 0 || h <= 0 || depth_mm.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) return std::nullopt;
  // 찾는 창: bbox 를 가로세로 60 % 씩 넓힌다 (bbox 가 빗나가도 옆의 덩어리를 잡도록)
  const int bw = box[2] - box[0], bh = box[3] - box[1];
  const int pad = std::max({bw, bh, 60});  // 검출기 bbox 가 빗나가도 옆의 덩어리가 창 안에 들어오게
  const int x0 = std::max(0, box[0] - pad), x1 = std::min(w, box[2] + pad);
  const int y0 = std::max(0, box[1] - pad), y1 = std::min(h, box[3] + pad);
  if (x1 - x0 < 3 || y1 - y0 < 3) return std::nullopt;
  const Cloud cloud = segment(depth_mm, camera, base_from_optical, x0, y0, x1, y1, box, floor_z, top_z, max_height, st);
  const int cw = cloud.cw;
  const auto& blobs = cloud.blobs;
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
  // bbox 와 겹치는 덩어리가 없으면 (bbox 위치가 빗나갔다) bbox 중심에서 가장 가까운 큰 덩어리를 쓴다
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
  return describe(cloud, *best, base_from_optical, floor_z, radius);
}

std::vector<FoundObject> find_shapes(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera, const srf::msgs::Transform& base_from_optical,
                                     double floor_z, double top_z, double max_height, int min_pixels, const std::array<double, 3>& body) {
  const int w = camera.width, h = camera.height;
  if (w <= 0 || h <= 0 || depth_mm.size() < static_cast<std::size_t>(w) * static_cast<std::size_t>(h)) return {};
  FindStats st;
  const Cloud cloud = segment(depth_mm, camera, base_from_optical, 0, 0, w, h, {0, 0, 0, 0}, floor_z, top_z, max_height, st, body);
  std::vector<FoundObject> out;
  for (const auto& blob : cloud.blobs)
    if (static_cast<int>(blob.cells.size()) >= min_pixels) {
      auto shape = describe(cloud, blob, base_from_optical, floor_z, 0.0);  // 반지름 0: 보이는 면의 자리
      const std::size_t step = blob.cells.size() / 600 + 1;                  // 점은 600 개쯤으로 솎는다
      for (std::size_t k = 0; k < blob.cells.size(); k += step) shape.points.push_back(cloud.point[blob.cells[k]]);
      out.push_back(std::move(shape));
    }
  return out;
}

std::optional<srf::msgs::Vector3> locate_object(const Frame& frame, const std::array<double, 4>& bbox, double radius) {
  const auto shape = locate_shape(frame, bbox, radius);
  if (!shape) return std::nullopt;
  return shape->center;
}

std::optional<FoundObject> locate_shape(const Frame& frame, const std::array<double, 4>& bbox, double radius, double max_height, FindStats* stats) {
  const auto p = pinhole(frame);
  if (!p) return std::nullopt;
  // 1) 깊이에서 bbox 가 가리키는 덩어리 (bbox 는 어느 덩어리인지 고르는 데만)
  //    깊이 영상의 상자는 bbox 속 깊이 (가까운 면) 로 옮긴다 — 렌즈 시차 (깊이가 없으면 1 m 로 본다)
  std::array<int, 4> box{};
  const double bx[2] = {bbox[0] / 1000.0 * p->cw, bbox[2] / 1000.0 * p->cw}, by[2] = {bbox[1] / 1000.0 * p->ch, bbox[3] / 1000.0 * p->ch};
  const auto depths = depths_in(frame, *p, bbox, 0.2);
  const double z_box = depths.size() >= 5 ? depths[depths.size() / 5] : 1.0;
  for (int k = 0; k < 2; ++k) {
    const auto d = depth_pixel_of(*p, bx[k], by[k], z_box);
    box[static_cast<std::size_t>(2 * k)] = static_cast<int>(d[0]);
    box[static_cast<std::size_t>(2 * k + 1)] = static_cast<int>(d[1]);
  }
  box = {std::clamp(box[0], 0, p->dw - 1), std::clamp(box[1], 0, p->dh - 1), std::clamp(box[2], 1, p->dw), std::clamp(box[3], 1, p->dh)};
  const auto mm = depth_mm_of(frame, *p);
  const DepthCamera dc = depth_camera_of(*p);
  if (const auto found = find_object(mm, dc, frame.base_from_depth.value_or(frame.base_from_camera), box, kFloorZ, radius, stats,
                                     frame.gripper_z - 0.035, max_height))  // 손가락 끝은 그리퍼 끝(TCP) 보다 3 cm 쯤 아래까지
    return found;
  // 2) bbox 가운데 60 % 의 가까운 면(20 백분위) → 시선 방향으로 반지름만큼 안쪽
  if (depths.size() < 5) return std::nullopt;
  const double u = (bx[0] + bx[1]) * 0.5, v = (by[0] + by[1]) * 0.5;
  FoundObject fallback;
  fallback.center = ray_point(frame, *p, u, v, depths[depths.size() / 5] + radius);
  return fallback;
}

std::optional<srf::msgs::Transform> fit_floor(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera, const srf::msgs::Transform& base_from_optical,
                                              double floor_z, const std::array<double, 3>& body) {
  std::vector<srf::msgs::Vector3> pts;
  for (int y = 0; y < camera.height; y += 4)
    for (int x = 0; x < camera.width; x += 4) {
      const double z = depth_mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(camera.width) + static_cast<std::size_t>(x)] / 1000.0;
      if (z < 0.15 || z > 2.0) continue;
      const auto p = srf::tfmath::apply(base_from_optical, srf::msgs::Vector3{(x - camera.cx) * z / camera.fx, (y - camera.cy) * z / camera.fy, z});
      if (std::abs(p.z - floor_z) > 0.06) continue;
      if (body[1] > body[0] && p.x > body[0] && p.x < body[1] && std::abs(p.y) < body[2]) continue;
      pts.push_back(p);
    }
  if (pts.size() < 200) return std::nullopt;
  const auto sub = [](const srf::msgs::Vector3& a, const srf::msgs::Vector3& b) { return srf::msgs::Vector3{a.x - b.x, a.y - b.y, a.z - b.z}; };
  const auto cross = [](const srf::msgs::Vector3& a, const srf::msgs::Vector3& b) { return srf::msgs::Vector3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x}; };
  std::mt19937 rng(7);
  std::uniform_int_distribution<std::size_t> pick(0, pts.size() - 1);
  std::size_t best = 0;
  srf::msgs::Vector3 bn{0, 0, 1}, bp{0, 0, floor_z};
  for (int it = 0; it < 150; ++it) {
    const auto& a = pts[pick(rng)];
    auto n = cross(sub(pts[pick(rng)], a), sub(pts[pick(rng)], a));
    const double len = std::hypot(n.x, n.y, n.z);
    if (len < 1e-6) continue;
    if (n.z < 0) n = {-n.x, -n.y, -n.z};
    n = {n.x / len, n.y / len, n.z / len};
    if (n.z < std::cos(5.0 * M_PI / 180.0)) continue;
    std::size_t count = 0;
    for (const auto& p : pts) count += std::abs(n.x * (p.x - a.x) + n.y * (p.y - a.y) + n.z * (p.z - a.z)) < 0.008;
    if (count > best) best = count, bn = n, bp = a;
  }
  if (best * 2 < pts.size()) return std::nullopt;
  // 다듬기: 안쪽 점으로 z = ax + by + c 최소제곱
  double sxx = 0, sxy = 0, syy = 0, sx = 0, sy = 0, sn = 0, sxz = 0, syz = 0, sz = 0;
  for (const auto& p : pts) {
    if (std::abs(bn.x * (p.x - bp.x) + bn.y * (p.y - bp.y) + bn.z * (p.z - bp.z)) >= 0.008) continue;
    sxx += p.x * p.x, sxy += p.x * p.y, syy += p.y * p.y, sx += p.x, sy += p.y, sn += 1, sxz += p.x * p.z, syz += p.y * p.z, sz += p.z;
  }
  const double m[3][3] = {{sxx, sxy, sx}, {sxy, syy, sy}, {sx, sy, sn}}, r[3] = {sxz, syz, sz};
  const auto det3 = [](const double k[3][3]) {
    return k[0][0] * (k[1][1] * k[2][2] - k[1][2] * k[2][1]) - k[0][1] * (k[1][0] * k[2][2] - k[1][2] * k[2][0]) + k[0][2] * (k[1][0] * k[2][1] - k[1][1] * k[2][0]);
  };
  const double d = det3(m);
  if (std::abs(d) < 1e-12) return std::nullopt;
  double sol[3];
  for (int c = 0; c < 3; ++c) {  // 크라메르
    double k[3][3];
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) k[i][j] = j == c ? r[i] : m[i][j];
    sol[c] = det3(k) / d;
  }
  const double nl = std::hypot(sol[0], sol[1], 1.0);
  const srf::msgs::Vector3 n{-sol[0] / nl, -sol[1] / nl, 1.0 / nl};
  const auto axis = cross(n, {0, 0, 1});
  const double s = std::hypot(axis.x, axis.y, axis.z), angle = std::asin(std::min(1.0, s));
  if (angle > 5.0 * M_PI / 180.0) return std::nullopt;
  srf::msgs::Transform fix;
  fix.rotation = s < 1e-9 ? srf::msgs::Quaternion{0, 0, 0, 1} : srf::tfmath::from_axis_angle({axis.x / s, axis.y / s, axis.z / s}, angle);
  fix.translation = {0, 0, floor_z - srf::tfmath::rotate(fix.rotation, srf::msgs::Vector3{0, 0, sol[2]}).z};  // 평면 위 (0, 0, c) 가 floor_z 로
  if (std::abs(fix.translation.z) > 0.04) return std::nullopt;
  return srf::tfmath::compose(fix, base_from_optical);
}

std::optional<ProcessedDepth> process_depth(const Frame& frame, const std::vector<Polygon>& mask, const std::array<double, 3>& body, bool floor_fit, double max_range_m) {
  const auto p = pinhole(frame);
  if (!p) return std::nullopt;
  auto mm = depth_mm_of(frame, *p);
  mask_out(mm, *p, mask);  // 그리퍼 (원본 깊이 영상 좌표)
  for (auto& v : mm)
    if (v > max_range_m * 1000.0) v = 0;  // 범위 밖
  const auto base_from_depth = frame.base_from_depth.value_or(frame.base_from_camera);
  const auto dc = depth_camera_of(*p);
  ProcessedDepth out;
  auto fixed_depth = base_from_depth;
  if (floor_fit)
    if (const auto fixed = fit_floor(mm, dc, base_from_depth, kFloorZ, body)) {  // 걸러진 깊이로 맞춘다
      fixed_depth = *fixed;
      out.fitted = true;
      const auto& a0 = base_from_depth.rotation;
      const auto& a1 = fixed->rotation;
      out.angle_deg = 2.0 * std::acos(std::min(1.0, std::abs(a0.x * a1.x + a0.y * a1.y + a0.z * a1.z + a0.w * a1.w))) * 180.0 / kPi;
      out.dz_m = fixed->translation.z - base_from_depth.translation.z;
    }
  // 고친 만큼 (base 에서) 컬러 카메라도 — 두 렌즈는 함께 달려 있다
  out.base_from_color = srf::tfmath::compose(srf::tfmath::compose(fixed_depth, srf::tfmath::inverse(base_from_depth)), frame.base_from_camera);
  if (body[1] > body[0])  // 로봇 몸 영역 (base_link x_min < x < x_max, |y| < y_abs) — 높이와 상관없이 (자기 몸 · 접은 팔)
    for (int y = 0; y < dc.height; ++y)
      for (int x = 0; x < dc.width; ++x) {
        auto& v = mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(dc.width) + static_cast<std::size_t>(x)];
        if (v == 0) continue;
        const double z = v / 1000.0;
        const auto q = srf::tfmath::apply(fixed_depth, srf::msgs::Vector3{(x - dc.cx) * z / dc.fx, (y - dc.cy) * z / dc.fy, z});
        if (q.x > body[0] && q.x < body[1] && std::abs(q.y) < body[2]) v = 0;
      }
  // 컬러에 맞춰 정렬 (검출기와 같은 내부값 규약 — 화각 · 가운데 원점)
  realsense_srf::CameraIntrinsics dk, ck;
  dk.width = dc.width, dk.height = dc.height, dk.fx = dc.fx, dk.fy = dc.fy, dk.cx = dc.cx, dk.cy = dc.cy;
  ck.width = static_cast<int>(p->cw), ck.height = static_cast<int>(p->ch), ck.fx = ck.fy = p->c_fx, ck.cx = p->cw * 0.5, ck.cy = p->ch * 0.5;
  realsense_srf::CameraExtrinsics e;
  const auto& cfd = p->color_from_depth;
  const auto o = srf::tfmath::apply(cfd, srf::msgs::Vector3{0, 0, 0});
  for (int col = 0; col < 3; ++col) {
    const auto v = srf::tfmath::apply(cfd, srf::msgs::Vector3{col == 0 ? 1.0 : 0.0, col == 1 ? 1.0 : 0.0, col == 2 ? 1.0 : 0.0});
    e.r[0 * 3 + col] = v.x - o.x, e.r[1 * 3 + col] = v.y - o.y, e.r[2 * 3 + col] = v.z - o.z;
  }
  e.t[0] = o.x, e.t[1] = o.y, e.t[2] = o.z;
  out.mm = realsense_srf::align_depth_to_color(mm, dk, ck, e);
  out.width = ck.width, out.height = ck.height;
  return out;
}

std::vector<FoundObject> locate_shapes(const Frame& frame, double max_height, int min_pixels, const std::vector<Polygon>& mask, const std::array<double, 3>& body) {
  const auto p = pinhole(frame);
  if (!p) return {};
  auto mm = depth_mm_of(frame, *p);
  mask_out(mm, *p, mask);
  return find_shapes(mm, depth_camera_of(*p), frame.base_from_depth.value_or(frame.base_from_camera), kFloorZ, frame.gripper_z - 0.035, max_height, min_pixels, body);
}

std::optional<srf::msgs::Vector3> locate_point(const Frame& frame, const std::array<double, 4>& bbox, double percentile) {
  const auto p = pinhole(frame);
  if (!p) return std::nullopt;
  const auto depths = depths_in(frame, *p, bbox, 0.1);
  if (depths.size() < 5) return std::nullopt;
  const std::size_t at = std::min(depths.size() - 1, static_cast<std::size_t>(std::clamp(percentile, 0.0, 1.0) * static_cast<double>(depths.size())));
  const double u = (bbox[0] + bbox[2]) / 2000.0 * p->cw, v = (bbox[1] + bbox[3]) / 2000.0 * p->ch;
  return ray_point(frame, *p, u, v, depths[at]);
}

std::optional<std::array<double, 2>> project(const Frame& frame, const srf::msgs::Vector3& base_point) {
  if (frame.color.width == 0 || frame.color.height == 0) return std::nullopt;
  const auto p = srf::tfmath::apply(srf::tfmath::inverse(frame.base_from_camera), base_point);  // 광학 좌표 (+z 앞)
  if (p.z <= 1e-3) return std::nullopt;
  const double cw = frame.color.width, ch = frame.color.height;
  const double f = (cw * 0.5) / std::tan(frame.model.color_hfov_deg * kPi / 360.0);
  const double u = cw * 0.5 + f * p.x / p.z, v = ch * 0.5 + f * p.y / p.z;
  return std::array<double, 2>{u / cw * 1000.0, v / ch * 1000.0};
}

std::optional<std::array<double, 2>> project_depth(const Frame& frame, const srf::msgs::Vector3& base_point) {
  const auto p = pinhole(frame);
  if (!p) return std::nullopt;
  const auto o = srf::tfmath::apply(srf::tfmath::inverse(frame.base_from_depth.value_or(frame.base_from_camera)), base_point);
  if (o.z <= 1e-3) return std::nullopt;
  const double u = p->dw * 0.5 + p->d_fx * o.x / o.z, v = p->dh * 0.5 + p->d_fy * o.y / o.z;
  return std::array<double, 2>{u / p->dw * 1000.0, v / p->dh * 1000.0};
}

int points_near(const Frame& frame, const std::vector<Polygon>& mask, const srf::msgs::Vector3& center, double radius) {
  const auto p = pinhole(frame);
  if (!p) return 0;
  auto mm = depth_mm_of(frame, *p);
  mask_out(mm, *p, mask);
  const auto base_from_optical = frame.base_from_depth.value_or(frame.base_from_camera);
  int n = 0;
  for (int y = 0; y < p->dh; y += 2)
    for (int x = 0; x < p->dw; x += 2) {
      const double z = mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(p->dw) + static_cast<std::size_t>(x)] * 0.001;
      if (z < 0.10 || z > 2.5) continue;
      const auto q = srf::tfmath::apply(base_from_optical, srf::msgs::Vector3{(x - p->dw * 0.5) * z / p->d_fx, (y - p->dh * 0.5) * z / p->d_fy, z});
      n += std::hypot(q.x - center.x, q.y - center.y, q.z - center.z) <= radius;
    }
  return n;
}

std::vector<bool> seen_through(const Frame& frame, const std::vector<srf::msgs::Vector3>& base_points, double margin_m) {
  std::vector<bool> out(base_points.size(), false);
  const auto p = pinhole(frame);
  if (!p) return out;
  const auto mm = depth_mm_of(frame, *p);
  const auto optical_from_base = srf::tfmath::inverse(frame.base_from_depth.value_or(frame.base_from_camera));
  for (std::size_t i = 0; i < base_points.size(); ++i) {
    const auto o = srf::tfmath::apply(optical_from_base, base_points[i]);
    if (o.z < 0.15) continue;  // 카메라 뒤 · 너무 가깝다
    const int x = static_cast<int>(std::lround(p->dw * 0.5 + p->d_fx * o.x / o.z - 0.5)), y = static_cast<int>(std::lround(p->dh * 0.5 + p->d_fy * o.y / o.z - 0.5));
    if (x < 2 || y < 2 || x >= p->dw - 2 || y >= p->dh - 2) continue;
    const double d = mm[static_cast<std::size_t>(y) * static_cast<std::size_t>(p->dw) + static_cast<std::size_t>(x)] * 0.001;
    out[i] = d > 0.0 && d > o.z + margin_m;
  }
  return out;
}

std::optional<srf::msgs::Vector3> floor_point(const Frame& frame, double u, double v, double height) {
  if (frame.color.width == 0 || frame.color.height == 0) return std::nullopt;
  const double cw = frame.color.width, ch = frame.color.height;
  const double f = (cw * 0.5) / std::tan(frame.model.color_hfov_deg * kPi / 360.0);
  const srf::msgs::Vector3 optical{(u / 1000.0 * cw - cw * 0.5) / f, (v / 1000.0 * ch - ch * 0.5) / f, 1.0};
  const auto& origin = frame.base_from_camera.translation;
  const auto ahead = srf::tfmath::apply(frame.base_from_camera, optical);
  const double dx = ahead.x - origin.x, dy = ahead.y - origin.y, dz = ahead.z - origin.z;
  if (dz > -1e-3) return std::nullopt;  // 바닥을 향하지 않는다
  const double t = (height - origin.z) / dz;
  return srf::msgs::Vector3{origin.x + dx * t, origin.y + dy * t, height};
}

std::array<double, 2> metric_size(const Frame& frame, const std::array<double, 4>& bbox, double distance) {
  const auto p = pinhole(frame);
  if (!p) return {0.0, 0.0};
  return {(bbox[2] - bbox[0]) / 1000.0 * p->cw * distance / p->c_fx, (bbox[3] - bbox[1]) / 1000.0 * p->ch * distance / p->c_fx};
}

}  // namespace srf_recycling_ws::detector