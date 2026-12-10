// 검출 요청에 싣는 depth (detect_depth · encode_png16 · detect_request) — 서버 쪽은 tools/test_depth3d.py
#include <zlib.h>

#include <cmath>
#include <string>
#include <vector>

#include "nodes/detect/perception.hpp"
#include "srf/util/json.hpp"
#include "test_framework.hpp"

using namespace srf_recycling_ws::detector;

namespace {

std::uint32_t be32(const std::string& s, std::size_t at) {
  return (static_cast<std::uint32_t>(static_cast<unsigned char>(s[at])) << 24) | (static_cast<std::uint32_t>(static_cast<unsigned char>(s[at + 1])) << 16) |
         (static_cast<std::uint32_t>(static_cast<unsigned char>(s[at + 2])) << 8) | static_cast<std::uint32_t>(static_cast<unsigned char>(s[at + 3]));
}

srf::msgs::Image depth_image(int w, int h, int step, const std::vector<std::uint16_t>& mm) {
  srf::msgs::Image d;
  d.width = static_cast<std::uint32_t>(w);
  d.height = static_cast<std::uint32_t>(h);
  d.step = static_cast<std::uint32_t>(step);
  d.encoding = "16UC1";
  d.data.assign(static_cast<std::size_t>(step) * static_cast<std::size_t>(h), 0xEE);  // 줄 끝 여백은 쓰레기
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const auto v = mm[static_cast<std::size_t>(y * w + x)];
      d.data[static_cast<std::size_t>(y * step + x * 2)] = static_cast<std::uint8_t>(v & 0xFF);
      d.data[static_cast<std::size_t>(y * step + x * 2 + 1)] = static_cast<std::uint8_t>(v >> 8);
    }
  return d;
}

}  // namespace

SRF_TEST(encode_png16_roundtrip) {
  const std::vector<std::uint16_t> mm{0, 700, 65535, 1, 300, 299};
  const auto png = encode_png16(depth_image(3, 2, 8, mm));
  CHECK(png.compare(0, 8, std::string("\x89PNG\r\n\x1a\n", 8)) == 0);
  CHECK_EQ(13U, be32(png, 8));
  CHECK(png.compare(12, 4, "IHDR") == 0);
  CHECK_EQ(3U, be32(png, 16));
  CHECK_EQ(2U, be32(png, 20));
  CHECK_EQ(16, static_cast<int>(png[24]));  // 16 비트
  CHECK_EQ(0, static_cast<int>(png[25]));   // 흑백
  CHECK_EQ(static_cast<std::uint32_t>(crc32(0L, reinterpret_cast<const Bytef*>(png.data() + 12), 17)), be32(png, 29));
  const std::uint32_t idat_size = be32(png, 33);
  CHECK(png.compare(37, 4, "IDAT") == 0);
  std::vector<Bytef> raw(2 * (1 + 3 * 2));
  uLongf raw_size = static_cast<uLongf>(raw.size());
  CHECK_EQ(Z_OK, uncompress(raw.data(), &raw_size, reinterpret_cast<const Bytef*>(png.data() + 41), idat_size));
  CHECK_EQ(raw.size(), static_cast<std::size_t>(raw_size));
  // Sub 필터 되돌리기 → big-endian 값
  for (int y = 0; y < 2; ++y) {
    Bytef* row = &raw[static_cast<std::size_t>(y * 7)];
    CHECK_EQ(1, static_cast<int>(row[0]));
    for (int i = 3; i < 7; ++i) row[i] = static_cast<Bytef>(row[i] + row[i - 2]);
    for (int x = 0; x < 3; ++x) CHECK_EQ(mm[static_cast<std::size_t>(y * 3 + x)], static_cast<std::uint16_t>((row[1 + x * 2] << 8) | row[2 + x * 2]));
  }
  CHECK(png.compare(png.size() - 8, 4, "IEND") == 0);
}

SRF_TEST(detect_depth_specs_and_request) {
  Frame frame;
  frame.color.width = 640;
  frame.color.height = 360;
  frame.color.encoding = "jpeg";
  frame.color.data = {1, 2, 3};
  frame.depth = depth_image(640, 360, 1280, std::vector<std::uint16_t>(640 * 360, 500));
  frame.model.depth_vfov_deg = 2.0 * std::atan(std::tan(43.5 * M_PI / 180.0) * 360.0 / 640.0) * 180.0 / M_PI;  // 시뮬레이터와 같다
  frame.base_from_camera.translation = {0.1, 0.0, 0.3};
  frame.base_from_depth = frame.base_from_camera;
  frame.base_from_depth->translation.y = 0.015;  // color 광학 = base 와 같은 방향: depth 가 15 mm 옆
  const auto depth = detect_depth(frame);
  CHECK(depth.has_value());
  CHECK_NEAR(465.603, depth->color.fx, 1e-3);  // sim_seg_local labels.jsonl 과 같은 값
  CHECK_NEAR(337.21, depth->depth_camera.fx, 1e-2);
  CHECK_NEAR(337.21, depth->depth_camera.fy, 1e-2);
  CHECK_NEAR(320.0, depth->depth_camera.cx, 1e-9);
  CHECK_NEAR(0.015, depth->color_from_depth.translation.y, 1e-9);
  CHECK_NEAR(0.0, depth->color_from_depth.translation.x, 1e-9);

  const auto request = detect_request(frame.color, std::nullopt, 0.0, 0.0, &*depth);
  CHECK(request.body.find("name=\"depth\"\r\nContent-Type: image/png\r\n\r\n\x89PNG") != std::string::npos);
  const auto info_at = request.body.find("\r\n\r\n") + 4;
  const auto info = srf::Json::parse(request.body.substr(info_at, request.body.find("\r\n--", info_at) - info_at));
  CHECK(info.has_value());
  CHECK_EQ(640.0, (*info)["color_camera"]["width"].as_double());
  CHECK_EQ(4U, (*info)["camera_pose"]["r"].as_array().size());  // 사원수 x,y,z,w
  CHECK_NEAR(-0.01, (*info)["camera_pose"]["floor_z"].as_double(), 1e-9);
  CHECK_NEAR(0.015, (*info)["color_from_depth"]["t"].as_array()[1].as_double(), 1e-9);
  // depth 없이: 예전 요청 그대로
  CHECK(detect_request(frame.color).body.find("name=\"depth\"") == std::string::npos);
}

SRF_TEST(parse_detect_reply_keeps_depth3d) {
  std::string error;
  const auto seen = parse_detect_reply(
      R"({"ok":true,"objects":[{"category":"can","label":"x","bbox":[1,2,30,40],"depth3d":{"points":12,"implausible":false}},{"category":"pet","label":"y","bbox":[1,2,30,40]}],"tags":[]})",
      error);
  CHECK(seen.has_value());
  CHECK_EQ(12.0, seen->objects[0].depth3d["points"].as_double());
  CHECK(seen->objects[1].depth3d.is_null());
  CHECK_EQ(12.0, seen->objects[0].raw["depth3d"]["points"].as_double());  // 서버 물체는 통째로 (raw) 남는다 → seen 에 다 실린다
}

SRF_TEST(parse_detect_reply_keeps_polygon_and_score) {  // yolo-seg: polygon (px) · score 도 raw 로
  std::string error;
  const auto seen = parse_detect_reply(R"({"ok":true,"objects":[{"category":"can","label":"x","bbox":[1,2,30,40],"score":0.9,"polygon":[[10,20],[30,20],[30,40]]}]})", error);
  CHECK(seen.has_value());
  CHECK_EQ(0.9, seen->objects[0].raw["score"].as_double());
  CHECK_EQ(3u, seen->objects[0].raw["polygon"].as_array().size());
}
