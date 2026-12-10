// viz 로 보낼 영상 JPEG: 인코딩 → 디코딩 왕복 (color 는 거의 그대로, depth 는 camera.js 범례 색)
#include <cstddef>
#include <cstdio>  // jpeglib.h 가 size_t · FILE 을 먼저 요구한다

#include <jpeglib.h>

#include <cstdint>
#include <cstdlib>
#include <vector>

#include "hardwares/realsense/frame_encode.hpp"
#include "test_framework.hpp"

namespace {

struct Decoded {
  int width = 0, height = 0;
  std::vector<std::uint8_t> rgb;
  const std::uint8_t* at(int x, int y) const { return &rgb[(static_cast<std::size_t>(y) * width + x) * 3]; }
};

Decoded decode(const std::vector<std::uint8_t>& jpeg) {
  jpeg_decompress_struct info{};
  jpeg_error_mgr error{};
  info.err = jpeg_std_error(&error);
  jpeg_create_decompress(&info);
  jpeg_mem_src(&info, jpeg.data(), static_cast<unsigned long>(jpeg.size()));
  jpeg_read_header(&info, TRUE);
  info.out_color_space = JCS_RGB;
  jpeg_start_decompress(&info);
  Decoded out{static_cast<int>(info.output_width), static_cast<int>(info.output_height), {}};
  out.rgb.resize(static_cast<std::size_t>(out.width) * out.height * 3);
  while (info.output_scanline < info.output_height) {
    JSAMPROW row = &out.rgb[static_cast<std::size_t>(info.output_scanline) * out.width * 3];
    jpeg_read_scanlines(&info, &row, 1);
  }
  jpeg_finish_decompress(&info);
  jpeg_destroy_decompress(&info);
  return out;
}

}  // namespace

SRF_TEST(color_jpeg_round_trip) {
  const int w = 64, h = 48, stride = w * 3 + 8;  // 줄 끝 여분 (stride) 도 맞게 건너뛰는지
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(stride) * h, 0);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      std::uint8_t* p = &rgb[static_cast<std::size_t>(y) * stride + x * 3];
      p[0] = static_cast<std::uint8_t>(x * 4), p[1] = static_cast<std::uint8_t>(y * 5), p[2] = 128;
    }
  const auto jpeg = srf_recycling_ws::encode_jpeg_rgb(rgb.data(), w, h, stride, 90);
  CHECK(!jpeg.empty() && jpeg.size() < rgb.size());
  const Decoded out = decode(jpeg);
  CHECK_EQ(w, out.width);
  CHECK_EQ(h, out.height);
  double error = 0.0;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x)
      for (int c = 0; c < 3; ++c) error += std::abs(out.at(x, y)[c] - rgb[static_cast<std::size_t>(y) * stride + x * 3 + c]);
  CHECK(error / (w * h * 3) < 4.0);  // 매끈한 그라데이션 · 품질 90: 픽셀 평균 오차 몇 단계
}

SRF_TEST(depth_jpeg_is_half_size_and_uses_legend_colors) {
  // 왼쪽 1/3 은 못 잰 곳 (0), 가운데 1.6 m, 오른쪽 3.0 m 넘게 (색 끝)
  const int w = 96, h = 32, stride = w * 2;
  std::vector<std::uint8_t> z16(static_cast<std::size_t>(stride) * h);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      const int mm = x < 32 ? 0 : x < 64 ? 1600 : 4000;
      z16[static_cast<std::size_t>(y) * stride + x * 2] = static_cast<std::uint8_t>(mm & 0xff);
      z16[static_cast<std::size_t>(y) * stride + x * 2 + 1] = static_cast<std::uint8_t>(mm >> 8);
    }
  const auto jpeg = srf_recycling_ws::encode_depth_jpeg(z16.data(), w, h, stride, 2, 90);
  const Decoded out = decode(jpeg);
  CHECK_EQ(48, out.width);
  CHECK_EQ(16, out.height);
  const auto near = [](const std::uint8_t* p, int r, int g, int b) {
    return std::abs(p[0] - r) <= 24 && std::abs(p[1] - g) <= 24 && std::abs(p[2] - b) <= 24;
  };
  CHECK(near(out.at(8, 8), 0, 0, 0));        // 0 mm → 검정
  CHECK(near(out.at(24, 8), 128, 255, 128));  // 1.6 m (t=0.5) → 연두
  CHECK(near(out.at(40, 8), 128, 0, 0));      // 3.0 m 이상 → 짙은 빨강
  CHECK(srf_recycling_ws::encode_depth_jpeg(z16.data(), w, h, w, 2, 70).empty());  // stride 가 모자라면 빈 결과
}
