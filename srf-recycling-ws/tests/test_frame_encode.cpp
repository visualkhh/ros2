// RealSense 프레임 가공: 옛 구현(참조)과 같은 결과인가, 얼마나 빨라졌나
#include <cstddef>
#include <cstdio>  // jpeglib.h 가 size_t · FILE 을 먼저 요구한다

#include <jpeglib.h>

#include <chrono>
#include <csetjmp>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>

#include "hardwares/realsense/frame_encode.hpp"
#include "test_framework.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;

// ---- 옛 구현 (참조) ----
Bytes old_decimate_rgb(const std::uint8_t* bytes, int width, int height, int stride, int factor, bool bgr) {
  const int ow = width / factor, oh = height / factor;
  Bytes rgb(static_cast<std::size_t>(ow) * oh * 3);
  for (int y = 0; y < oh; ++y) {
    const auto* source = bytes + static_cast<std::size_t>(y * factor) * stride;
    auto* target = rgb.data() + static_cast<std::size_t>(y) * ow * 3;
    for (int x = 0; x < ow; ++x) {
      const std::size_t si = static_cast<std::size_t>(x * factor) * 3, ti = static_cast<std::size_t>(x) * 3;
      target[ti + 0] = source[si + (bgr ? 2 : 0)];
      target[ti + 1] = source[si + 1];
      target[ti + 2] = source[si + (bgr ? 0 : 2)];
    }
  }
  return rgb;
}

Bytes old_decimate_z16(const std::uint8_t* bytes, int width, int height, int stride, int factor) {
  const int ow = width / factor, oh = height / factor;
  const std::size_t row_bytes = static_cast<std::size_t>(ow) * 2;
  Bytes out(row_bytes * oh);
  for (int y = 0; y < oh; ++y) {
    const auto* row = bytes + static_cast<std::size_t>(y * factor) * stride;
    auto* target = out.data() + static_cast<std::size_t>(y) * row_bytes;
    for (int x = 0; x < ow; ++x) {
      const std::size_t source = static_cast<std::size_t>(x * factor) * 2;
      target[static_cast<std::size_t>(x) * 2 + 0] = row[source + 0];
      target[static_cast<std::size_t>(x) * 2 + 1] = row[source + 1];
    }
  }
  return out;
}

struct OldErr {
  jpeg_error_mgr pub;
  std::jmp_buf jump;
};
Bytes old_encode(const std::uint8_t* bytes, int width, int height, int stride, int quality) {
  jpeg_compress_struct c{};
  OldErr err{};
  c.err = jpeg_std_error(&err.pub);
  err.pub.error_exit = [](j_common_ptr info) { std::longjmp(reinterpret_cast<OldErr*>(info->err)->jump, 1); };
  unsigned char* out = nullptr;
  unsigned long size = 0;
  if (setjmp(err.jump) != 0) return {};
  jpeg_create_compress(&c);
  jpeg_mem_dest(&c, &out, &size);
  c.image_width = width;
  c.image_height = height;
  c.input_components = 3;
  c.in_color_space = JCS_RGB;
  jpeg_set_defaults(&c);
  jpeg_set_quality(&c, quality, TRUE);
  jpeg_start_compress(&c, TRUE);
  while (c.next_scanline < c.image_height) {
    JSAMPROW row = const_cast<JSAMPROW>(bytes + static_cast<std::size_t>(c.next_scanline) * stride);
    jpeg_write_scanlines(&c, &row, 1);
  }
  jpeg_finish_compress(&c);
  Bytes result(out, out + size);
  jpeg_destroy_compress(&c);
  std::free(out);
  return result;
}

// JPEG → RGB8 (검증용)
bool decode(const Bytes& jpeg, int& width, int& height, Bytes& rgb) {
  jpeg_decompress_struct d{};
  OldErr err{};
  d.err = jpeg_std_error(&err.pub);
  err.pub.error_exit = [](j_common_ptr info) { std::longjmp(reinterpret_cast<OldErr*>(info->err)->jump, 1); };
  if (setjmp(err.jump) != 0) return false;
  jpeg_create_decompress(&d);
  jpeg_mem_src(&d, jpeg.data(), jpeg.size());
  jpeg_read_header(&d, TRUE);
  d.out_color_space = JCS_RGB;
  jpeg_start_decompress(&d);
  width = static_cast<int>(d.output_width);
  height = static_cast<int>(d.output_height);
  rgb.assign(static_cast<std::size_t>(width) * height * 3, 0);
  while (d.output_scanline < d.output_height) {
    JSAMPROW row = rgb.data() + static_cast<std::size_t>(d.output_scanline) * width * 3;
    jpeg_read_scanlines(&d, &row, 1);
  }
  jpeg_finish_decompress(&d);
  jpeg_destroy_decompress(&d);
  return true;
}

Bytes random_bytes(std::size_t n, unsigned seed) {
  std::mt19937 rng(seed);
  Bytes out(n);
  for (auto& b : out) b = static_cast<std::uint8_t>(rng());
  return out;
}

// 완만한 그라디언트 + 약간의 잡음 (실제 영상처럼 압축이 되는 그림)
Bytes picture(int w, int h, int stride) {
  std::mt19937 rng(7);
  Bytes out(static_cast<std::size_t>(stride) * h, 0);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x)
      for (int c = 0; c < 3; ++c)
        out[static_cast<std::size_t>(y) * stride + x * 3 + c] = static_cast<std::uint8_t>((x * (c + 1) + y * 2) % 256 + (rng() % 5));
  return out;
}

template <class F>
double micros(F&& f, int iterations) {
  const auto start = std::chrono::steady_clock::now();
  for (int i = 0; i < iterations; ++i) f();
  return std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - start).count() / iterations;
}

}  // namespace

SRF_TEST(frame_encode_decimation_matches_old_implementation) {
  using namespace srf_recycling_ws;
  const int w = 64, h = 48, stride_rgb = 64 * 3 + 12, stride_z = 64 * 2 + 6;  // stride 가 폭보다 큰 경우도
  const Bytes rgb = random_bytes(static_cast<std::size_t>(stride_rgb) * h, 1);
  const Bytes z16 = random_bytes(static_cast<std::size_t>(stride_z) * h, 2);
  for (const int factor : {1, 2, 4}) {
    for (const bool bgr : {false, true}) {
      Bytes out(static_cast<std::size_t>(w / factor) * (h / factor) * 3);
      decimate_rgb(rgb.data(), w, h, stride_rgb, factor, bgr, out.data());
      CHECK(out == old_decimate_rgb(rgb.data(), w, h, stride_rgb, factor, bgr));
    }
    Bytes zout(static_cast<std::size_t>(w / factor) * (h / factor) * 2);
    decimate_z16(z16.data(), w, h, stride_z, factor, zout.data());
    CHECK(zout == old_decimate_z16(z16.data(), w, h, stride_z, factor));
  }
}

SRF_TEST(frame_encode_jpeg_roundtrips_and_reuses_buffer) {
  using namespace srf_recycling_ws;
  const int w = 320, h = 240, stride = w * 3 + 24;
  const Bytes img = picture(w, h, stride);
  Bytes first;
  for (int i = 0; i < 3; ++i) {  // 같은 스레드에서 여러 번 (버퍼 재사용), 크기가 다른 입력도 섞는다
    const Bytes jpeg = encode_jpeg_rgb(img.data(), w, h, stride, 70);
    CHECK(jpeg.size() > 100);
    CHECK(jpeg[0] == 0xFF && jpeg[1] == 0xD8 && jpeg[jpeg.size() - 2] == 0xFF && jpeg[jpeg.size() - 1] == 0xD9);
    if (first.empty()) first = jpeg; else CHECK(jpeg == first);  // 같은 입력 → 같은 출력
    const Bytes small = encode_jpeg_rgb(img.data(), 160, 120, stride, 70);
    CHECK(small.size() > 100);
  }
  // 평균 절대 오차 (JPEG 은 손실 압축이다). 옛 방식(ISLOW DCT)보다 눈에 띄게 나빠지지 않아야 한다.
  const auto mean_error = [&](const Bytes& jpeg) {
    int dw = 0, dh = 0;
    Bytes decoded;
    CHECK(decode(jpeg, dw, dh, decoded));
    CHECK_EQ(w, dw);
    CHECK_EQ(h, dh);
    double error = 0;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w * 3; ++x)
        error += std::abs(static_cast<int>(decoded[static_cast<std::size_t>(y) * w * 3 + x]) - static_cast<int>(img[static_cast<std::size_t>(y) * stride + x]));
    return error / (static_cast<double>(w) * h * 3);
  };
  const double new_error = mean_error(first), old_error = mean_error(old_encode(img.data(), w, h, stride, 70));
  std::printf("[quality] mean abs error: old %.2f new %.2f\n", old_error, new_error);
  CHECK(new_error <= old_error * 1.25 + 0.5);
  CHECK(encode_jpeg_rgb(nullptr, w, h, stride, 70).empty());  // 잘못된 입력
  CHECK(encode_jpeg_rgb(img.data(), w, h, 10, 70).empty());   // stride < width*3
}

// 전후 속도 (참고용으로 출력만 한다 — 장비마다 달라서 통과 조건으로 쓰지 않는다)
SRF_TEST(frame_encode_benchmark_old_vs_new) {
  using namespace srf_recycling_ws;
  const int iterations = 200;
  {
    // color: 640x480 을 2배 줄여 인코딩 (옛 기본) / 320x240 을 그대로 인코딩 (지금 기본) / 같은 320x240 을 옛 방식으로
    const int w = 640, h = 480, stride = w * 3;
    const Bytes big = picture(w, h, stride), small = picture(320, 240, 320 * 3);
    const double old_640 = micros([&] { const Bytes rgb = old_decimate_rgb(big.data(), w, h, stride, 2, false); (void)old_encode(rgb.data(), 320, 240, 320 * 3, 70); }, iterations);
    const double new_640 = micros([&] { Bytes rgb(320 * 240 * 3); decimate_rgb(big.data(), w, h, stride, 2, false, rgb.data()); (void)encode_jpeg_rgb(rgb.data(), 320, 240, 320 * 3, 70); }, iterations);
    const double old_320 = micros([&] { const Bytes rgb = old_decimate_rgb(small.data(), 320, 240, 320 * 3, 1, false); (void)old_encode(rgb.data(), 320, 240, 320 * 3, 70); }, iterations);
    const double new_320 = micros([&] { (void)encode_jpeg_rgb(small.data(), 320, 240, 320 * 3, 70); }, iterations);
    std::printf("[bench] color 640x480->320x240 jpeg: old %.0f us -> new %.0f us (x%.2f)\n", old_640, new_640, old_640 / new_640);
    std::printf("[bench] color 320x240 native jpeg:   old %.0f us -> new %.0f us (x%.2f)\n", old_320, new_320, old_320 / new_320);
  }
  {
    const int w = 640, h = 480, stride = w * 2;
    const Bytes z = random_bytes(static_cast<std::size_t>(stride) * h, 3);
    const double old_us = micros([&] { (void)old_decimate_z16(z.data(), w, h, stride, 4); }, iterations * 5);
    const double new_us = micros([&] { Bytes out(160 * 120 * 2); decimate_z16(z.data(), w, h, stride, 4, out.data()); }, iterations * 5);
    std::printf("[bench] depth 640x480 -> 160x120:    old %.1f us -> new %.1f us (x%.2f)\n", old_us, new_us, old_us / new_us);
  }
  CHECK(true);
}
