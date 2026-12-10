#include "frame_encode.hpp"

#include <cstddef>
#include <cstdio>  // jpeglib.h 가 size_t · FILE 을 먼저 요구한다

#include <jpeglib.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <csetjmp>
#include <cstdlib>
#include <cstring>

namespace srf_recycling_ws {

namespace {

struct JpegErrorManager {
  jpeg_error_mgr pub;
  std::jmp_buf jump;
};

void jpeg_error_exit(j_common_ptr info) { std::longjmp(reinterpret_cast<JpegErrorManager*>(info->err)->jump, 1); }

// 스레드마다 하나: 출력 버퍼 (jpeg_mem_dest 가 쓴다). 용량을 원본 크기로 한 번 잡아 두면 프레임마다 realloc 이 없다.
struct OutputBuffer {
  unsigned char* data = nullptr;
  unsigned long capacity = 0;
  ~OutputBuffer() { std::free(data); }
};

}  // namespace

std::vector<std::uint8_t> encode_jpeg_rgb(const std::uint8_t* bytes, int width, int height, int stride, int quality) {
  if (bytes == nullptr || width <= 0 || height <= 0 || stride < width * 3) return {};
  thread_local OutputBuffer buffer;
  // JPEG 이 원본(RGB8)보다 커지는 일은 없다고 본다. 넘치면 라이브러리가 새 버퍼를 잡으니 안전하다 (아래에서 해제).
  const unsigned long need = static_cast<unsigned long>(width) * static_cast<unsigned long>(height) * 3 + 4096;
  if (buffer.capacity < need) {
    std::free(buffer.data);
    buffer.data = static_cast<unsigned char*>(std::malloc(need));
    buffer.capacity = buffer.data != nullptr ? need : 0;
    if (buffer.data == nullptr) return {};
  }

  jpeg_compress_struct compressor{};
  JpegErrorManager error{};
  compressor.err = jpeg_std_error(&error.pub);
  error.pub.error_exit = jpeg_error_exit;
  unsigned char* output = buffer.data;
  unsigned long output_size = buffer.capacity;
  bool created = false;
  if (setjmp(error.jump) != 0) {
    if (created) jpeg_destroy_compress(&compressor);
    if (output != buffer.data) std::free(output);
    return {};
  }
  jpeg_create_compress(&compressor);
  created = true;
  jpeg_mem_dest(&compressor, &output, &output_size);
  compressor.image_width = static_cast<JDIMENSION>(width);
  compressor.image_height = static_cast<JDIMENSION>(height);
  compressor.input_components = 3;
  compressor.in_color_space = JCS_RGB;
  jpeg_set_defaults(&compressor);
  jpeg_set_quality(&compressor, std::clamp(quality, 1, 100), TRUE);
  compressor.dct_method = JDCT_FASTEST;
  jpeg_start_compress(&compressor, TRUE);
  JSAMPROW rows[16];  // 한 번에 여러 줄 (4:2:0 의 MCU 높이 16)
  while (compressor.next_scanline < compressor.image_height) {
    const int count = static_cast<int>(std::min<JDIMENSION>(16, compressor.image_height - compressor.next_scanline));
    for (int i = 0; i < count; ++i) {
      rows[i] = const_cast<JSAMPROW>(bytes + static_cast<std::size_t>(compressor.next_scanline + i) * static_cast<std::size_t>(stride));
    }
    jpeg_write_scanlines(&compressor, rows, static_cast<JDIMENSION>(count));
  }
  jpeg_finish_compress(&compressor);
  std::vector<std::uint8_t> result(output, output + output_size);
  jpeg_destroy_compress(&compressor);
  if (output != buffer.data) std::free(output);  // 넘쳐서 라이브러리가 따로 잡은 버퍼
  return result;
}

std::vector<std::uint8_t> encode_depth_jpeg(const std::uint8_t* z16, int width, int height, int stride, int factor, int quality) {
  static const auto lut = [] {  // camera.js DEPTH_LUT 와 같은 256 색 (파랑 → 초록 → 빨강)
    std::array<std::uint8_t, 256 * 3> table{};
    const auto channel = [](double v) { return static_cast<std::uint8_t>(std::lround(std::clamp(v, 0.0, 1.0) * 255.0)); };
    for (int i = 0; i < 256; ++i) {
      const double t = i / 255.0;
      table[i * 3] = channel(1.5 - std::abs(4 * t - 3));
      table[i * 3 + 1] = channel(1.5 - std::abs(4 * t - 2));
      table[i * 3 + 2] = channel(1.5 - std::abs(4 * t - 1));
    }
    return table;
  }();
  factor = std::max(1, factor);
  const int ow = width / factor, oh = height / factor;
  if (z16 == nullptr || ow <= 0 || oh <= 0 || stride < width * 2) return {};
  std::vector<std::uint8_t> rgb(static_cast<std::size_t>(ow) * static_cast<std::size_t>(oh) * 3, 0);
  std::uint8_t* d = rgb.data();
  for (int y = 0; y < oh; ++y) {
    const std::uint8_t* s = z16 + static_cast<std::size_t>(y * factor) * static_cast<std::size_t>(stride);
    for (int x = 0; x < ow; ++x, d += 3) {
      const std::uint8_t* p = s + static_cast<std::size_t>(x * factor) * 2;
      const int mm = p[0] | (p[1] << 8);
      if (mm == 0) continue;
      const double t = std::clamp((mm / 1000.0 - 0.2) / 2.8, 0.0, 1.0);
      std::memcpy(d, &lut[static_cast<std::size_t>(std::lround(t * 255.0)) * 3], 3);
    }
  }
  return encode_jpeg_rgb(rgb.data(), ow, oh, ow * 3, quality);
}

void decimate_rgb(const std::uint8_t* src, int width, int height, int stride, int factor, bool bgr, std::uint8_t* out) {
  const int ow = width / factor, oh = height / factor;
  for (int y = 0; y < oh; ++y) {
    const std::uint8_t* s = src + static_cast<std::size_t>(y * factor) * static_cast<std::size_t>(stride);
    std::uint8_t* d = out + static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) * 3;
    const std::size_t step = static_cast<std::size_t>(factor) * 3;
    if (bgr) {
      for (int x = 0; x < ow; ++x, s += step, d += 3) {
        d[0] = s[2];
        d[1] = s[1];
        d[2] = s[0];
      }
    } else if (factor == 1) {
      std::memcpy(d, s, static_cast<std::size_t>(ow) * 3);
    } else {
      for (int x = 0; x < ow; ++x, s += step, d += 3) std::memcpy(d, s, 3);
    }
  }
}

void decimate_z16(const std::uint8_t* src, int width, int height, int stride, int factor, std::uint8_t* out) {
  const int ow = width / factor, oh = height / factor;
  for (int y = 0; y < oh; ++y) {
    const std::uint8_t* s = src + static_cast<std::size_t>(y * factor) * static_cast<std::size_t>(stride);
    std::uint8_t* d = out + static_cast<std::size_t>(y) * static_cast<std::size_t>(ow) * 2;
    if (factor == 1) {
      std::memcpy(d, s, static_cast<std::size_t>(ow) * 2);
    } else {
      const std::size_t step = static_cast<std::size_t>(factor) * 2;
      for (int x = 0; x < ow; ++x, s += step, d += 2) std::memcpy(d, s, 2);
    }
  }
}

}  // namespace srf_recycling_ws
