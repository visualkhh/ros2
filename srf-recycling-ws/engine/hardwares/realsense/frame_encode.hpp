#pragma once

#include <cstdint>
#include <vector>

namespace srf_recycling_ws {

// RealSense 프레임 가공 (librealsense 와 무관한 순수 함수 — 워커 스레드에서 프레임마다 부른다).

// RGB8 (줄 간격 stride 바이트) → JPEG. 출력 버퍼를 스레드마다 재사용하고 DCT 는 빠른 쪽(JDCT_FASTEST)을 쓴다.
[[nodiscard]] std::vector<std::uint8_t> encode_jpeg_rgb(const std::uint8_t* rgb, int width, int height, int stride, int quality);

// factor 칸마다 한 픽셀씩 (최근접) 뽑는다. out 은 (width/factor) x (height/factor) 를 빈틈없이 채운다. bgr 이면 R·B 를 바꾼다.
void decimate_rgb(const std::uint8_t* src, int width, int height, int stride, int factor, bool bgr, std::uint8_t* out);
// Z16(16비트 little-endian) 도 같은 방식으로.
void decimate_z16(const std::uint8_t* src, int width, int height, int stride, int factor, std::uint8_t* out);

}  // namespace srf_recycling_ws
