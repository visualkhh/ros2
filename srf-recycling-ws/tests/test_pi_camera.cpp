// Pi 카메라: MJPEG 스트림에서 JPEG 한 장씩 자르기 (장치 없이)
#include <cstdint>
#include <vector>

#include "hardwares/picamera/pi_camera.hpp"
#include "test_framework.hpp"

namespace {

using Bytes = std::vector<std::uint8_t>;
// 가짜 JPEG: SOI, 본문(FF 는 FF 00 로 이스케이프), EOI
Bytes jpeg(std::initializer_list<std::uint8_t> body) {
  Bytes out = {0xFF, 0xD8};
  out.insert(out.end(), body.begin(), body.end());
  out.push_back(0xFF);
  out.push_back(0xD9);
  return out;
}

}  // namespace

SRF_TEST(pi_camera_splits_jpeg_frames_across_chunks) {
  srf_recycling_ws::JpegFrameSplitter splitter;
  const Bytes a = jpeg({1, 2, 0xFF, 0x00, 3});
  const Bytes b = jpeg({9});
  Bytes stream = {0x00, 0x11};  // 앞 쓰레기
  stream.insert(stream.end(), a.begin(), a.end());
  stream.insert(stream.end(), b.begin(), b.end());
  // 아무 데서나 끊어 넣어도 (FF | D9 사이 포함) 두 장이 온전히 나온다
  std::vector<Bytes> frames;
  for (std::size_t i = 0; i < stream.size(); ++i) {
    splitter.push(&stream[i], 1);
    while (auto f = splitter.pop()) frames.push_back(*f);
  }
  CHECK_EQ(static_cast<std::size_t>(2), frames.size());
  CHECK(frames[0] == a);
  CHECK(frames[1] == b);
  CHECK(!splitter.pop().has_value());
}

SRF_TEST(pi_camera_waits_for_frame_end) {
  srf_recycling_ws::JpegFrameSplitter splitter;
  const Bytes a = jpeg({1, 2, 3});
  splitter.push(a.data(), a.size() - 2);  // EOI 가 아직 안 왔다
  CHECK(!splitter.pop().has_value());
  splitter.push(a.data() + a.size() - 2, 2);
  const auto frame = splitter.pop();
  CHECK(frame.has_value());
  CHECK(*frame == a);
}
