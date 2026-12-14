#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/net/topic_codec.hpp"

#include "test_framework.hpp"

SRF_TEST(image_message_roundtrip) {
  srf::msgs::Image image;
  image.header = srf::msgs::Header{12.5, "camera_color_optical_frame"};
  image.width = 4;
  image.height = 2;
  image.encoding = "jpeg";
  image.step = 0;
  image.data = {0xFF, 0xD8, 0x01, 0x02, 0x03, 0xFF, 0xD9};

  const auto* codec = srf::net::find_topic_type(typeid(srf::msgs::Image));
  CHECK(codec != nullptr);
  CHECK_EQ(static_cast<int>(srf::net::Kind::Image), static_cast<int>(codec->kind));

  srf::net::RpcWriter writer;
  codec->encode(writer, &image);
  CHECK(!writer.data.empty());
  const auto decoded = codec->decode(writer.data.data(), writer.data.size());
  CHECK(decoded != nullptr);
  if (decoded) {
    const auto& result = *static_cast<const srf::msgs::Image*>(decoded.get());
    CHECK_EQ(image.width, result.width);
    CHECK_EQ(image.height, result.height);
    CHECK_EQ(image.encoding, result.encoding);
    CHECK_EQ(image.step, result.step);
    CHECK_EQ(image.data.size(), result.data.size());
    CHECK_EQ(0, std::memcmp(image.data.data(), result.data.data(), image.data.size()));
    CHECK_NEAR(image.header.stamp, result.header.stamp, 1e-12);
    CHECK_EQ(image.header.frame_id, result.header.frame_id);
  }
}
