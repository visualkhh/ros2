#pragma once

// 텍스처: 실제 사진에서 만든 이미지 (simulator/assets/photos, 만드는 법은 simulator/assets/README.md).
//   이름으로 한 번 읽고 캐시한다 (스레드 안전). 없는 이름은 분홍.
#include <memory>
#include <string>

#include "render/scene_renderer.hpp"

class QImage;

namespace srf_recycling_ws::sim::textures {

// 이름: photo/<폴더>/<파일>  (예: photo/coca-cola-250ml/can_wrap)
std::shared_ptr<const render::Texture> get(const std::string& name);

// QImage → Texture (RGBA8).
std::shared_ptr<render::Texture> from_image(const QImage& image);

}  // namespace srf_recycling_ws::sim::textures
