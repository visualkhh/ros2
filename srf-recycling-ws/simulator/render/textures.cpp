#include "render/textures.hpp"

#include <QImage>
#include <QString>

#include <cstring>
#include <map>
#include <mutex>

namespace srf_recycling_ws::sim::textures {

namespace {

// 실제 사진에서 만든 텍스처: photo/<폴더>/<파일 이름(.png 제외)> -> simulator/assets/photos/<폴더>/<이름>.png
// (사진과 만드는 스크립트 make_textures.py 는 simulator/assets 에 있다.) 없거나 모르는 이름은 분홍으로 보여 바로 알아챈다.
QImage make(const std::string& name) {
  if (name.rfind("photo/", 0) == 0) {
    const QImage image(QString::fromStdString(std::string(SRF_RECYCLING_WS_PHOTO_DIR) + "/" + name.substr(6) + ".png"));
    if (!image.isNull()) return image.convertToFormat(QImage::Format_RGBA8888);
  }
  QImage missing(8, 8, QImage::Format_RGBA8888);
  missing.fill(QColor(255, 0, 255));
  return missing;
}

}  // namespace

std::shared_ptr<render::Texture> from_image(const QImage& image) {
  const QImage rgba = image.convertToFormat(QImage::Format_RGBA8888);
  auto texture = std::make_shared<render::Texture>();
  texture->width = rgba.width();
  texture->height = rgba.height();
  texture->rgba.resize(static_cast<std::size_t>(rgba.width()) * static_cast<std::size_t>(rgba.height()) * 4);
  for (int y = 0; y < rgba.height(); ++y) {
    std::memcpy(&texture->rgba[static_cast<std::size_t>(y) * static_cast<std::size_t>(rgba.width()) * 4],
                rgba.constScanLine(y), static_cast<std::size_t>(rgba.width()) * 4);
  }
  return texture;
}

std::shared_ptr<const render::Texture> get(const std::string& name) {
  static std::mutex mutex;
  static std::map<std::string, std::shared_ptr<const render::Texture>> cache;
  {
    std::lock_guard<std::mutex> lock(mutex);
    if (const auto found = cache.find(name); found != cache.end()) {
      return found->second;
    }
  }
  auto texture = from_image(make(name));  // 잠금 밖에서 읽는다 (느릴 수 있다)
  std::lock_guard<std::mutex> lock(mutex);
  return cache.emplace(name, std::move(texture)).first->second;
}

}  // namespace srf_recycling_ws::sim::textures
