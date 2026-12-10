#pragma once

#include "view/scene_edit.hpp"
#include <QElapsedTimer>
#include <QMatrix4x4>
#include <QOpenGLFunctions>
#include <QOpenGLWidget>
#include <QPoint>
#include <QSet>

#include <chrono>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "view/shared_scene.hpp"

class QOpenGLShaderProgram;
class QTimer;

namespace srf {
class Node;
}

namespace srf::simulator {
class SnapshotStore;
}

namespace srf_recycling_ws::sim {

// 진실 화면의 GPU(OpenGL) 렌더러. 장면 데이터(render::Instance)는 카메라와 같고,
// 그리기만 GPU로 한다. OpenGL을 못 쓰면 make_scene_view()가 CPU RecyclingView로 대체한다.
//   SRF_RECYCLING_WS_VIEW=cpu  로 강제할 수 있다 (헤드리스·스크린샷은 항상 CPU).
class GpuRecyclingView final : public QOpenGLWidget, protected QOpenGLFunctions {
 public:
  GpuRecyclingView(SharedScene& scene, srf::simulator::SnapshotStore& snapshots, srf::Node& node,
                   std::string teleop_topic, QWidget* parent = nullptr);
  ~GpuRecyclingView() override;

  void reset_camera();

 protected:
  void initializeGL() override;
  void paintGL() override;
  void resizeGL(int width, int height) override;
  void mousePressEvent(QMouseEvent* event) override;
  void mouseMoveEvent(QMouseEvent* event) override;
  void mouseReleaseEvent(QMouseEvent* event) override;
  void wheelEvent(QWheelEvent* event) override;
  void keyPressEvent(QKeyEvent* event) override;
  void keyReleaseEvent(QKeyEvent* event) override;
  void focusOutEvent(QFocusEvent* event) override;

 private:
  // 캐시 열쇠는 형상·텍스처 주소다 — 해제된 것의 주소를 새것이 재사용하면 옛 GPU 버퍼가 나와 모양이 깨진다 (장면을 새로 만들 때 물품이 섞여 보임).
  //   그래서 캐시가 shared_ptr 로 붙들어 주소가 재사용되지 않게 한다
  struct GpuMesh {
    unsigned vbo = 0;
    int vertices = 0;
    std::shared_ptr<const render::Mesh> keep;
  };
  struct GpuTexture {
    unsigned id = 0;
    std::shared_ptr<const render::Texture> keep;
  };

  unsigned mesh_buffer(const std::shared_ptr<const render::Mesh>& mesh);
  unsigned texture_id(const std::shared_ptr<const render::Texture>& texture, bool decal);
  void draw_instance(const render::Instance& instance);
  void publish_teleop();
  [[nodiscard]] render::Camera make_camera(int width, int height) const;
  [[nodiscard]] QMatrix4x4 view_projection(const render::Camera& camera, int width, int height) const;

  SharedScene& scene_;
  srf::simulator::SnapshotStore& snapshots_;
  srf::Node& node_;
  std::string teleop_topic_;

  std::vector<render::Instance> instances_;
  render::Lighting lighting_;
  render::Camera camera_;

  double yaw_ = 0.35;
  double pitch_ = 0.55;
  double distance_ = 2.6;
  render::Vec3 target_{0, 0, 0.15};
  bool follow_ = true;
  bool show_scan_ = true;
  QPoint last_mouse_;
  SceneEditor editor_;  // Ctrl+드래그로 장면 편집
  bool orbiting_ = false;
  bool panning_ = false;
  QSet<int> keys_;
  double teleop_scale_ = 1.0;
  double last_linear_ = 0.0;
  double last_angular_ = 0.0;
  QTimer* teleop_timer_ = nullptr;
  QElapsedTimer fps_clock_;
  int frames_ = 0;
  double fps_ = 0.0;
  std::chrono::steady_clock::time_point last_speed_wall_{};
  double last_speed_time_ = 0.0;
  double real_speed_ = 1.0;

  std::unique_ptr<QOpenGLShaderProgram> program_;
  std::unordered_map<const render::Mesh*, GpuMesh> meshes_;
  std::unordered_map<const render::Texture*, GpuTexture> textures_;
  std::unordered_map<const render::Texture*, GpuTexture> decal_textures_;
  int u_view_projection_ = -1;
  int u_model_ = -1;
  int u_eye_ = -1;
  int u_color_ = -1;
  int u_opacity_ = -1;
  int u_specular_ = -1;
  int u_shininess_ = -1;
  int u_emissive_ = -1;
  int u_has_texture_ = -1;
  int u_texture_ = -1;
  int u_uv_scale_ = -1;
  int u_uv_offset_ = -1;
  int u_depth_bias_ = -1;
  int u_sky_ = -1;
  int u_ground_ = -1;
  int u_key_direction_ = -1;
  int u_fill_direction_ = -1;
  int u_key_ = -1;
  int u_fill_ = -1;
};

// GPU가 가능하면 GpuRecyclingView, 아니면 CPU RecyclingView를 만든다.
[[nodiscard]] QWidget* make_scene_view(SharedScene& scene, srf::simulator::SnapshotStore& snapshots,
                                       srf::Node& node, std::string teleop_topic, QWidget* parent);
[[nodiscard]] bool gpu_renderer_available();

}  // namespace srf_recycling_ws::sim
