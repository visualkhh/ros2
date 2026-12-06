#include "view/gpu_recycling_view.hpp"

#include <QFont>
#include <QKeyEvent>
#include <QMouseEvent>
#include <QOpenGLContext>
#include <QOpenGLShaderProgram>
#include <QPainter>
#include <QTime>
#include <QSurfaceFormat>
#include <QTimer>
#include <QWheelEvent>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <utility>

#include "view/recycling_view.hpp"

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/qos.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

const char* kVertexShader = R"GLSL(
#version 120
attribute vec3 a_position;
attribute vec3 a_normal;
attribute vec2 a_uv;
uniform mat4 u_view_projection;
uniform mat4 u_model;
uniform vec2 u_uv_scale;
uniform vec2 u_uv_offset;
uniform float u_depth_bias;
varying vec3 v_world;
varying vec3 v_normal;
varying vec2 v_uv;
void main() {
  vec4 world = u_model * vec4(a_position, 1.0);
  v_world = world.xyz;
  v_normal = mat3(u_model[0].xyz, u_model[1].xyz, u_model[2].xyz) * a_normal;
  v_uv = a_uv * u_uv_scale + u_uv_offset;
  gl_Position = u_view_projection * world;
  // 접지 데칼은 바닥과 거의 같은 평면 → clip-space에서 카메라 쪽으로 살짝 당겨 z-fighting을 없앤다.
  gl_Position.z -= u_depth_bias * gl_Position.w;
}
)GLSL";

const char* kFragmentShader = R"GLSL(
#version 120
varying vec3 v_world;
varying vec3 v_normal;
varying vec2 v_uv;
uniform vec3 u_eye;
uniform vec3 u_color;
uniform float u_opacity;
uniform float u_specular;
uniform float u_shininess;
uniform float u_emissive;
uniform bool u_has_texture;
uniform sampler2D u_texture;
uniform vec3 u_sky;
uniform vec3 u_ground;
uniform vec3 u_key_direction;
uniform vec3 u_fill_direction;
uniform float u_key;
uniform float u_fill;
void main() {
  vec4 texel = u_has_texture ? texture2D(u_texture, v_uv) : vec4(1.0);
  vec3 base = u_color * texel.rgb;
  vec3 n = normalize(v_normal);
  if (!gl_FrontFacing) {
    n = -n;
  }
  vec3 view = normalize(u_eye - v_world);
  vec3 key_dir = normalize(-u_key_direction);
  vec3 fill_dir = normalize(-u_fill_direction);
  float key = max(dot(n, key_dir), 0.0);
  float fill = max(dot(n, fill_dir), 0.0);
  float up = clamp(n.z * 0.5 + 0.5, 0.0, 1.0);
  vec3 ambient = mix(u_ground, u_sky, up);
  float spec = pow(max(dot(n, normalize(key_dir + view)), 0.0), max(u_shininess, 1.0)) * u_specular;
  spec += pow(max(dot(n, normalize(fill_dir + view)), 0.0), max(u_shininess, 1.0)) * u_specular * 0.35;
  vec3 rgb = base * (ambient + u_key * key + u_fill * fill) + vec3(spec);
  rgb = mix(rgb, base, clamp(u_emissive, 0.0, 1.0));
  gl_FragColor = vec4(clamp(rgb, 0.0, 1.0), clamp(u_opacity * texel.a, 0.0, 1.0));
}
)GLSL";

}  // namespace

GpuRecyclingView::GpuRecyclingView(SharedScene& scene, srf::simulator::SnapshotStore& snapshots, srf::Node& node,
                                   std::string teleop_topic, QWidget* parent)
    : QOpenGLWidget(parent), scene_(scene), snapshots_(snapshots), node_(node),
      teleop_topic_(std::move(teleop_topic)) {
  QSurfaceFormat format = this->format();
  format.setVersion(2, 1);
  format.setProfile(QSurfaceFormat::NoProfile);
  format.setDepthBufferSize(24);
  format.setSamples(4);
  setFormat(format);

  setFocusPolicy(Qt::StrongFocus);
  setMinimumSize(480, 320);

  auto* repaint = new QTimer(this);
  connect(repaint, &QTimer::timeout, this, [this] { update(); });
  repaint->start(16);  // GPU: 60 fps 목표
  teleop_timer_ = new QTimer(this);
  connect(teleop_timer_, &QTimer::timeout, this, [this] { publish_teleop(); });
  teleop_timer_->start(50);
  fps_clock_.start();
}

GpuRecyclingView::~GpuRecyclingView() {
  if (context() == nullptr) {
    return;
  }
  makeCurrent();
  for (const auto& [mesh, buffer] : meshes_) {
    (void)mesh;
    if (buffer.vbo != 0) {
      glDeleteBuffers(1, &buffer.vbo);
    }
  }
  for (const auto& [texture, gpu] : textures_) {
    (void)texture;
    if (gpu.id != 0) {
      glDeleteTextures(1, &gpu.id);
    }
  }
  for (const auto& [texture, gpu] : decal_textures_) {
    (void)texture;
    if (gpu.id != 0) {
      glDeleteTextures(1, &gpu.id);
    }
  }
  program_.reset();
  doneCurrent();
}

void GpuRecyclingView::reset_camera() {
  yaw_ = 0.35;
  pitch_ = 0.55;
  distance_ = 2.6;
  follow_ = true;
  update();
}

void GpuRecyclingView::initializeGL() {
  initializeOpenGLFunctions();
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  glDisable(GL_CULL_FACE);
  glEnable(GL_MULTISAMPLE);
  glClearColor(lighting_.background[0], lighting_.background[1], lighting_.background[2], 1.0F);

  program_ = std::make_unique<QOpenGLShaderProgram>();
  program_->addShaderFromSourceCode(QOpenGLShader::Vertex, kVertexShader);
  program_->addShaderFromSourceCode(QOpenGLShader::Fragment, kFragmentShader);
  program_->bindAttributeLocation("a_position", 0);
  program_->bindAttributeLocation("a_normal", 1);
  program_->bindAttributeLocation("a_uv", 2);
  if (!program_->link()) {
    std::fprintf(stderr, "[gpu view] shader link 실패: %s\n", program_->log().toUtf8().constData());
    program_.reset();
    return;
  }
  u_view_projection_ = program_->uniformLocation("u_view_projection");
  u_model_ = program_->uniformLocation("u_model");
  u_eye_ = program_->uniformLocation("u_eye");
  u_color_ = program_->uniformLocation("u_color");
  u_opacity_ = program_->uniformLocation("u_opacity");
  u_specular_ = program_->uniformLocation("u_specular");
  u_shininess_ = program_->uniformLocation("u_shininess");
  u_emissive_ = program_->uniformLocation("u_emissive");
  u_has_texture_ = program_->uniformLocation("u_has_texture");
  u_texture_ = program_->uniformLocation("u_texture");
  u_uv_scale_ = program_->uniformLocation("u_uv_scale");
  u_uv_offset_ = program_->uniformLocation("u_uv_offset");
  u_depth_bias_ = program_->uniformLocation("u_depth_bias");
  u_sky_ = program_->uniformLocation("u_sky");
  u_ground_ = program_->uniformLocation("u_ground");
  u_key_direction_ = program_->uniformLocation("u_key_direction");
  u_fill_direction_ = program_->uniformLocation("u_fill_direction");
  u_key_ = program_->uniformLocation("u_key");
  u_fill_ = program_->uniformLocation("u_fill");
}

render::Camera GpuRecyclingView::make_camera(int width, int height) const {
  render::Camera camera;
  camera.width = width;
  camera.height = height;
  camera.set_fov(60.0 * kPi / 180.0);
  camera.near = 0.02;
  const render::Vec3 eye{target_.x - distance_ * std::cos(pitch_) * std::cos(yaw_),
                         target_.y - distance_ * std::cos(pitch_) * std::sin(yaw_),
                         target_.z + distance_ * std::sin(pitch_)};
  camera.world_from_optical = render::Pose::scale_free_look(eye, target_);
  return camera;
}

QMatrix4x4 GpuRecyclingView::view_projection(const render::Camera& camera, int width, int height) const {
  const double w = std::max(1, width);
  const double h = std::max(1, height);
  QMatrix4x4 projection;
  projection.setToIdentity();
  projection(0, 0) = static_cast<float>(2.0 * camera.fx / w);
  projection(0, 2) = static_cast<float>(2.0 * camera.cx / w - 1.0);
  projection(1, 1) = static_cast<float>(-2.0 * camera.fy / h);
  projection(1, 2) = static_cast<float>(1.0 - 2.0 * camera.cy / h);
  projection(2, 2) = static_cast<float>((camera.far + camera.near) / (camera.far - camera.near));
  projection(2, 3) = static_cast<float>(-2.0 * camera.far * camera.near / (camera.far - camera.near));
  projection(3, 2) = 1.0F;
  projection(3, 3) = 0.0F;

  // 광학 프레임(+z 앞, +y 아래) → GL. view = optical_from_world.
  const render::Pose view = camera.world_from_optical.inverse();
  QMatrix4x4 view_matrix;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      view_matrix(r, c) = static_cast<float>(view.r[r][c]);
    }
    view_matrix(r, 3) = static_cast<float>(r == 0 ? view.t.x : (r == 1 ? view.t.y : view.t.z));
  }
  view_matrix(3, 0) = view_matrix(3, 1) = view_matrix(3, 2) = 0.0F;
  view_matrix(3, 3) = 1.0F;
  return projection * view_matrix;
}

unsigned GpuRecyclingView::mesh_buffer(const std::shared_ptr<const render::Mesh>& mesh_ptr) {
  const render::Mesh& mesh = *mesh_ptr;
  if (const auto found = meshes_.find(&mesh); found != meshes_.end()) {
    return found->second.vbo;
  }
  std::vector<float> data;
  data.reserve(mesh.positions.size() * 3 * 8);
  const bool has_normals = mesh.normals.size() == mesh.positions.size();
  const bool has_uvs = mesh.uvs.size() == mesh.positions.size();
  for (std::size_t i = 0; i < mesh.positions.size(); ++i) {
    const auto& p = mesh.positions[i];
    render::F3 face{0, 0, 1};
    if (!has_normals) {
      const render::F3 e1{p[1].x - p[0].x, p[1].y - p[0].y, p[1].z - p[0].z};
      const render::F3 e2{p[2].x - p[0].x, p[2].y - p[0].y, p[2].z - p[0].z};
      face = {e1.y * e2.z - e1.z * e2.y, e1.z * e2.x - e1.x * e2.z, e1.x * e2.y - e1.y * e2.x};
      const float len = std::sqrt(face.x * face.x + face.y * face.y + face.z * face.z);
      if (len > 1e-8F) {
        face = {face.x / len, face.y / len, face.z / len};
      }
    }
    for (int k = 0; k < 3; ++k) {
      const render::F3 n = has_normals ? mesh.normals[i][k] : face;
      const render::UV uv = has_uvs ? mesh.uvs[i][k] : render::UV{0.0F, 0.0F};
      data.insert(data.end(), {p[k].x, p[k].y, p[k].z, n.x, n.y, n.z, uv.u, uv.v});
    }
  }
  GpuMesh gpu;
  gpu.keep = mesh_ptr;
  gpu.vertices = static_cast<int>(mesh.positions.size() * 3);
  glGenBuffers(1, &gpu.vbo);
  glBindBuffer(GL_ARRAY_BUFFER, gpu.vbo);
  glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(float)), data.data(), GL_STATIC_DRAW);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
  meshes_.emplace(&mesh, gpu);
  return gpu.vbo;
}

unsigned GpuRecyclingView::texture_id(const std::shared_ptr<const render::Texture>& texture_ptr, bool decal) {
  const render::Texture& texture = *texture_ptr;
  auto& cache = decal ? decal_textures_ : textures_;
  if (const auto found = cache.find(&texture); found != cache.end()) {
    return found->second.id;
  }
  GpuTexture gpu;
  gpu.keep = texture_ptr;
  glGenTextures(1, &gpu.id);
  glBindTexture(GL_TEXTURE_2D, gpu.id);
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, texture.width, texture.height, 0, GL_RGBA, GL_UNSIGNED_BYTE,
               texture.rgba.data());
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
  if (decal) {
    // 그림자 데칼: 밉맵 LOD 흔들림이 깜빡임을 만들므로 밉맵 없이.
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
  } else {
    // 일반 텍스처: 밉맵 + 이방성 필터로 바닥/매트의 반짝임(aliasing)을 줄인다.
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR_MIPMAP_LINEAR);
    glGenerateMipmap(GL_TEXTURE_2D);
    GLfloat max_aniso = 1.0F;
    glGetFloatv(0x84FF, &max_aniso);  // GL_MAX_TEXTURE_MAX_ANISOTROPY_EXT
    if (max_aniso > 1.0F) {
      glTexParameterf(GL_TEXTURE_2D, 0x84FE, std::min(8.0F, max_aniso));  // GL_TEXTURE_MAX_ANISOTROPY_EXT
    }
  }
  glBindTexture(GL_TEXTURE_2D, 0);
  cache.emplace(&texture, gpu);
  return gpu.id;
}

void GpuRecyclingView::draw_instance(const render::Instance& instance) {
  const auto found = meshes_.find(instance.mesh.get());
  if (found == meshes_.end() || found->second.vbo == 0 || found->second.vertices <= 0) {
    return;
  }
  const render::Pose& pose = instance.pose;
  QMatrix4x4 model;
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) {
      model(r, c) = static_cast<float>(pose.r[r][c]);
    }
  }
  model(0, 3) = static_cast<float>(pose.t.x);
  model(1, 3) = static_cast<float>(pose.t.y);
  model(2, 3) = static_cast<float>(pose.t.z);
  model(3, 0) = model(3, 1) = model(3, 2) = 0.0F;
  model(3, 3) = 1.0F;

  const render::Material& material = instance.material;
  // Multiply 데칼(그림자)은 조명·스페큘러를 받으면 회색으로 뜨고 깜빡인다 → 검정 알파만 쓴다.
  const bool decal = material.blend == render::Blend::Multiply;
  glUniformMatrix4fv(u_model_, 1, GL_FALSE, model.constData());
  glUniform3f(u_color_, material.color[0], material.color[1], material.color[2]);
  glUniform1f(u_opacity_, material.opacity);
  glUniform1f(u_specular_, decal ? 0.0F : material.specular);
  glUniform1f(u_shininess_, material.shininess);
  glUniform1f(u_emissive_, decal ? 1.0F : material.emissive);
  glUniform2f(u_uv_scale_, material.uv_scale[0], material.uv_scale[1]);
  glUniform2f(u_uv_offset_, material.uv_offset[0], material.uv_offset[1]);
  glUniform1f(u_depth_bias_, 0.0F);  // 데칼은 polygon offset으로만 (clip-space bias는 너무 크면 로봇과 교차한다)

  unsigned texture = 0;
  if (material.texture) {
    texture = texture_id(material.texture, decal);
  }
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, texture);
  glUniform1i(u_texture_, 0);
  glUniform1i(u_has_texture_, texture != 0 ? 1 : 0);

  glBindBuffer(GL_ARRAY_BUFFER, found->second.vbo);
  const GLsizei stride = static_cast<GLsizei>(8 * sizeof(float));
  glEnableVertexAttribArray(0);
  glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(0));
  glEnableVertexAttribArray(1);
  glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(3 * sizeof(float)));
  glEnableVertexAttribArray(2);
  glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, reinterpret_cast<const void*>(6 * sizeof(float)));
  glDrawArrays(GL_TRIANGLES, 0, found->second.vertices);
  glDisableVertexAttribArray(0);
  glDisableVertexAttribArray(1);
  glDisableVertexAttribArray(2);
  glBindBuffer(GL_ARRAY_BUFFER, 0);
}

void GpuRecyclingView::paintGL() {
  const auto snapshot = snapshots_.latest();
  if (follow_ && snapshot) {
    target_.x = snapshot->robot_pose.x;
    target_.y = snapshot->robot_pose.y;
  }
  {
    std::lock_guard<std::mutex> lock(scene_.mutex);
    instances_ = scene_.instances;
  }
  const int w = std::max(1, width());
  const int h = std::max(1, height());
  camera_ = make_camera(w, h);
  const QMatrix4x4 vp = view_projection(camera_, w, h);

  QPainter painter(this);
  painter.beginNativePainting();
  // QPainter가 프레임마다 GL 상태를 바꾼다. 깊이 테스트를 여기서 다시 켜야
  // 앞의 물체가 뒤의 물체를 가린다 (로봇이 작업자 몸을 뚫고 보이던 문제).
  glEnable(GL_DEPTH_TEST);
  glDepthFunc(GL_LESS);
  const double dpr = devicePixelRatioF();
  glViewport(0, 0, static_cast<GLsizei>(w * dpr), static_cast<GLsizei>(h * dpr));
  glClearColor(lighting_.background[0], lighting_.background[1], lighting_.background[2], 1.0F);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  if (program_ && program_->isLinked()) {
    program_->bind();
    glUniformMatrix4fv(u_view_projection_, 1, GL_FALSE, vp.constData());
    const render::Vec3 eye = camera_.world_from_optical.t;
    glUniform3f(u_eye_, static_cast<float>(eye.x), static_cast<float>(eye.y), static_cast<float>(eye.z));
    glUniform3f(u_sky_, lighting_.sky[0], lighting_.sky[1], lighting_.sky[2]);
    glUniform3f(u_ground_, lighting_.ground[0], lighting_.ground[1], lighting_.ground[2]);
    glUniform3f(u_key_direction_, static_cast<float>(lighting_.key_direction.x),
                static_cast<float>(lighting_.key_direction.y), static_cast<float>(lighting_.key_direction.z));
    glUniform3f(u_fill_direction_, static_cast<float>(lighting_.fill_direction.x),
                static_cast<float>(lighting_.fill_direction.y), static_cast<float>(lighting_.fill_direction.z));
    glUniform1f(u_key_, lighting_.key);
    glUniform1f(u_fill_, lighting_.fill);

    // 진실 화면은 불투명(opaque)만 그린다. 반투명 그림자·유리·비닐을 섞으면
    // 겹친 부분이 비쳐 보여 형상이 헷갈린다. 가려진 부분은 카메라를 돌려 본다.
    glDisable(GL_BLEND);
    glDepthMask(GL_TRUE);
    std::vector<const render::Instance*> see_through;
    for (const auto& instance : instances_) {
      if (!instance.mesh || instance.material.blend == render::Blend::Multiply) {
        continue;
      }
      // 첫 사용이면 여기서 GPU 버퍼를 만든다.
      if (meshes_.find(instance.mesh.get()) == meshes_.end()) {
        mesh_buffer(instance.mesh);
      }
      if (instance.material.see_through && instance.material.blend == render::Blend::Alpha) {
        see_through.push_back(&instance);  // 불투명을 다 그린 뒤 먼 것부터 섞는다
        continue;
      }
      draw_instance(instance);
    }
    if (!see_through.empty()) {  // 투명 PET 병 (뒤가 비친다)
      std::sort(see_through.begin(), see_through.end(), [&](const render::Instance* a, const render::Instance* b) {
        const auto d2 = [&](const render::Instance* i) {
          const double dx = i->pose.t.x - eye.x, dy = i->pose.t.y - eye.y, dz = i->pose.t.z - eye.z;
          return dx * dx + dy * dy + dz * dz;
        };
        return d2(a) > d2(b);
      });
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glDepthMask(GL_FALSE);
      for (const auto* instance : see_through) draw_instance(*instance);
      glDepthMask(GL_TRUE);
      glDisable(GL_BLEND);
    }
    program_->release();
  }
  painter.endNativePainting();

  // 라이다 (진실, 잡음 없음)
  if (show_scan_ && snapshot && !snapshot->scan_ranges.empty()) {
    const render::Pose optical_from_world = camera_.world_from_optical.inverse();
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor(255, 70, 70, 210));
    const auto& pose = snapshot->scan_pose;
    const std::size_t beams = snapshot->scan_ranges.size();
    for (std::size_t i = 0; i < beams; ++i) {
      const float r = snapshot->scan_ranges[i];
      if (!std::isfinite(r) || r <= 0.0F) {
        continue;
      }
      const double a = pose.theta + 2 * kPi * static_cast<double>(i) / static_cast<double>(beams);
      const render::Vec3 p = optical_from_world.apply({pose.x + r * std::cos(a), pose.y + r * std::sin(a), 0.122});
      if (p.z < 0.05) {
        continue;
      }
      painter.drawEllipse(QPointF(camera_.fx * p.x / p.z + camera_.cx, camera_.fy * p.y / p.z + camera_.cy), 2.0, 2.0);
    }
  }

  // HUD
  ++frames_;
  if (fps_clock_.elapsed() > 1000) {
    fps_ = frames_ * 1000.0 / static_cast<double>(fps_clock_.restart());
    frames_ = 0;
  }
  if (snapshot) {
    const auto now = std::chrono::steady_clock::now();
    if (last_speed_wall_ == std::chrono::steady_clock::time_point{}) {
      last_speed_wall_ = now;
      last_speed_time_ = snapshot->time;
    }
    const double wall = std::chrono::duration<double>(now - last_speed_wall_).count();
    if (wall >= 0.5) {
      real_speed_ = (snapshot->time - last_speed_time_) / wall;
      last_speed_time_ = snapshot->time;
      last_speed_wall_ = now;
    }
    const QString hud = QStringLiteral(
                            "SIM (TRUTH · GPU)\nt=%1 s   벽시계 %13   pose: x=%2 y=%3 yaw=%4°\ncmd: v=%5 w=%6\nobjects: %7   "
                            "fps: %8   real: %9×\nfollow: %10   lidar: %11   teleop x%12")
                            .arg(snapshot->time, 0, 'f', 1)
                            .arg(snapshot->robot_pose.x, 0, 'f', 2)
                            .arg(snapshot->robot_pose.y, 0, 'f', 2)
                            .arg(snapshot->robot_pose.theta * 180.0 / kPi, 0, 'f', 0)
                            .arg(snapshot->command.linear.x, 0, 'f', 2)
                            .arg(snapshot->command.angular.z, 0, 'f', 2)
                            .arg(snapshot->objects.size())
                            .arg(fps_, 0, 'f', 1)
                            .arg(real_speed_, 0, 'f', 2)
                            .arg(follow_ ? "on" : "off")
                            .arg(show_scan_ ? "on" : "off")
                            .arg(teleop_scale_, 0, 'f', 2)
                            .arg(QTime::currentTime().toString("HH:mm:ss.zzz"));  // 벽시계: 로그 (HH:MM:SS) 와 맞춰 찾는다
    QFont font("DejaVu Sans Mono");
    font.setStyleHint(QFont::Monospace);
    font.setPointSize(10);
    painter.setFont(font);
    const QRect box = painter.boundingRect(QRect(12, std::max(12, h - 140), 620, 220),
                                           Qt::AlignLeft | Qt::AlignTop, hud);
    painter.fillRect(box.adjusted(-8, -6, 8, 6), QColor(10, 14, 20, 190));
    painter.setPen(QColor(230, 236, 245));
    painter.drawText(box, Qt::AlignLeft | Qt::AlignTop, hud);
  }
}

void GpuRecyclingView::resizeGL(int width, int height) {
  glViewport(0, 0, width, height);
}

void GpuRecyclingView::mousePressEvent(QMouseEvent* event) {
  if (editor_.press(scene_, event, make_camera(width(), height()))) {
    setFocus();
    return;
  }
  last_mouse_ = event->position().toPoint();
  orbiting_ = event->button() == Qt::LeftButton;
  panning_ = event->button() == Qt::RightButton || event->button() == Qt::MiddleButton;
  setFocus();
}

void GpuRecyclingView::mouseMoveEvent(QMouseEvent* event) {
  if (editor_.move(scene_, event, make_camera(width(), height()))) return;
  const QPoint now = event->position().toPoint();
  const QPoint delta = now - last_mouse_;
  last_mouse_ = now;
  if (orbiting_) {
    yaw_ -= delta.x() * 0.008;
    pitch_ = std::clamp(pitch_ + delta.y() * 0.006, 0.05, 1.5);
  } else if (panning_) {
    follow_ = false;
    const double k = distance_ * 0.0015;
    target_.x += (-std::sin(yaw_) * delta.x() - std::cos(yaw_) * delta.y()) * k;
    target_.y += (std::cos(yaw_) * delta.x() - std::sin(yaw_) * delta.y()) * k;
  }
  update();
}

void GpuRecyclingView::mouseReleaseEvent(QMouseEvent* event) {
  (void)event;
  if (editor_.release(scene_)) return;
  orbiting_ = panning_ = false;
}

void GpuRecyclingView::wheelEvent(QWheelEvent* event) {
  distance_ = std::clamp(distance_ * std::pow(0.999, event->angleDelta().y()), 0.3, 40.0);
  update();
}

void GpuRecyclingView::keyPressEvent(QKeyEvent* event) {
  if (event->isAutoRepeat()) {
    return;
  }
  switch (event->key()) {
    case Qt::Key_F: follow_ = !follow_; break;
    case Qt::Key_L: show_scan_ = !show_scan_; break;
    case Qt::Key_C:
      follow_ = false;
      target_ = {0, 0, 0};
      if (const auto snapshot = snapshots_.latest()) {
        target_ = {snapshot->robot_pose.x, snapshot->robot_pose.y, 0.0};
      }
      distance_ = 3.5;
      pitch_ = 0.9;
      break;
    case Qt::Key_Q: teleop_scale_ = std::min(4.0, teleop_scale_ * 1.25); break;
    case Qt::Key_Z: teleop_scale_ = std::max(0.1, teleop_scale_ / 1.25); break;
    default: keys_.insert(event->key());
  }
  update();
}

void GpuRecyclingView::keyReleaseEvent(QKeyEvent* event) {
  if (!event->isAutoRepeat()) {
    keys_.remove(event->key());
  }
}

void GpuRecyclingView::focusOutEvent(QFocusEvent* event) {
  (void)event;
  keys_.clear();
}

void GpuRecyclingView::publish_teleop() {
  const auto held = [this](std::initializer_list<int> keys) {
    return std::any_of(keys.begin(), keys.end(), [this](int key) { return keys_.contains(key); });
  };
  const double forward = (held({Qt::Key_W, Qt::Key_Up}) ? 1.0 : 0.0) - (held({Qt::Key_S, Qt::Key_Down}) ? 1.0 : 0.0);
  const double left = (held({Qt::Key_A, Qt::Key_Left}) ? 1.0 : 0.0) - (held({Qt::Key_D, Qt::Key_Right}) ? 1.0 : 0.0);
  const double linear = 0.26 * teleop_scale_ * forward;
  const double angular = 1.5 * teleop_scale_ * left;
  if (linear != 0.0 || angular != 0.0 || last_linear_ != 0.0 || last_angular_ != 0.0) {
    node_.publish(teleop_topic_, srf::msgs::Twist{{linear, 0.0, 0.0}, {0.0, 0.0, angular}}, srf::QOS_COMMAND);
  }
  last_linear_ = linear;
  last_angular_ = angular;
}

bool gpu_renderer_available() {
  static const bool available = [] {
    if (qEnvironmentVariable("SRF_RECYCLING_WS_VIEW").compare("cpu", Qt::CaseInsensitive) == 0) {
      return false;
    }
    QOpenGLContext probe;
    QSurfaceFormat format;
    format.setVersion(2, 1);
    format.setDepthBufferSize(24);
    probe.setFormat(format);
    return probe.create();
  }();
  return available;
}

QWidget* make_scene_view(SharedScene& scene, srf::simulator::SnapshotStore& snapshots, srf::Node& node,
                         std::string teleop_topic, QWidget* parent) {
  if (gpu_renderer_available()) {
    return new GpuRecyclingView(scene, snapshots, node, std::move(teleop_topic), parent);
  }
  return new RecyclingView(scene, snapshots, node, std::move(teleop_topic), parent);
}

}  // namespace srf_recycling_ws::sim
