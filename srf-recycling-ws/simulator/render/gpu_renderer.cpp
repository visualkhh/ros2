#include "render/gpu_renderer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <unordered_map>

#if defined(SRF_RECYCLING_WS_GPU_EGL)
#define GL_GLEXT_PROTOTYPES 1
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <GL/gl.h>
#include <GL/glext.h>
#define SRF_GPU 1
#elif defined(SRF_RECYCLING_WS_GPU_CGL)
#define GL_SILENCE_DEPRECATION 1
#include <OpenGL/OpenGL.h>
#include <OpenGL/gl3.h>
#define SRF_GPU 1
#endif

namespace srf_recycling_ws::sim::render {

namespace {

std::string mode() {
  const char* m = std::getenv("SRF_RECYCLING_WS_CAMERA_RENDER");
  return m ? std::string(m) : std::string("auto");
}

#if defined(SRF_GPU)

constexpr const char* kVertex = R"(#version 330 core
layout(location = 0) in vec3 a_pos;
layout(location = 1) in vec3 a_nrm;
layout(location = 2) in vec2 a_uv;
uniform mat4 u_model;   // 메시 → 광학 (+z 앞, +y 아래)
uniform mat3 u_normal;  // 회전만
uniform mat4 u_proj;
out vec3 v_p;
out vec3 v_n;
out vec2 v_uv;
void main() {
  vec4 p = u_model * vec4(a_pos, 1.0);
  v_p = p.xyz;
  v_n = u_normal * a_nrm;
  v_uv = a_uv;
  gl_Position = u_proj * p;
}
)";

// scene_renderer.cpp shade() 와 같은 식 (양면 · 반구 주변광 · 두 방향광 · Blinn 광택 · 발광)
constexpr const char* kFragment = R"(#version 330 core
in vec3 v_p;
in vec3 v_n;
in vec2 v_uv;
uniform vec3 u_color;
uniform float u_opacity;
uniform int u_has_tex;
uniform sampler2D u_tex;
uniform vec2 u_uv_scale;
uniform vec2 u_uv_offset;
uniform float u_spec;
uniform float u_shin;
uniform float u_emissive;
uniform vec3 u_key;
uniform vec3 u_fill;
uniform vec3 u_up;
uniform float u_key_k;
uniform float u_fill_k;
uniform vec3 u_sky;
uniform vec3 u_ground;
uniform int u_pass;  // 0 불투명 · 1 투명 색 (섞기) · 2 투명 깊이 (거의 불투명한 곳만)
uniform int u_id;
layout(location = 0) out vec4 o_color;
layout(location = 1) out float o_z;
layout(location = 2) out int o_id;
void main() {
  vec4 albedo = vec4(u_color, u_opacity);
  if (u_has_tex != 0) albedo *= texture(u_tex, v_uv * u_uv_scale + u_uv_offset);
  if (u_pass == 2 && albedo.a < 0.6) discard;
  vec3 n = normalize(v_n);
  vec3 view = normalize(-v_p);
  if (dot(n, view) < 0.0) n = -n;
  float up = dot(n, u_up) * 0.5 + 0.5;
  float kd = u_key_k * max(0.0, dot(n, u_key)) + u_fill_k * max(0.0, dot(n, u_fill));
  vec3 h = normalize(u_key + view);
  float spec = u_spec * pow(max(0.0, dot(n, h)), u_shin) * u_key_k * 1.6;
  vec3 lit = albedo.rgb * (mix(u_ground, u_sky, up) + kd) + spec;
  vec3 c = u_emissive >= 1.0 ? albedo.rgb : lit * (1.0 - u_emissive) + albedo.rgb * u_emissive;
  o_color = vec4(c, u_pass == 0 ? 1.0 : albedo.a);
  o_z = v_p.z;
  o_id = u_id;
}
)";

// 배경: 위로 갈수록 살짝 밝게 (CPU 와 같다 — 화면 행 0 이 framebuffer 아래)
constexpr const char* kBackVertex = R"(#version 330 core
const vec2 pos[3] = vec2[3](vec2(-1.0, -1.0), vec2(3.0, -1.0), vec2(-1.0, 3.0));
void main() { gl_Position = vec4(pos[gl_VertexID], 1.0, 1.0); }
)";
constexpr const char* kBackFragment = R"(#version 330 core
uniform vec3 u_background;
uniform float u_height;
layout(location = 0) out vec4 o_color;
layout(location = 1) out float o_z;
layout(location = 2) out int o_id;
void main() {
  float t = 1.0 - floor(gl_FragCoord.y) / u_height;
  o_color = vec4(u_background * (0.85 + 0.25 * t), 1.0);
  o_z = 1.0e30;
  o_id = -1;
}
)";

class GpuRenderer {
 public:
  bool init(std::string& name) {
    if (!create_context(name)) return false;
    program_ = link(kVertex, kFragment);
    back_program_ = link(kBackVertex, kBackFragment);
    if (program_ == 0 || back_program_ == 0) return false;
    glGenVertexArrays(1, &vao_);
    glGenVertexArrays(1, &empty_vao_);
    return glGetError() == GL_NO_ERROR;
  }

  bool render(const Camera& base_camera, const std::vector<Instance>& instances, const Lighting& lighting, Frame& frame,
              const RenderOptions& options) {
    ++frame_no_;
    const int ss = std::max(1, options.supersample);
    Camera camera = base_camera;
    camera.width *= ss;
    camera.height *= ss;
    camera.fx *= ss;
    camera.fy *= ss;
    camera.cx *= ss;
    camera.cy *= ss;
    const int width = camera.width, height = camera.height;
    if (!ensure_target(width, height)) return false;

    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glViewport(0, 0, width, height);
    const GLenum all[3] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2};
    glDrawBuffers(3, all);
    glDisable(GL_CULL_FACE);
    glDisable(GL_BLEND);
    glClear(GL_DEPTH_BUFFER_BIT);

    // 배경 (깊이는 쓰지 않는다)
    glDisable(GL_DEPTH_TEST);
    glDepthMask(GL_FALSE);
    glUseProgram(back_program_);
    glUniform3f(glGetUniformLocation(back_program_, "u_background"), lighting.background[0], lighting.background[1],
                lighting.background[2]);
    glUniform1f(glGetUniformLocation(back_program_, "u_height"), static_cast<float>(height));
    glBindVertexArray(empty_vao_);
    glDrawArrays(GL_TRIANGLES, 0, 3);

    // 장면 공통 값
    const Pose optical_from_world = camera.world_from_optical.inverse();
    const auto unit = [](Vec3 v) {
      const double n = std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
      return n > 0 ? Vec3{v.x / n, v.y / n, v.z / n} : v;
    };
    const Vec3 kd = optical_from_world.rotate(lighting.key_direction);
    const Vec3 fd = optical_from_world.rotate(lighting.fill_direction);
    const Vec3 key = unit({-kd.x, -kd.y, -kd.z});
    const Vec3 fill = unit({-fd.x, -fd.y, -fd.z});
    const Vec3 up = optical_from_world.rotate({0, 0, 1});
    glUseProgram(program_);
    const auto loc = [&](const char* n) { return glGetUniformLocation(program_, n); };
    glUniform3f(loc("u_key"), float(key.x), float(key.y), float(key.z));
    glUniform3f(loc("u_fill"), float(fill.x), float(fill.y), float(fill.z));
    glUniform3f(loc("u_up"), float(up.x), float(up.y), float(up.z));
    glUniform1f(loc("u_key_k"), lighting.key);
    glUniform1f(loc("u_fill_k"), lighting.fill);
    glUniform3f(loc("u_sky"), lighting.sky[0], lighting.sky[1], lighting.sky[2]);
    glUniform3f(loc("u_ground"), lighting.ground[0], lighting.ground[1], lighting.ground[2]);
    glUniform1i(loc("u_tex"), 0);
    // 핀홀 (fx, fy, cx, cy) → 클립. 화면 행 0 (광학 +y 아래 쪽 위) 이 NDC -1 (framebuffer 아래) — 읽을 때 뒤집지 않는다
    const float n = static_cast<float>(camera.near), f = static_cast<float>(camera.far);
    const float proj[16] = {float(2.0 * camera.fx / width), 0, 0, 0,
                            0, float(2.0 * camera.fy / height), 0, 0,
                            float(2.0 * camera.cx / width - 1.0), float(2.0 * camera.cy / height - 1.0), (f + n) / (f - n), 1,
                            0, 0, -2.0F * f * n / (f - n), 0};
    glUniformMatrix4fv(loc("u_proj"), 1, GL_FALSE, proj);

    const double tan_x = (width / 2.0) / camera.fx, tan_y = (height / 2.0) / camera.fy;
    struct Draw {
      const Instance* instance;
      Pose optical_from_mesh;
      double far_z;
    };
    std::vector<Draw> opaque, transparent;
    for (const auto& instance : instances) {
      const Mesh* mesh = instance.mesh.get();
      if (mesh == nullptr || mesh->positions.empty() || instance.material.blend == Blend::Multiply) continue;
      const Pose optical_from_mesh = optical_from_world * instance.pose;
      const Vec3 c = optical_from_mesh.apply(mesh->center);
      const double r = mesh->radius;
      if (c.z + r < camera.near || c.z - r > camera.far || std::abs(c.x) - r > std::max(c.z, 0.0) * tan_x + r ||
          std::abs(c.y) - r > std::max(c.z, 0.0) * tan_y + r) {
        continue;
      }
      const bool see_through = instance.material.see_through && instance.material.blend == Blend::Alpha;
      (see_through ? transparent : opaque).push_back({&instance, optical_from_mesh, c.z + r});
    }
    // shortcut: 투명은 물체 단위로 먼 것부터 (CPU 는 삼각형 단위) — 한 병 안 앞뒤 면 순서가 조금 다를 수 있다
    std::sort(transparent.begin(), transparent.end(), [](const Draw& a, const Draw& b) { return a.far_z > b.far_z; });

    glBindVertexArray(vao_);
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glUniform1i(loc("u_pass"), 0);
    for (const auto& d : opaque) draw(d.instance, d.optical_from_mesh, loc);
    // 투명: 먼 것부터 물체마다 ① 색 섞기 (깊이 안 씀) ② 거의 불투명한 곳 (라벨 · 글씨, CPU kDepthOpaque 0.6) 만 깊이 · 번호.
    //   ② 를 물체마다 바로 해야 뒤에 그릴 안쪽 물 등이 라벨을 덮지 않는다 (CPU 는 삼각형마다 바로 쓴다)
    const GLenum color_only[3] = {GL_COLOR_ATTACHMENT0, GL_NONE, GL_NONE};
    const GLenum depth_only[3] = {GL_NONE, GL_COLOR_ATTACHMENT1, GL_COLOR_ATTACHMENT2};
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    for (const auto& d : transparent) {
      glDrawBuffers(3, color_only);
      glDepthMask(GL_FALSE);
      glEnable(GL_BLEND);
      glUniform1i(loc("u_pass"), 1);
      draw(d.instance, d.optical_from_mesh, loc);
      glDisable(GL_BLEND);
      glDrawBuffers(3, depth_only);
      glDepthMask(GL_TRUE);
      glUniform1i(loc("u_pass"), 2);
      draw(d.instance, d.optical_from_mesh, loc);
    }

    // 읽기 → CPU 와 같은 마무리
    const std::size_t pixels = static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    color_.resize(pixels * 3);
    zbuf_.resize(pixels);
    ids_.resize(options.ids ? pixels : 0);
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadBuffer(GL_COLOR_ATTACHMENT0);
    glReadPixels(0, 0, width, height, GL_RGB, GL_FLOAT, color_.data());
    glReadBuffer(GL_COLOR_ATTACHMENT1);
    glReadPixels(0, 0, width, height, GL_RED, GL_FLOAT, zbuf_.data());
    if (options.ids) {
      glReadBuffer(GL_COLOR_ATTACHMENT2);
      glReadPixels(0, 0, width, height, GL_RED_INTEGER, GL_INT, ids_.data());
    }
    if (glGetError() != GL_NO_ERROR) return false;
    for (auto& z : zbuf_) {
      if (z >= 1.0e29F) z = std::numeric_limits<float>::infinity();
    }
    resolve_supersampled(base_camera, ss, color_, zbuf_, options.ids ? &ids_ : nullptr, options, frame);
    evict();
    return true;
  }

 private:
  struct GpuMesh {
    GLuint vbo = 0;
    GLsizei vertices = 0;
    std::shared_ptr<const Mesh> keep;  // 주소 재사용 막기 (해제된 메시 주소를 새 메시가 쓰면 옛 버퍼가 나온다)
    unsigned long long used = 0;
  };
  struct GpuTexture {
    GLuint id = 0;
    std::shared_ptr<const Texture> keep;
    unsigned long long used = 0;
  };

  template <class Loc>
  void draw(const Instance* instance, const Pose& m, const Loc& loc) {
    const GpuMesh& mesh = mesh_buffer(instance->mesh);
    if (mesh.vertices == 0) return;
    const float model[16] = {float(m.r[0][0]), float(m.r[1][0]), float(m.r[2][0]), 0,
                             float(m.r[0][1]), float(m.r[1][1]), float(m.r[2][1]), 0,
                             float(m.r[0][2]), float(m.r[1][2]), float(m.r[2][2]), 0,
                             float(m.t.x), float(m.t.y), float(m.t.z), 1};
    const float normal[9] = {float(m.r[0][0]), float(m.r[1][0]), float(m.r[2][0]),
                             float(m.r[0][1]), float(m.r[1][1]), float(m.r[2][1]),
                             float(m.r[0][2]), float(m.r[1][2]), float(m.r[2][2])};
    glUniformMatrix4fv(loc("u_model"), 1, GL_FALSE, model);
    glUniformMatrix3fv(loc("u_normal"), 1, GL_FALSE, normal);
    const Material& mat = instance->material;
    glUniform3f(loc("u_color"), mat.color[0], mat.color[1], mat.color[2]);
    glUniform1f(loc("u_opacity"), mat.opacity);
    glUniform2f(loc("u_uv_scale"), mat.uv_scale[0], mat.uv_scale[1]);
    glUniform2f(loc("u_uv_offset"), mat.uv_offset[0], mat.uv_offset[1]);
    glUniform1f(loc("u_spec"), mat.specular);
    glUniform1f(loc("u_shin"), mat.shininess);
    glUniform1f(loc("u_emissive"), mat.emissive);
    glUniform1i(loc("u_id"), instance->id);
    const bool textured = mat.texture && mat.texture->width > 0;
    glUniform1i(loc("u_has_tex"), textured ? 1 : 0);
    if (textured) {
      glActiveTexture(GL_TEXTURE0);
      glBindTexture(GL_TEXTURE_2D, texture(mat.texture));
    }
    glBindBuffer(GL_ARRAY_BUFFER, mesh.vbo);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(0));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(3 * sizeof(float)));
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, 8 * sizeof(float), reinterpret_cast<void*>(6 * sizeof(float)));
    glDrawArrays(GL_TRIANGLES, 0, mesh.vertices);
  }

  const GpuMesh& mesh_buffer(const std::shared_ptr<const Mesh>& mesh) {
    auto& slot = meshes_[mesh.get()];
    slot.used = frame_no_;
    if (slot.vbo != 0) return slot;
    std::vector<float> data;
    data.reserve(mesh->positions.size() * 24);
    const bool has_normals = mesh->normals.size() == mesh->positions.size();
    const bool has_uvs = mesh->uvs.size() == mesh->positions.size();
    for (std::size_t t = 0; t < mesh->positions.size(); ++t) {
      const auto& p = mesh->positions[t];
      F3 face{};
      if (!has_normals) {  // 면 법선 (CPU 와 같게)
        const float ax = p[1].x - p[0].x, ay = p[1].y - p[0].y, az = p[1].z - p[0].z;
        const float bx = p[2].x - p[0].x, by = p[2].y - p[0].y, bz = p[2].z - p[0].z;
        face = {ay * bz - az * by, az * bx - ax * bz, ax * by - ay * bx};
        const float len = std::sqrt(face.x * face.x + face.y * face.y + face.z * face.z);
        if (len > 0) face = {face.x / len, face.y / len, face.z / len};
      }
      for (std::size_t k = 0; k < 3; ++k) {
        const F3 nn = has_normals ? mesh->normals[t][k] : face;
        const UV uv = has_uvs ? mesh->uvs[t][k] : UV{};
        data.insert(data.end(), {p[k].x, p[k].y, p[k].z, nn.x, nn.y, nn.z, uv.u, uv.v});
      }
    }
    glGenBuffers(1, &slot.vbo);
    glBindBuffer(GL_ARRAY_BUFFER, slot.vbo);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(data.size() * sizeof(float)), data.data(), GL_STATIC_DRAW);
    slot.vertices = static_cast<GLsizei>(mesh->positions.size() * 3);
    slot.keep = mesh;
    return slot;
  }

  GLuint texture(const std::shared_ptr<const Texture>& tex) {
    auto& slot = textures_[tex.get()];
    slot.used = frame_no_;
    if (slot.id != 0) return slot.id;
    glGenTextures(1, &slot.id);
    glBindTexture(GL_TEXTURE_2D, slot.id);
    glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
    // v=0 이 이미지 위쪽 = 첫 행 → GL t=0 (그대로 올리면 같다)
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, tex->width, tex->height, 0, GL_RGBA, GL_UNSIGNED_BYTE, tex->rgba.data());
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);  // CPU 처럼 밉맵 없이 쌍선형
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_REPEAT);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_REPEAT);
    slot.keep = tex;
    return slot.id;
  }

  // 300 장 넘게 안 쓴 메시 · 텍스처는 GPU 에서 내린다 (장면을 새로 만들면 물품 메시가 바뀐다)
  void evict() {
    if (frame_no_ % 300 != 0) return;
    for (auto it = meshes_.begin(); it != meshes_.end();) {
      if (frame_no_ - it->second.used > 300) {
        glDeleteBuffers(1, &it->second.vbo);
        it = meshes_.erase(it);
      } else {
        ++it;
      }
    }
    for (auto it = textures_.begin(); it != textures_.end();) {
      if (frame_no_ - it->second.used > 300) {
        glDeleteTextures(1, &it->second.id);
        it = textures_.erase(it);
      } else {
        ++it;
      }
    }
  }

  bool ensure_target(int width, int height) {
    if (fbo_ != 0 && width == width_ && height == height_) return true;
    if (fbo_ != 0) {
      glDeleteFramebuffers(1, &fbo_);
      glDeleteTextures(3, targets_);
      glDeleteRenderbuffers(1, &depth_);
    }
    width_ = width;
    height_ = height;
    glGenFramebuffers(1, &fbo_);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glGenTextures(3, targets_);
    const GLint internal[3] = {GL_RGBA32F, GL_R32F, GL_R32I};
    const GLenum format[3] = {GL_RGBA, GL_RED, GL_RED_INTEGER};
    const GLenum type[3] = {GL_FLOAT, GL_FLOAT, GL_INT};
    for (int i = 0; i < 3; ++i) {
      glBindTexture(GL_TEXTURE_2D, targets_[i]);
      glTexImage2D(GL_TEXTURE_2D, 0, internal[i], width, height, 0, format[i], type[i], nullptr);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
      glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0 + static_cast<GLenum>(i), GL_TEXTURE_2D, targets_[i], 0);
    }
    glGenRenderbuffers(1, &depth_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT32F, width, height);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, depth_);
    return glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
  }

  static GLuint link(const char* vs, const char* fs) {
    const auto compile = [](GLenum kind, const char* source) -> GLuint {
      const GLuint s = glCreateShader(kind);
      glShaderSource(s, 1, &source, nullptr);
      glCompileShader(s);
      GLint ok = 0;
      glGetShaderiv(s, GL_COMPILE_STATUS, &ok);
      if (!ok) {
        char log[2048];
        glGetShaderInfoLog(s, sizeof(log), nullptr, log);
        std::fprintf(stderr, "[camera gpu] 셰이더 컴파일 실패: %s\n", log);
        return 0;
      }
      return s;
    };
    const GLuint v = compile(GL_VERTEX_SHADER, vs), f = compile(GL_FRAGMENT_SHADER, fs);
    if (v == 0 || f == 0) return 0;
    const GLuint p = glCreateProgram();
    glAttachShader(p, v);
    glAttachShader(p, f);
    glLinkProgram(p);
    GLint ok = 0;
    glGetProgramiv(p, GL_LINK_STATUS, &ok);
    return ok ? p : 0;
  }

#if defined(SRF_RECYCLING_WS_GPU_EGL)
  // ① NVIDIA (CUDA GPU) → ② 다른 하드웨어 EGL 장치 → (장치 목록이 없으면) 기본 디스플레이
  bool create_context(std::string& name) {
    std::vector<std::pair<EGLDisplay, bool>> candidates;  // (디스플레이, NVIDIA CUDA 장치?)
    auto query_devices = reinterpret_cast<PFNEGLQUERYDEVICESEXTPROC>(eglGetProcAddress("eglQueryDevicesEXT"));
    auto platform_display = reinterpret_cast<PFNEGLGETPLATFORMDISPLAYEXTPROC>(eglGetProcAddress("eglGetPlatformDisplayEXT"));
    auto device_string = reinterpret_cast<PFNEGLQUERYDEVICESTRINGEXTPROC>(eglGetProcAddress("eglQueryDeviceStringEXT"));
    if (query_devices != nullptr && platform_display != nullptr) {
      EGLDeviceEXT devices[16];
      EGLint count = 0;
      if (query_devices(16, devices, &count)) {
        std::vector<std::pair<int, EGLDisplay>> ranked;
        for (EGLint i = 0; i < count; ++i) {
          const char* ext = device_string ? device_string(devices[i], EGL_EXTENSIONS) : nullptr;
          if (ext != nullptr && std::strstr(ext, "EGL_MESA_device_software") != nullptr) continue;  // 소프트웨어 (llvmpipe) 는 빼고 CPU 렌더로
          const EGLDisplay d = platform_display(EGL_PLATFORM_DEVICE_EXT, devices[i], nullptr);
          if (d == EGL_NO_DISPLAY) continue;
          const bool nvidia = ext != nullptr && std::strstr(ext, "EGL_NV_device_cuda") != nullptr;
          ranked.push_back({nvidia ? 0 : 1, d});
        }
        std::stable_sort(ranked.begin(), ranked.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
        for (const auto& r : ranked) candidates.push_back({r.second, r.first == 0});
      }
    }
    candidates.push_back({eglGetDisplay(EGL_DEFAULT_DISPLAY), false});
    for (const auto& [d, cuda] : candidates) {
      if (d == EGL_NO_DISPLAY || !eglInitialize(d, nullptr, nullptr) || !eglBindAPI(EGL_OPENGL_API)) continue;
      const EGLint config_attrs[] = {EGL_SURFACE_TYPE, EGL_PBUFFER_BIT, EGL_RENDERABLE_TYPE, EGL_OPENGL_BIT, EGL_NONE};
      EGLConfig config;
      EGLint n = 0;
      if (!eglChooseConfig(d, config_attrs, &config, 1, &n) || n < 1) continue;
      const EGLint context_attrs[] = {EGL_CONTEXT_MAJOR_VERSION, 3, EGL_CONTEXT_MINOR_VERSION, 3,
                                      EGL_CONTEXT_OPENGL_PROFILE_MASK, EGL_CONTEXT_OPENGL_CORE_PROFILE_BIT, EGL_NONE};
      const EGLContext c = eglCreateContext(d, config, EGL_NO_CONTEXT, context_attrs);
      if (c == EGL_NO_CONTEXT) continue;
      const EGLint pb_attrs[] = {EGL_WIDTH, 16, EGL_HEIGHT, 16, EGL_NONE};
      const EGLSurface s = eglCreatePbufferSurface(d, config, pb_attrs);
      if (!eglMakeCurrent(d, s, s, c)) continue;
      const char* renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
      if (renderer != nullptr && (std::strstr(renderer, "llvmpipe") || std::strstr(renderer, "softpipe"))) {
        eglMakeCurrent(d, EGL_NO_SURFACE, EGL_NO_SURFACE, EGL_NO_CONTEXT);
        continue;
      }
      name = std::string(cuda ? "cuda: " : "gpu: ") + (renderer ? renderer : "EGL");
      return true;
    }
    return false;
  }
#elif defined(SRF_RECYCLING_WS_GPU_CGL)
  // ③ macOS (Apple M1 등): 화면 없는 CGL 문맥 (OpenGL 4.1 core). shortcut: 맥 실기에서 아직 안 돌려 봤다
  bool create_context(std::string& name) {
    const CGLPixelFormatAttribute attrs[] = {kCGLPFAOpenGLProfile, static_cast<CGLPixelFormatAttribute>(kCGLOGLPVersion_3_2_Core),
                                             kCGLPFAAccelerated, kCGLPFAAllowOfflineRenderers, static_cast<CGLPixelFormatAttribute>(0)};
    CGLPixelFormatObj pixel = nullptr;
    GLint count = 0;
    if (CGLChoosePixelFormat(attrs, &pixel, &count) != kCGLNoError || pixel == nullptr) return false;
    CGLContextObj context = nullptr;
    const bool ok = CGLCreateContext(pixel, nullptr, &context) == kCGLNoError && CGLSetCurrentContext(context) == kCGLNoError;
    CGLDestroyPixelFormat(pixel);
    if (!ok) return false;
    const char* renderer = reinterpret_cast<const char*>(glGetString(GL_RENDERER));
    name = std::string("mps: ") + (renderer ? renderer : "Apple GPU");  // Apple Silicon 의 OpenGL 은 Metal 위에서 돈다
    return true;
  }
#endif

  GLuint program_ = 0, back_program_ = 0, vao_ = 0, empty_vao_ = 0;
  GLuint fbo_ = 0, targets_[3] = {0, 0, 0}, depth_ = 0;
  int width_ = 0, height_ = 0;
  unsigned long long frame_no_ = 0;
  std::unordered_map<const Mesh*, GpuMesh> meshes_;
  std::unordered_map<const Texture*, GpuTexture> textures_;
  std::vector<float> color_, zbuf_;
  std::vector<std::int32_t> ids_;
};

struct ThreadGpu {
  std::unique_ptr<GpuRenderer> renderer;
  bool tried = false;
  std::string name;
};

#endif  // SRF_GPU

}  // namespace

std::string render_camera(const Camera& camera, const std::vector<Instance>& instances, const Lighting& lighting, Frame& frame,
                          const RenderOptions& options) {
  const std::string m = mode();
#if defined(SRF_GPU)
  if (m != "cpu") {
    thread_local ThreadGpu gpu;
    if (!gpu.tried) {
      gpu.tried = true;
      auto r = std::make_unique<GpuRenderer>();
      if (r->init(gpu.name)) {
        gpu.renderer = std::move(r);
        std::fprintf(stderr, "[camera] 카메라 렌더: %s\n", gpu.name.c_str());
      } else {
        std::fprintf(stderr, "[camera] GPU 를 못 써 CPU 렌더로 그린다%s\n", m == "gpu" ? " (SRF_RECYCLING_WS_CAMERA_RENDER=gpu 인데!)" : "");
      }
    }
    if (gpu.renderer) {
      if (gpu.renderer->render(camera, instances, lighting, frame, options)) return gpu.name;
      std::fprintf(stderr, "[camera] GPU 렌더 실패 → 이후 CPU 로 그린다\n");
      gpu.renderer.reset();
    }
  }
#else
  if (m == "gpu") {
    static bool warned = false;
    if (!warned) std::fprintf(stderr, "[camera] 이 빌드에는 GPU 렌더가 없다 (EGL · CGL 없음) → CPU\n");
    warned = true;
  }
#endif
  render(camera, instances, lighting, frame, options);
  return "cpu";
}

}  // namespace srf_recycling_ws::sim::render
