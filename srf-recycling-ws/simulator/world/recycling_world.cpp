#include "world/recycling_world.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <sstream>

#include "render/textures.hpp"
#include "world/agents.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.81;
constexpr double kDropHeight = 0.03;  // 수거함 밖에서 이보다 높이서 떨어지면 낙하

using render::Pose;

Pose up(double z) { return Pose::translation(0, 0, z); }

std::string fixed(double value, int digits) {
  char text[32];
  std::snprintf(text, sizeof(text), "%.*f", digits, value);
  return text;
}

// ---- 찌그러짐 (MuJoCo 연성 껍질) ----
// 물품 몸 (free) 에 속심 (원래 모양 볼록 껍질 — 바닥 · 상자 · 다른 물품과 닿는다) 과 노드 8 개 (상자 모서리, 3 축 slide 스프링) 가 있고,
//   노드가 trilinear 로 움직이는 속 찬 껍질 (flex dim 3) 이 로봇 (손가락 · 몸통) 과 닿는다 → 쥐거나 박으면 눌린다.
//   얼마나 눌리나는 노드 관절 범위 (core: 최대로 눌린 굵기 비) 까지. 노드는 x · y 로만 움직인다 (물품당 16 자유도 —
//   시제품에서 물품 20 개면 강체만일 때보다 물리 한 스텝이 2~3 배. 이 노트북에서 시뮬레이터 10 배속은 그대로 나온다).
//   충돌 비트: 바깥 속심 ct 8 · ca 9 (환경 · 물품), 안 속심 ct 16 · ca 2 (로봇), 껍질 ct 4 · ca 2 (로봇)
//   (환경 ct 1 · ca 3, 로봇 ct 2 · ca 1 은 그대로)
//   시제품 (MuJoCo 3.3.0, 손가락 10 N): PET K 300 → 17 mm 눌리고 들어도 안 빠진다. 노드 관성 K·1e-5 아래면 2 ms 스텝에서 튄다.
//   SRF_RECYCLING_WS_SOFT_ITEMS=0 이면 예전처럼 단단한 몸만.
struct SoftSpec {
  double k = 0.0;      // 노드 스프링 (N/m, 축마다)
  double core = 1.0;   // 속심 굵기 비 (= 최대로 눌린 굵기)
  double yield = 0.0;  // 이보다 더 눌리면 남는다 (m)
};

// 강성은 손가락 10 N 기준 어림 (자료 못 찾음): 빈 220 ml PET 는 손으로 쉽게 눌리고 (≈ 2 cm), 빈 캔은 쥐어서는 거의 안 들어가며
//   (≈ 1 mm) 세게 박거나 짓눌러야 남는다, 종이팩은 그 사이. 찬 병 · 캔은 닫힌 액체가 버텨 훨씬 단단하다.
//   (첫 시드 시험: 캔 K 3000 · 항복 0.8 mm 이면 쥘 때마다 6 mm 씩 남아 너무 물렀다)
SoftSpec soft_spec(const RecyclableItem& item) {
  static const bool enabled = [] {
    const char* e = std::getenv("SRF_RECYCLING_WS_SOFT_ITEMS");
    return e == nullptr || std::string(e) != "0";
  }();
  if (!enabled) return {};
  switch (item.category) {
    case Category::Pet: return {300.0 + 3000.0 * item.fill, 0.6, 0.008};
    case Category::Can: return {6000.0 + 5000.0 * item.fill, 0.85, 0.0015};
    case Category::Paper: return {800.0, 0.7, 0.002};
    default: return {};
  }
}

// 몸 기준 (원점 = 물품 가운데) 부품 꼭짓점
template <class F>
void for_body_vertices(const RecyclableItem& item, F&& f) {
  for (const auto& part : item.parts) {
    for (const auto& triangle : part.mesh->positions) {
      for (const auto& v : triangle) {
        auto w = part.offset.apply({v.x, v.y, v.z});
        w.z -= item.length / 2;
        f(w);
      }
    }
  }
}

// 껍질: 높이 4 고리 (고리마다 축 위 중심점 + 둘레), 쐐기마다 사면체 3 개. 둘레는 그 높이 띠의 부품 꼭짓점을 감싼다
//   (원기둥은 8 방향 지지 거리, 종이팩은 띠의 상자 모서리 · 변 가운데 8 점)
struct Skin {
  std::vector<double> vert;
  std::vector<int> elem;
  std::array<double, 3> lo{1e9, 1e9, 1e9}, hi{-1e9, -1e9, -1e9};
};

Skin make_skin(const RecyclableItem& item) {
  std::vector<render::Vec3> all;
  double zmin = 1e9, zmax = -1e9;
  for_body_vertices(item, [&](const render::Vec3& v) {
    all.push_back(v);
    zmin = std::min(zmin, v.z);
    zmax = std::max(zmax, v.z);
  });
  constexpr int kRings = 4;
  const bool boxy = item.category == Category::Paper;
  const int n = 8;  // 둘레 8 점 (12 점보다 물리가 덜 느리다)
  const double band = (zmax - zmin) / (kRings - 1);
  Skin s;
  for (int r = 0; r < kRings; ++r) {
    const double z = zmin + band * r;
    double bx0 = 1e9, bx1 = -1e9, by0 = 1e9, by1 = -1e9;
    std::vector<double> support(static_cast<std::size_t>(n), 0.002);
    for (const auto& v : all) {
      if (std::abs(v.z - z) > band * 0.55) continue;
      bx0 = std::min(bx0, v.x), bx1 = std::max(bx1, v.x), by0 = std::min(by0, v.y), by1 = std::max(by1, v.y);
      for (int i = 0; i < n; ++i) {
        const double a = 2 * kPi * i / n;
        support[static_cast<std::size_t>(i)] = std::max(support[static_cast<std::size_t>(i)], v.x * std::cos(a) + v.y * std::sin(a));
      }
    }
    if (bx0 > bx1) bx0 = by0 = -0.002, bx1 = by1 = 0.002;
    s.vert.insert(s.vert.end(), {boxy ? (bx0 + bx1) / 2 : 0.0, boxy ? (by0 + by1) / 2 : 0.0, z});
    for (int i = 0; i < n; ++i) {
      double x, y;
      if (boxy) {  // 모서리 · 변 가운데 (반시계)
        static constexpr int kx[8] = {1, 1, 0, -1, -1, -1, 0, 1}, ky[8] = {0, 1, 1, 1, 0, -1, -1, -1};
        x = kx[i] > 0 ? bx1 : kx[i] < 0 ? bx0 : (bx0 + bx1) / 2;
        y = ky[i] > 0 ? by1 : ky[i] < 0 ? by0 : (by0 + by1) / 2;
      } else {
        const double a = 2 * kPi * i / n;
        x = support[static_cast<std::size_t>(i)] * std::cos(a);
        y = support[static_cast<std::size_t>(i)] * std::sin(a);
      }
      s.vert.insert(s.vert.end(), {x, y, z});
    }
  }
  const int stride = n + 1;
  for (int r = 0; r + 1 < kRings; ++r) {
    for (int i = 0; i < n; ++i) {
      const int c0 = r * stride, a0 = c0 + 1 + i, b0 = c0 + 1 + (i + 1) % n;
      const int c1 = c0 + stride, a1 = a0 + stride, b1 = b0 + stride;
      s.elem.insert(s.elem.end(), {c0, a0, b0, c1, a0, b0, c1, a1, b0, c1, a1, b1});
    }
  }
  for (std::size_t i = 0; i < s.vert.size(); ++i) {
    s.lo[i % 3] = std::min(s.lo[i % 3], s.vert[i]);
    s.hi[i % 3] = std::max(s.hi[i % 3], s.vert[i]);
  }
  return s;
}

const char* kAxis = "xyz";

// 노드 변위 (disp) 를 노드 상자 [lo, hi] 안 점 (몸 기준) 에 trilinear 로 — MuJoCo 가 껍질 꼭짓점을 움직이는 보간과 같다
render::Vec3 node_offset(const std::array<double, 24>& disp, const std::array<double, 3>& lo, const std::array<double, 3>& hi, const render::Vec3& p) {
  const double v[3] = {p.x, p.y, p.z};
  double t[3];
  for (std::size_t a = 0; a < 3; ++a) t[a] = hi[a] - lo[a] > 1e-9 ? std::clamp((v[a] - lo[a]) / (hi[a] - lo[a]), 0.0, 1.0) : 0.5;
  render::Vec3 d{0, 0, 0};
  for (int n = 0; n < 8; ++n) {
    const double w = ((n & 4) ? t[0] : 1 - t[0]) * ((n & 2) ? t[1] : 1 - t[1]) * ((n & 1) ? t[2] : 1 - t[2]);
    d.x += w * disp[static_cast<std::size_t>(n * 3)];
    d.y += w * disp[static_cast<std::size_t>(n * 3 + 1)];
    d.z += w * disp[static_cast<std::size_t>(n * 3 + 2)];
  }
  return d;
}

std::string node_name(const std::string& body, int n) {
  return body + "_n" + std::to_string(n >> 2) + std::to_string((n >> 1) & 1) + std::to_string(n & 1);
}



}  // namespace

const char* category_name(Category category) {
  switch (category) {
    case Category::Can: return "can";
    case Category::Pet: return "pet";
    case Category::Paper: return "paper";
    case Category::Unknown: return "unknown";
    case Category::Other: return "other";
  }
  return "unknown";
}

std::optional<Category> parse_category(const std::string& text) {
  for (const auto c : {Category::Can, Category::Pet, Category::Paper, Category::Unknown, Category::Other}) {
    if (text == category_name(c)) {
      return c;
    }
  }
  return std::nullopt;
}

const char* scene_name(Scene scene) {
  switch (scene) {
    case Scene::Normal: return "normal";
    case Scene::Multi: return "multi";
    case Scene::Ambiguous: return "ambiguous";
    case Scene::Absent: return "absent";
  }
  return "normal";
}

std::optional<Scene> parse_scene(const std::string& text) {
  for (const auto s : {Scene::Normal, Scene::Multi, Scene::Ambiguous, Scene::Absent}) {
    if (text == scene_name(s)) {
      return s;
    }
  }
  return std::nullopt;
}

// ---- 물품 ----

namespace {

// 3D 물리 자세 ↔ 렌더 자세
Pose pose_of(const srf::simulator::Pose3D& p) {
  mjtNum m[9];
  mju_quat2Mat(m, p.q.data());
  Pose out = Pose::translation(p.x, p.y, p.z);
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) out.r[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)] = m[3 * r + c];
  }
  return out;
}

srf::simulator::Pose3D pose3d_of(const Pose& p) {
  mjtNum m[9];
  for (int r = 0; r < 3; ++r) {
    for (int c = 0; c < 3; ++c) m[3 * r + c] = p.r[static_cast<std::size_t>(r)][static_cast<std::size_t>(c)];
  }
  srf::simulator::Pose3D out;
  out.x = p.t.x;
  out.y = p.t.y;
  out.z = p.t.z;
  mju_mat2Quat(out.q.data(), m);
  return out;
}

}  // namespace

srf::simulator::Pose3D RecyclableItem::rest_pose() const {
  const Pose base = Pose::translation(pose.x, pose.y, 0.0) * Pose::yaw(pose.theta);
  if (!lying) return pose3d_of(base * up(z + length / 2));
  const double thickness = lay_thin > 0.0 ? (std::abs(std::sin(lay_roll)) < 0.5 ? lay_thin : lay_wide) : diameter;
  return pose3d_of(base * up(z + thickness / 2) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, lay_roll));
}

void RecyclableItem::add_body(srf::simulator::Physics& physics) const {
  mjSpec* spec = physics.spec();
  mjsBody* b = mjs_addBody(physics.world_body(), nullptr);
  mjs_setString(b->name, body.c_str());
  mjs_setString(mjs_addFreeJoint(b)->name, (body + "_free").c_str());  // 이름이 있어야 다시 컴파일할 때 자세가 옮겨진다
  // 무게: 빈 통 + 든 액체 (물 1 g/cm³). 관성은 같은 무게의 원기둥. 빈 통 무게 (인터넷 자료, 2026-12-09):
  //   캔 11 g — 250 ml 슬림 캔 몸통 8.5~9.1 g (Can-It 규격서 · 캔 업체 규격표) + 뚜껑 약 2 g
  //   PET 17 g — 250 ml 병 프리폼 8~18 g (업체 표) 의 가운데 + 스포츠 뚜껑 몇 g (뚜껑 무게 자료는 못 찾아 어림)
  //   종이팩 8.5 g — Tetra Brik Aseptic 200 Slim (빨대 구멍) 8 g (Tetra Pak CO₂ 계산기) + 빨대
  const double shell = category == Category::Can ? 0.011 : category == Category::Pet ? 0.017 : 0.0085;
  const double liquid = fill * kPi * fill_radius * fill_radius * fill_length * 1000.0;
  const double total = shell + liquid;
  const SoftSpec soft_k = soft_spec(*this);
  const double node_mass = soft_k.k > 0 ? std::min(0.0005, total * 0.02) : 0.0;  // 노드 8 개 몫 (껍질이 움직일 관성)
  const Skin skin = soft_k.k > 0 ? make_skin(*this) : Skin{};
  // 충돌 형상: 부품 메시마다 볼록 껍질 (캔 몸통·페트 5각 몸통·어깨·목·뚜껑·종이팩 상자·찌그러진 모양 그대로).
  //   무게는 부품 부피(경계 상자) 비율로 나눈다 — 관성·무게 중심은 MuJoCo 가 형상에서 계산한다
  std::vector<double> volumes(parts.size(), 0.0);
  double volume_sum = 0.0;
  for (std::size_t k = 0; k < parts.size(); ++k) {
    double lo[3] = {1e9, 1e9, 1e9}, hi[3] = {-1e9, -1e9, -1e9};
    for (const auto& triangle : parts[k].mesh->positions) {
      for (const auto& v : triangle) {
        const float xyz[3] = {v.x, v.y, v.z};
        for (int a = 0; a < 3; ++a) {
          lo[a] = std::min(lo[a], static_cast<double>(xyz[a]));
          hi[a] = std::max(hi[a], static_cast<double>(xyz[a]));
        }
      }
    }
    volumes[k] = std::max(1e-9, (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2]));
    volume_sum += volumes[k];
  }
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const auto& part = parts[k];
    std::vector<float> vertices;
    vertices.reserve(part.mesh->positions.size() * 9);
    for (const auto& triangle : part.mesh->positions) {
      for (const auto& v : triangle) {
        auto w = part.offset.apply({v.x, v.y, v.z});
        w.z -= length / 2;  // 몸 원점 = 가운데
        if (soft_k.k > 0) {  // 찌그러진 채 놓인 물품: 충돌 형상도 그 모양 (안 그러면 눌린 쪽이 바닥에서 뜬다)
          const auto d = node_offset(dent, skin.lo, skin.hi, w);
          w = {w.x + d.x, w.y + d.y, w.z + d.z};
        }
        vertices.push_back(static_cast<float>(w.x));
        vertices.push_back(static_cast<float>(w.y));
        vertices.push_back(static_cast<float>(w.z));
      }
    }
    if (vertices.size() < 12) continue;
    const std::string mesh_name = body + "_part" + std::to_string(k);
    mjsMesh* mesh = mjs_addMesh(spec, nullptr);
    mjs_setString(mesh->name, mesh_name.c_str());
    mjs_setFloat(mesh->uservert, vertices.data(), static_cast<int>(vertices.size()));
    mjsGeom* g = mjs_addGeom(b, nullptr);
    g->type = mjGEOM_MESH;
    mjs_setString(g->meshname, mesh_name.c_str());
    // 연성: 속심 (ct 8 · ca 9) 은 환경 · 다른 물품과만, 로봇과는 껍질이 닿는다
    g->contype = soft_k.k > 0 ? 8 : srf::simulator::kEnvironmentContype;
    g->conaffinity = soft_k.k > 0 ? 1 | 8 : srf::simulator::kEnvironmentConaffinity;
    g->group = srf::simulator::kEnvironmentGroup;
    // 미끄럼 마찰 0.4: 카펫 위 물건 정지 마찰 0.36~0.45 (사무실 가구 · 바퀴 없음, NZSEE 측정) — MuJoCo 는 두 geom 중 큰 값을 쓴다 (fricmix 기본 max)
    g->friction[0] = 0.4;
    g->solref[0] = 0.005;  // 단단한 통 (기본 0.02 는 물러서 손가락이 조이면 파고들었다가 튕겨 낸다)
    g->mass = (total - 8 * node_mass) * volumes[k] / volume_sum;
    if (soft_k.k > 0) {
      // 안 속심: 최대로 찌그러진 굵기, 로봇하고만 닿는다 (ct 16 · ca 2) — 껍질이 다 눌린 뒤 손가락 · 팔이 물품을 뚫고 들어가지 않게.
      //   바깥 속심을 이 굵기로 하면 누운 물품이 바닥에 그만큼 파묻힌다
      std::vector<float> inner = vertices;
      for (std::size_t i = 0; i + 2 < inner.size(); i += 3) {
        inner[i] *= static_cast<float>(soft_k.core);
        inner[i + 1] *= static_cast<float>(soft_k.core);
      }
      const std::string inner_name = body + "_inner" + std::to_string(k);
      mjsMesh* inner_mesh = mjs_addMesh(spec, nullptr);
      mjs_setString(inner_mesh->name, inner_name.c_str());
      mjs_setFloat(inner_mesh->uservert, inner.data(), static_cast<int>(inner.size()));
      mjsGeom* ig = mjs_addGeom(b, nullptr);
      ig->type = mjGEOM_MESH;
      mjs_setString(ig->meshname, inner_name.c_str());
      ig->contype = 16;
      ig->conaffinity = 2;
      ig->group = srf::simulator::kEnvironmentGroup;
      ig->friction[0] = 0.4;
      ig->solref[0] = 0.005;
      ig->mass = 0.0;
      ig->density = 0.0;
    }
  }
  if (soft_k.k > 0) {
    node_lo_ = skin.lo;
    node_hi_ = skin.hi;
    const double reach = std::max({-skin.lo[0], skin.hi[0], -skin.lo[1], skin.hi[1]});
    const double range = (1 - soft_k.core) * reach + 0.002;  // 속심에 닿을 만큼 + 여유
    const double armature = soft_k.k * 1e-5;                 // 2 ms 스텝에서 안 튀게 (시제품)
    mjsFlex* flex = mjs_addFlex(spec);
    mjs_setString(flex->name, (body + "_skin").c_str());
    for (int n = 0; n < 8; ++n) {
      mjsBody* node = mjs_addBody(b, nullptr);
      const std::string name = node_name(body, n);
      mjs_setString(node->name, name.c_str());
      node->pos[0] = (n & 4) ? skin.hi[0] : skin.lo[0];
      node->pos[1] = (n & 2) ? skin.hi[1] : skin.lo[1];
      node->pos[2] = (n & 1) ? skin.hi[2] : skin.lo[2];
      node->mass = node_mass;
      node->inertia[0] = node->inertia[1] = node->inertia[2] = 1e-8;
      node->explicitinertial = true;
      for (int a = 0; a < 2; ++a) {  // 굵기 방향 (x · y) 만 — 축 (z) 으로 눌리는 일은 드물고, 자유도마다 물리가 느려진다
        mjsJoint* j = mjs_addJoint(node, nullptr);
        mjs_setString(j->name, (name + kAxis[a]).c_str());  // 이름: 다시 컴파일할 때 변위가 옮겨진다
        j->type = mjJNT_SLIDE;
        j->axis[0] = j->axis[1] = j->axis[2] = 0;
        j->axis[a] = 1;
        j->stiffness = soft_k.k;
        j->damping = std::sqrt(soft_k.k * armature);
        j->armature = armature;
        j->springref = dent[static_cast<std::size_t>(n * 3 + a)];
        j->limited = mjLIMITED_TRUE;
        j->range[0] = -range;
        j->range[1] = range;
      }
      mjs_appendString(flex->nodebody, name.c_str());
    }
    flex->dim = 3;
    flex->radius = 0.001;
    flex->contype = 4;  // 로봇 (ct 2) 하고만 닿는다 — 바닥 · 물품끼리는 속심이 (바닥 접촉까지 껍질이 하면 물리가 3 배 넘게 느려졌다)
    flex->conaffinity = 2;
    flex->selfcollide = mjFLEXSELF_NONE;
    flex->internal = 0;
    flex->friction[0] = 0.4;
    flex->solref[0] = 0.005;
    flex->group = srf::simulator::kEnvironmentGroup;
    mjs_setDouble(flex->vert, skin.vert.data(), static_cast<int>(skin.vert.size()));
    mjs_setInt(flex->elem, skin.elem.data(), static_cast<int>(skin.elem.size()));
    for (std::size_t i = 0; i < skin.vert.size() / 3; ++i) mjs_appendString(flex->vertbody, body.c_str());
  }
  physics.changed();
}

void RecyclableItem::sync(const srf::simulator::Physics& physics) {
  const int id = physics.body(body);
  if (id < 0) return;
  const auto p = physics.body_pose(id);
  orientation = p.q;
  center_z = p.z;
  pose.x = p.x;
  pose.y = p.y;
  mjtNum m[9];
  mju_quat2Mat(m, p.q.data());
  const double ax = m[2], ay = m[5], az = m[8];  // 물품 축 (아래면 → 윗면) 의 월드 방향
  lying = std::abs(az) < 0.7;
  pose.theta = lying ? std::atan2(ay, ax) : std::atan2(m[3], m[0]);
  // 찌그러짐: 노드 변위를 읽고, 항복을 넘게 눌린 만큼은 스프링 기준점으로 남긴다 (MuJoCo 에 소성은 없어 qpos_spring 을 옮긴다)
  if (const SoftSpec s = soft_spec(*this); s.k > 0 && physics.model() != nullptr) {
    // const_cast: 스프링 기준점은 모델 값이다. 다시 컴파일하면 spec (처음 dent) 으로 돌아가니 모델이 바뀌면 dent 를 다시 쓴다
    auto* model = const_cast<mjModel*>(physics.model());
    if (node_model_ != model) {
      node_model_ = model;
      for (int n = 0; n < 8; ++n) {
        for (int a = 0; a < 3; ++a) {
          const int j = physics.joint(node_name(body, n) + kAxis[a]);
          const std::size_t i = static_cast<std::size_t>(n * 3 + a);
          node_qpos_[i] = j >= 0 ? model->jnt_qposadr[j] : -1;
          if (j >= 0) {
            model->qpos_spring[node_qpos_[i]] = dent[i];
            // 노드도 그 자리에서 시작 (0 에서 시작하면 처음 찌그러진 물품이 펴지면서 항복 규칙이 dent 를 지운다)
            const_cast<mjData*>(physics.data())->qpos[node_qpos_[i]] = dent[i];
          }
        }
      }
    }
    for (std::size_t i = 0; i < 24; ++i) {
      if (node_qpos_[i] < 0) continue;
      const double q = physics.data()->qpos[node_qpos_[i]];
      squash[i] = q;
      if (std::abs(q - dent[i]) > s.yield) {
        dent[i] = q - std::copysign(s.yield, q - dent[i]);
        model->qpos_spring[node_qpos_[i]] = dent[i];
      }
    }
  }
  // 아래 끝 높이: 축 방향 반길이 + 굵기 방향 반지름의 수직 성분
  z = std::max(0.0, center_z - std::abs(az) * length / 2 - std::sqrt(std::max(0.0, 1 - az * az)) * diameter / 2);
  synced = true;
}

render::Pose RecyclableItem::world_pose() const {
  if (synced) return pose_of({pose.x, pose.y, center_z, orientation}) * up(-length / 2);
  const Pose base = Pose::translation(pose.x, pose.y, z) * Pose::yaw(pose.theta);
  if (!lying) {
    return base;
  }
  // 옆으로 눕힘: 물품 +z 축이 월드 x로, 바닥에 닿도록 반지름만큼 올리고 길이 중심을 원점에.
  const double thickness = lay_thin > 0.0 ? (std::abs(std::sin(lay_roll)) < 0.5 ? lay_thin : lay_wide) : diameter;
  return base * up(thickness / 2) * Pose::axis_angle({0, 1, 0}, kPi / 2) * Pose::axis_angle({0, 0, 1}, lay_roll) * up(-length / 2);
}

bool RecyclableItem::soft() const { return soft_spec(*this).k > 0; }

void RecyclableItem::add_render(std::vector<render::Instance>& out, double time) const {
  (void)time;
  const Pose pose_world = world_pose();
  // 찌그러짐: 부품 메시를 노드 변위로 trilinear 로 휜다 (물리 껍질과 같은 보간). 0.2 mm 넘게 바뀌면 다시 만든다
  double most = 0.0, changed = 0.0;
  for (std::size_t i = 0; i < 24; ++i) {
    most = std::max(most, std::abs(squash[i]));
    changed = std::max(changed, std::abs(squash[i] - warped_for_[i]));
  }
  if (most < 0.0003) {
    warped_.clear();
  } else if (warped_.size() != parts.size() || changed > 0.0002) {
    warped_.clear();
    warped_for_ = squash;
    for (const auto& part : parts) {
      auto mesh = std::make_shared<render::Mesh>(*part.mesh);
      const Pose back = part.offset.inverse();
      for (auto& triangle : mesh->positions) {
        for (auto& v : triangle) {
          auto b = part.offset.apply({v.x, v.y, v.z});
          b.z -= length / 2;
          const auto d = node_offset(squash, node_lo_, node_hi_, b);
          const auto w = back.apply({b.x + d.x, b.y + d.y, b.z + d.z + length / 2});
          v = {static_cast<float>(w.x), static_cast<float>(w.y), static_cast<float>(w.z)};
        }
      }
      warped_.push_back(std::move(mesh));
    }
  }
  for (std::size_t k = 0; k < parts.size(); ++k) {
    const auto& part = parts[k];
    out.push_back({k < warped_.size() ? warped_[k] : part.mesh, pose_world * part.offset, part.material, id});  // id: 학습 데이터 물체 번호
  }
  if (fill <= 0.02) return;
  const double level = fill * fill_length;  // 서 있을 때 액체 높이
  // 병이 지금 실제로 어느 쪽을 향하는지 (물리가 넘어뜨리면 lying 표시와 다를 수 있다) 병 축으로 고른다.
  //   예전엔 처음 만든 모양을 계속 써서, 서 있다 쓰러진 병은 선 5각 기둥 액체가 병 밖으로 삐져나와 보였다 (사용자 2026-12-09 truth 화면)
  const auto o = pose_world.apply({0, 0, 0});
  const auto a = pose_world.apply({0, 0, 1});
  const double ax = a.x - o.x, ay = a.y - o.y, az = a.z - o.z;
  if (held || on_robot || az > 0.7) {  // 서 있거나 들림: 병 몸통에 붙은 기둥 (병 축을 따라 찬 만큼) — 병과 같이 돈다
    auto& mesh = held || on_robot ? fill_axis_mesh_ : fill_mesh_;
    if (!mesh) mesh = render::make_cylinder(fill_radius, level, 5);
    out.push_back({mesh, pose_world * Pose::translation(0, 0, fill_start + level / 2), fill_material, id});
    return;
  }
  if (az < -0.7) return;  // 거꾸로 선 병: 드물어 그리지 않는다 (shortcut: 뚜껑 쪽에 고인 액체가 없다)
  // 누움: 단면 원 (반지름 R) 의 아래쪽 깊이 d 만큼 — 수면 너비 w 의 직육면체로 근사한다. 몸통 가운데 아래쪽에, 병 축 방향으로
  const double depth = fill * 2 * fill_radius;
  if (!fill_lying_mesh_) {
    const double w = 2 * std::sqrt(std::max(1e-8, fill_radius * fill_radius - (fill_radius - depth) * (fill_radius - depth)));
    fill_lying_mesh_ = render::make_box(fill_length, w, depth);
  }
  const auto c = pose_world.apply({0, 0, fill_start + fill_length / 2});  // 몸통 가운데 (월드)
  out.push_back({fill_lying_mesh_, Pose::translation(c.x, c.y, c.z - fill_radius + depth / 2) * Pose::yaw(std::atan2(ay, ax)), fill_material, id});
}

void RecyclableItem::tick(double time, double dt) {
  (void)time;
  if (!body.empty() && world != nullptr && world->physics() != nullptr) {
    // 물리가 떨어뜨린다. 여기서는 낙하만 기록한다: 손에서 놓인 높이 → 바닥(회수통 밖)에 닿으면 떨어뜨림
    if (held) {
      was_held = true;
      return;
    }
    if (was_held) {
      was_held = false;
      ++releases;
      last_release_height = z;
      fall_speed = 1.0;  // 낙하 확인 중
      if (soft()) {
        double most = 0.0, left = 0.0;
        for (std::size_t i = 0; i < 24; ++i) most = std::max(most, std::abs(squash[i])), left = std::max(left, std::abs(dent[i]));
        std::fprintf(stderr, "[recycling_world] %s 놓음: 찌그러짐 지금 %.1f mm · 남은 %.1f mm\n", body.c_str(), most * 1000, left * 1000);
      }
    }
    if (fall_speed > 0.0 && z < 0.01) {
      fall_speed = 0.0;
      const auto* recycling = dynamic_cast<const RecyclingWorld*>(world);
      if (!(recycling != nullptr && recycling->bin_containing(*this) != nullptr) && last_release_height > kDropHeight) dropped = true;
    }
    return;
  }
  if (held || on_robot) {
    was_held = was_held || held;
    velocity = {0.0, 0.0};
    return;
  }
  if (was_held) {  // 방금 그리퍼에서 놓였다
    was_held = false;
    ++releases;
    last_release_height = z;
  }
  if (z <= 0.0) {
    return;
  }
  fall_speed += kGravity * dt;  // 자유낙하. 바닥(바구니 안도 바닥 높이)에 닿으면 낙하 여부를 판정한다.
  z = std::max(0.0, z - fall_speed * dt);
  if (z == 0.0) {
    fall_speed = 0.0;
    const auto* recycling = dynamic_cast<const RecyclingWorld*>(world);
    const bool in_bin = recycling != nullptr && recycling->bin_containing(*this) != nullptr;
    if (!in_bin && last_release_height > kDropHeight) {
      dropped = true;
    }
  }
}

// ---- 월드 ----

RecyclingWorld::RecyclingWorld(RecyclingLayout layout) : layout_(std::move(layout)) {
  enable_physics();  // 3D 물리 (MuJoCo): 벽·회수통은 고정 상자, 물품·박스는 자유 몸, 로봇은 URDF
  build_facility();
  // 미션 수거 바구니: 벽 4개(충돌·라이다) + 라벨 텍스처 + 바닥
  for (const auto& bin : layout_.bins) {
    const double hx = bin.inner_x / 2, hy = bin.inner_y / 2, wt = bin.wall;
    render::Material outside = render::solid({bin.color[0], bin.color[1], bin.color[2]}, 0.15F, 30);  // 흰 3D 프린트 상자
    if (!bin.texture.empty()) outside.texture = textures::get(bin.texture);
    // 앞(서쪽, 로봇이 보는 쪽)은 열려 있다: 양옆 + 뒤(동쪽) 세 벽
    const std::array<srf::simulator::Wall, 3> walls{{
        {bin.x, bin.y - hy - wt / 2, hx + wt, wt / 2, bin.height},
        {bin.x, bin.y + hy + wt / 2, hx + wt, wt / 2, bin.height},
        {bin.x + hx + wt / 2, bin.y, wt / 2, hy, bin.height},
    }};
    for (const auto& wall : walls) {
      add_wall(wall);
      add_box(wall.center_x, wall.center_y, wall.height / 2, wall.half_x * 2, wall.half_y * 2, wall.height, outside);
    }
    srf::simulator::Wall lip{bin.x - hx - wt / 2, bin.y, wt / 2, hy, bin.lip};  // 입구(앞) 낮은 턱
    lip.lidar_visible = false;  // 라이다(12.2 cm)보다 낮다: 입구는 열려 있어 라이다가 안쪽 뒷벽까지 봐야 한다
    add_wall(lip);
    add_box(lip.center_x, lip.center_y, lip.height / 2, lip.half_x * 2, lip.half_y * 2, lip.height, outside);
    const render::Color dark{bin.color[0] * 0.92F, bin.color[1] * 0.92F, bin.color[2] * 0.92F};
    add_box(bin.x, bin.y, 0.003, bin.inner_x, bin.inner_y, 0.006, render::solid(dark));
  }
  // 호출 버튼 받침대 (충돌·라이다에 보인다)
  if (!layout_.call_buttons.empty()) {
    const auto& panel = layout_.call_panel;
    add_box(panel.x, panel.y, layout_.call_panel_height / 2, 0.20, 0.10, layout_.call_panel_height,
            render::solid({0.30F, 0.32F, 0.36F}, 0.2F, 30), true);
    add_box(panel.x, panel.y, layout_.call_panel_height + 0.001, 0.20, 0.10, 0.002, render::solid({0.9F, 0.9F, 0.88F}));
  }
  buttons_.resize(layout_.call_buttons.size());
  fixed_wall_count_ = walls().size();
  std::string error;
  if (!physics()->compile(error)) std::fprintf(stderr, "[recycling_world] MuJoCo 컴파일 실패: %s\n", error.c_str());
}

void RecyclingWorld::touch(double x, double y, double z) {
  for (std::size_t i = 0; i < layout_.call_buttons.size(); ++i) {
    const auto& spec = layout_.call_buttons[i];
    auto& state = buttons_[i];
    const bool over = std::hypot(x - spec.x, y - spec.y) < kButtonRadius;
    const bool pressing = over && z <= button_top() + 0.004 && z > button_top() - 0.04;
    if (pressing && !state.down) {
      state.down = true;
      state.lit_until = time() + 1.5;
      ++state.presses;
      if (spec.action == "supply") {
        (void)request_supply();
      } else {
        for (const auto& status : bin_status()) {
          if (status.count > 0) (void)request_empty(status.category);
        }
      }
    } else if (!over || z > button_top() + 0.015) {
      state.down = false;  // 뗐다
    }
  }
}

int RecyclingWorld::button_presses(const std::string& action) const {
  int total = 0;
  for (std::size_t i = 0; i < layout_.call_buttons.size() && i < buttons_.size(); ++i) {
    if (layout_.call_buttons[i].action == action) total += buttons_[i].presses;
  }
  return total;
}

void RecyclingWorld::add_box(double cx, double cy, double cz, double sx, double sy, double sz,
                             const render::Material& material, bool collide) {
  add_static({render::make_box(sx, sy, sz), Pose::translation(cx, cy, cz), material});
  if (collide) {
    add_wall({cx, cy, sx / 2, sy / 2, cz + sz / 2});
  }
}

void RecyclingWorld::randomize(const SceneConfig& config) {
  obstacle_collisions_ = 0;
  wall_collisions_ = 0;
  last_touch_.clear();
  scene_ = config;
  auto& all = objects();
  for (const auto& object : all) {
    if (object && object->kind() == "recyclable") forget_item_body(static_cast<const RecyclableItem&>(*object));
  }
  all.erase(std::remove_if(all.begin(), all.end(),
                           [](const auto& object) {
                             return object && (object->kind() == "recyclable" || object->kind() == "worker" ||
                                               object->kind() == "forklift");
                           }),
            all.end());
  std::mt19937 rng(config.seed);
  place_obstacles(config, rng);

  // 1) 종류 목록
  const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
  const auto random_kind = [&](std::optional<Category> exclude) {
    for (;;) {
      const Category c = kinds[std::uniform_int_distribution<std::size_t>(0, 2)(rng)];
      if (!exclude || c != *exclude) {
        return c;
      }
    }
  };
  std::vector<Category> list;
  const int count = std::max(config.items, 0);
  switch (config.scene) {
    case Scene::Normal:
      if (config.target) {  // 지시 대상이 정확히 하나
        list.push_back(*config.target);
        while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      } else {              // 세 종류가 다 나오게
        for (int i = 0; i < count; ++i) list.push_back(i < 3 ? kinds[static_cast<std::size_t>(i)] : random_kind({}));
      }
      break;
    case Scene::Multi: {  // 같은 종류 후보가 둘 이상
      const Category c = config.target ? *config.target : random_kind({});
      list = {c, c};
      while (static_cast<int>(list.size()) < std::max(count, 2)) list.push_back(random_kind({}));
      break;
    }
    case Scene::Ambiguous:  // 불확실 물품은 없앴다 (대상 지정이 없는 일반 배치와 같다)
      while (static_cast<int>(list.size()) < std::max(count, 1)) list.push_back(random_kind(config.target));
      break;
    case Scene::Absent:  // 대상이 없음 (대상 지정 없으면 작업 영역이 빈다)
      if (config.target) {
        for (int i = 0; i < count; ++i) list.push_back(random_kind(config.target));
      }
      break;
  }
  std::shuffle(list.begin(), list.end(), rng);
  next_item_id_ = 1;
  place_items(list, rng);
  jobs_.clear();
  current_job_.reset();
  pending_.clear();
  cell_state_ = "대기";
  mat_had_items_ = mat_has_items();
  supplies_ = 0;
  collected_.clear();
  supply_rng_.seed(config.seed * 7919U + 13U);
  spawn_agents(config);
}

// 지금 로봇 자리에서 r 밖인가 — 재배치는 로봇을 출발 칸으로 옮기지 않는다 (지난 미션이 끝난 자리에 있다).
//   로봇 밑·몸에 물품·박스가 놓이면 처음부터 닿아 있다 (감점 75 · 물품이 몸 밑)
bool RecyclingWorld::clear_of_robot(double x, double y, double r) const {
  for (const auto& object : const_cast<RecyclingWorld*>(this)->objects()) {
    if (object && object->kind() == "waffle_pi_arm" &&
        std::hypot(object->pose.x - x, object->pose.y - y) < r) {
      return false;
    }
  }
  return true;
}

// 박스(골판지 상자)을 seed 로 1~3개 놓는다: 벽·기둥·다른 상자·수거함 앞·출발 구역에서 떨어진 임의 자리.
void RecyclingWorld::place_obstacles(const SceneConfig& config, std::mt19937& rng) {
  obstacles_.clear();
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const int count = config.obstacles >= 0 ? config.obstacles : 1 + static_cast<int>(rng() % 3);
  const auto& area = layout_.work_area;
  for (int i = 0; i < count; ++i) {
    for (int attempt = 0; attempt < 300; ++attempt) {
      Obstacle o;
      o.yaw = (unit(rng) * 2 - 1) * kPi;  // 다른 물품처럼 아무 방향
      o.x = area.min_x + unit(rng) * (area.max_x - area.min_x);
      o.y = area.min_y + unit(rng) * (area.max_y - area.min_y);
      bool ok = layout_.wall_clearance(o.x, o.y) > 0.30 && !layout_.robot_cell.contains(o.x, o.y, -0.25) && clear_of_robot(o.x, o.y, 0.45);
      for (const auto& bin : layout_.bins) ok = ok && std::hypot(o.x - bin.x, o.y - bin.y) > 0.55;
      for (const auto& other : obstacles_) ok = ok && std::hypot(o.x - other.x, o.y - other.y) > 0.45;
      if (!ok) continue;
      obstacles_.push_back(o);
      break;
    }
  }
  rebuild_obstacle_walls();
}

// 박스 = 자유 상자 몸 (골판지 150 g). 편집·재배치 뒤에는 몸을 모두 지우고 지금 자리에 다시 놓는다
void RecyclingWorld::rebuild_obstacle_walls() {
  auto& physics = *this->physics();
  for (auto& o : obstacles_) {
    if (!o.body.empty()) {
      if (mjsBody* b = mjs_findBody(physics.spec(), o.body.c_str())) mjs_detachBody(physics.spec(), b);
    }
  }
  // 지운 것 (obstacles_ 에서 빠진 박스) 도: box 로 시작하는 몸 중 남은 것
  std::vector<mjsBody*> stale;
  for (mjsElement* e = mjs_firstElement(physics.spec(), mjOBJ_BODY); e != nullptr; e = mjs_nextElement(physics.spec(), e)) {
    if (std::string(mjs_getString(mjs_asBody(e)->name)).rfind("box", 0) == 0) stale.push_back(mjs_asBody(e));
  }
  for (mjsBody* b : stale) mjs_detachBody(physics.spec(), b);
  for (auto& o : obstacles_) {
    o.body = "box" + std::to_string(next_box_serial_++);
    mjsBody* b = mjs_addBody(physics.world_body(), nullptr);
    mjs_setString(b->name, o.body.c_str());
    mjs_setString(mjs_addFreeJoint(b)->name, (o.body + "_free").c_str());
    mjsGeom* g = mjs_addGeom(b, nullptr);
    g->type = mjGEOM_BOX;
    g->size[0] = o.half_w();
    g->size[1] = o.half_t();
    g->size[2] = kObstacleHeight / 2;
    g->mass = 0.15;
    g->friction[0] = 0.5;
    g->contype = srf::simulator::kEnvironmentContype;
    g->conaffinity = srf::simulator::kEnvironmentConaffinity;
    g->group = srf::simulator::kEnvironmentGroup;
  }
  physics.changed();
  std::string error;
  if (!physics.compile(error)) {
    std::fprintf(stderr, "[recycling_world] MuJoCo 컴파일 실패: %s\n", error.c_str());
    return;
  }
  for (const auto& o : obstacles_) {
    srf::simulator::Pose3D p;
    p.x = o.x;
    p.y = o.y;
    p.z = kObstacleHeight / 2;
    p.q = {std::cos(o.yaw / 2), 0.0, 0.0, std::sin(o.yaw / 2)};
    physics.place(o.body, p);
  }
}

void RecyclingWorld::forget_item_body(const RecyclableItem& item) {
  auto& physics = *this->physics();
  if (item.body.empty()) return;
  // 껍질 (flex) 이 노드 몸 이름을 가리키니 몸보다 먼저 지운다
  if (mjsElement* skin = mjs_findElement(physics.spec(), mjOBJ_FLEX, (item.body + "_skin").c_str())) mjs_delete(skin);
  if (mjsBody* b = mjs_findBody(physics.spec(), item.body.c_str())) mjs_detachBody(physics.spec(), b);  // 몸은 detach 로 지운다
  for (std::size_t k = 0;; ++k) {  // 부품 메시도 (연성이면 안 속심 메시까지)
    mjsElement* mesh = mjs_findElement(physics.spec(), mjOBJ_MESH, (item.body + "_part" + std::to_string(k)).c_str());
    if (mesh == nullptr) break;
    mjs_delete(mesh);
    if (mjsElement* inner = mjs_findElement(physics.spec(), mjOBJ_MESH, (item.body + "_inner" + std::to_string(k)).c_str())) mjs_delete(inner);
  }
  physics.changed();
}

void RecyclingWorld::place_item_body(RecyclableItem& item) {
  auto& physics = *this->physics();
  if (item.body.empty()) {
    item.body = "item" + std::to_string(item.id) + "_" + std::to_string(next_box_serial_++);
    item.add_body(physics);
  }
  std::string error;
  if (!physics.compile(error)) {
    std::fprintf(stderr, "[recycling_world] MuJoCo 컴파일 실패: %s\n", error.c_str());
    return;
  }
  physics.place(item.body, item.rest_pose());
  item.sync(physics);
}

void RecyclingWorld::after_step() {
  const auto* physics = this->physics();
  if (physics == nullptr || physics->model() == nullptr) return;
  for (auto& o : obstacles_) {  // 박스가 밀린 자리
    const int id = physics->body(o.body);
    if (id < 0) continue;
    const auto p = physics->body_pose(id);
    o.x = p.x;
    o.y = p.y;
    o.yaw = p.yaw();
    o.z = p.z;
    o.q = p.q;
    o.synced = true;
  }
  // 감점: 로봇 몸 (팔 끝·그리퍼·손목 카메라 빼고) 이 박스·벽·기둥·회수통에 새로 닿을 때마다 1회.
  //   그리퍼로 일부러 미는 것은 감점이 아니다 (규칙)
  const mjModel* m = physics->model();
  const mjData* d = physics->data();
  static const std::set<std::string> kArmTip{"link5", "gripper_left_link", "gripper_right_link", "wrist_bracket",
                                             "camera_link", "end_effector_link"};
  std::set<std::string> now;
  const int floor = mj_name2id(m, mjOBJ_GEOM, "floor");
  for (int c = 0; c < d->ncon; ++c) {
    const int g1 = d->contact[c].geom[0], g2 = d->contact[c].geom[1];
    if (g1 < 0 || g2 < 0) continue;  // 물품 껍질 (flex) 접촉: 박스 · 벽 감점과 상관없다
    for (const auto& [robot_geom, other_geom] : {std::pair{g1, g2}, std::pair{g2, g1}}) {
      if (m->geom_group[robot_geom] != srf::simulator::kRobotGroup || other_geom == floor) continue;
      if (m->geom_group[other_geom] == srf::simulator::kRobotGroup) continue;
      const char* link = mj_id2name(m, mjOBJ_BODY, m->geom_bodyid[robot_geom]);
      if (link != nullptr && kArmTip.count(link)) continue;
      const int other_body = m->geom_bodyid[other_geom];
      const char* name = mj_id2name(m, mjOBJ_BODY, other_body);
      const std::string what = other_body == 0 ? "wall" + std::to_string(other_geom) : (name ? name : "");
      if (what.rfind("box", 0) == 0 || other_body == 0) {
        now.insert(what);
        touch_link_[what] = link ? link : "?";  // 진단: 어느 로봇 링크가 닿았나
      }
    }
  }
  // 접촉은 스텝마다 붙었다 떨어졌다 한다 → 0.5 s 넘게 떨어졌다가 다시 닿을 때만 새로 센다
  for (const auto& what : now) {
    const auto last = last_touch_.find(what);
    const bool fresh = last == last_touch_.end() || time() - last->second > 0.5;
    last_touch_[what] = time();
    if (!fresh) continue;
    if (what.rfind("box", 0) == 0) {
      ++obstacle_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 박스(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    } else {
      ++wall_collisions_;
      std::fprintf(stderr, "[recycling_world] 로봇 몸(%s)이 벽·회수통(%s)에 부딪힘 (박스 %d회 · 벽 %d회 — 감점)\n", touch_link_[what].c_str(), what.c_str(),
                   obstacle_collisions_, wall_collisions_);
    }
  }
}

RecyclableItem* RecyclingWorld::find_item(int id) {
  for (auto& object : objects()) {
    if (object && object->kind() == "recyclable") {
      auto* item = static_cast<RecyclableItem*>(object.get());
      if (item->id == id) return item;
    }
  }
  return nullptr;
}

bool RecyclingWorld::move_item(int id, double x, double y) {
  RecyclableItem* item = find_item(id);
  if (!item || item->held || item->on_robot) return false;
  item->pose.x = x;
  item->pose.y = y;
  item->z = 0.0;  // 놓은 자리의 바닥에 선다 (옛 높이가 남아 떠 있지 않게)
  item->velocity = {0.0, 0.0};
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::lift_item(int id, double z, bool hold) {
  RecyclableItem* item = find_item(id);
  if (!item || item->on_robot || (item->held && !manual_hold_.count(id))) return false;  // 로봇 그리퍼가 든 것은 안 건드린다
  item->z = std::clamp(z, 0.0, 0.6);
  item->velocity = {0.0, 0.0};
  // 물리에서는 그 높이에 놓으면 곧 떨어진다 (손으로 띄워 두는 것은 없다)
  (void)hold;
  manual_hold_.erase(id);
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::rotate_item(int id, double yaw) {
  RecyclableItem* item = find_item(id);
  if (!item || (item->held && !manual_hold_.count(id)) || item->on_robot) return false;
  item->pose.theta = yaw;
  item->z = 0.0;
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::tip_item(int id, bool lying) {
  RecyclableItem* item = find_item(id);
  if (!item || !item->can_lie || item->on_robot || (item->held && !manual_hold_.count(id))) return false;
  item->lying = lying;
  // 서 있을 때와 누웠을 때 몸이 차지하는 반지름·높이 (place_items 와 같은 식)
  const double thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
  item->radius = lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
  item->height = lying ? thickness : item->length;
  item->z = 0.0;
  item->velocity = {0.0, 0.0};
  place_item_body(*item);
  return true;
}

bool RecyclingWorld::rotate_obstacle(int index, double yaw) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_[static_cast<std::size_t>(index)].yaw = yaw;
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::remove_item(int id) {
  auto& list = objects();
  for (auto it = list.begin(); it != list.end(); ++it) {
    if (*it && (*it)->kind() == "recyclable" && static_cast<RecyclableItem*>(it->get())->id == id) {
      if (((*it)->held && !manual_hold_.count(id)) || (*it)->on_robot) return false;
      manual_hold_.erase(id);
      forget_item_body(*static_cast<RecyclableItem*>(it->get()));
      list.erase(it);
      return true;
    }
  }
  return false;
}

int RecyclingWorld::add_item(Category category, double x, double y) {
  const std::size_t before = items().size();
  std::mt19937 rng(static_cast<std::uint32_t>(next_item_id_) * 2654435761u);
  place_items({category}, rng);  // 모양·크기를 만든다 (자리는 곧 옮긴다)
  if (items().size() == before) return 0;
  const int id = next_item_id_ - 1;
  if (!move_item(id, x, y)) return 0;
  return id;
}

bool RecyclingWorld::move_obstacle(int index, double x, double y) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_[static_cast<std::size_t>(index)].x = x;
  obstacles_[static_cast<std::size_t>(index)].y = y;
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::remove_obstacle(int index) {
  if (index < 0 || index >= static_cast<int>(obstacles_.size())) return false;
  obstacles_.erase(obstacles_.begin() + index);
  rebuild_obstacle_walls();
  return true;
}

bool RecyclingWorld::add_obstacle(double x, double y, double yaw) {
  Obstacle o;
  o.x = x;
  o.y = y;
  o.yaw = yaw;
  obstacles_.push_back(o);
  rebuild_obstacle_walls();
  return true;
}

void RecyclingWorld::place_items(const std::vector<Category>& list, std::mt19937& rng) {
  // 작업 매트 안 임의 위치·방향 (이미 있는 물품·서로 겹치지 않게)
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  const auto& area = layout_.work_area;
  std::vector<std::pair<double, double>> placed;
  std::vector<double> radii;
  for (const auto* item : items()) {
    if (area.contains(item->pose.x, item->pose.y) && !item->held) {
      placed.emplace_back(item->pose.x, item->pose.y);
      radii.push_back(item->radius);
    }
  }
  for (const Category category : list) {
    auto item = std::make_unique<RecyclableItem>();
    item->id = next_item_id_++;
    item->category = category;
    build_item(*item, rng);
    // 찌그러진 채 놓인 물품 (연성 물품의 30 %): 아무 방향으로 눌려 납작해진 모양을 MuJoCo 노드 기준점 (dent) 으로 준다 — 카메라 · 학습 데이터에도 나온다.
    //   이미 찌그러진 모양으로 만든 변형 (variant crushed) 은 빼고, 물품 번호로 난수를 따로 뽑아 같은 시드면 배치는 그대로다
    if (const SoftSpec s = soft_spec(*item); s.k > 0 && item->variant.find("crushed") == std::string::npos) {
      std::mt19937 local(static_cast<std::uint32_t>(item->id) * 2654435761U + 12345U);
      if (unit(local) < 0.3) {
        const double phi = unit(local) * 2 * kPi, cx = std::cos(phi), cy = std::sin(phi);
        const double most = (1 - s.core) * item->diameter / 2 * 0.9;
        for (int k = 0; k < 2; ++k) {  // 아래 · 위 모서리마다 눌린 양이 다르다 (한쪽 끝이 더 찌그러짐)
          const double amount = most * (0.3 + 0.7 * unit(local));
          for (int n = k; n < 8; n += 2) {
            const double sx = (n & 4) ? 1.0 : -1.0, sy = (n & 2) ? 1.0 : -1.0;
            const double along = (sx * cx + sy * cy) / std::sqrt(2.0);  // 이 모서리가 누르는 방향 쪽에 얼마나 있나 (-1..1)
            item->dent[static_cast<std::size_t>(n * 3)] = -along * cx * amount;
            item->dent[static_cast<std::size_t>(n * 3 + 1)] = -along * cy * amount;
          }
        }
        item->squash = item->dent;
      }
    }
    item->lying = item->can_lie && unit(rng) < scene_.lying_ratio;
    if (item->lying && item->lay_thin > 0.0) item->lay_roll = static_cast<int>(unit(rng) * 4.0) * kPi / 2;  // 우유팩: 네 면 중 아무 면으로
    if (item->lying && item->lay_thin <= 0.0) item->lay_roll = unit(rng) * 2 * kPi;  // 캔·페트: 긴 축을 아무 각도로 굴러 있다 (라벨이 보이는 면이 매번 다르다)
    const double lying_thickness = item->lay_thin > 0.0 ? (std::abs(std::sin(item->lay_roll)) < 0.5 ? item->lay_thin : item->lay_wide) : item->diameter;
    item->radius = item->lying ? item->length / 2 : item->diameter / 2 * std::sqrt(2.0) * 0.85;
    item->height = item->lying ? lying_thickness : item->length;
    item->mass = 0.05;
    item->friction = 0.5;
    item->movable = true;
    item->graspable = true;
    item->sides = 24;
    const auto& main_color = item->parts[item->parts.size() > 1 ? 1 : 0].material.color;
    item->color = {main_color[0], main_color[1], main_color[2]};
    srf::msgs::Pose2D pose;
    bool ok = false;
    for (int attempt = 0; attempt < 400 && !ok; ++attempt) {
      pose.x = area.min_x + item->radius + 0.02 + unit(rng) * (area.max_x - area.min_x - 2 * (item->radius + 0.02));
      pose.y = area.min_y + item->radius + 0.02 + unit(rng) * (area.max_y - area.min_y - 2 * (item->radius + 0.02));
      pose.theta = (unit(rng) * 2 - 1) * kPi;
      // 벽·기둥에서 로봇 몸이 들어올 만큼 떨어지고, 출발 구역·수거함 앞은 비운다
      ok = layout_.wall_clearance(pose.x, pose.y) > item->radius + 0.12 && !layout_.robot_cell.contains(pose.x, pose.y, -0.10) &&
           clear_of_robot(pose.x, pose.y, 0.35);
      for (const auto& bin : layout_.bins) {
        ok = ok && std::hypot(pose.x - bin.x, pose.y - bin.y) > 0.35;
      }
      for (const auto& o : obstacles_) {  // 상자 가장자리에서 떨어진다
        ok = ok && o.distance(pose.x, pose.y) > item->radius + 0.08;
      }
      if (!ok) continue;
      for (std::size_t i = 0; i < placed.size(); ++i) {
        if (std::hypot(pose.x - placed[i].first, pose.y - placed[i].second) < radii[i] + item->radius + 0.03) {
          ok = false;
          break;
        }
      }
    }
    if (!ok) {
      std::fprintf(stderr, "[recycling] 물품 %d를 놓을 자리가 없다 (작업 매트가 좁다)\n", item->id);
      continue;
    }
    placed.emplace_back(pose.x, pose.y);
    radii.push_back(item->radius);
    auto* added = static_cast<RecyclableItem*>(add(std::move(item), pose));
    place_item_body(*added);
  }
}

// ---- 협동 작업 ----

int RecyclingWorld::count_in(const BinSpec& bin) const {
  int n = 0;
  for (const auto* item : items()) {
    n += bin_containing(*item) == &bin ? 1 : 0;
  }
  return n;
}

bool RecyclingWorld::mat_has_items() const {
  for (const auto* item : items()) {
    if (!item->held && layout_.work_area.contains(item->pose.x, item->pose.y)) {
      return true;
    }
  }
  return false;
}

bool RecyclingWorld::request_supply() {
  if ((current_job_ && current_job_->supply) ||
      std::any_of(jobs_.begin(), jobs_.end(), [](const Job& job) { return job.supply; })) {
    return false;
  }
  jobs_.push_back({true, Category::Can});
  return true;
}

bool RecyclingWorld::request_empty(Category bin) {
  const auto same = [bin](const Job& job) { return !job.supply && job.bin == bin; };
  if ((current_job_ && same(*current_job_)) || std::any_of(jobs_.begin(), jobs_.end(), same)) {
    return false;
  }
  if (std::none_of(layout_.bins.begin(), layout_.bins.end(), [bin](const BinSpec& b) { return b.category == bin; })) {
    return false;
  }
  jobs_.push_back({false, bin});
  return true;
}

std::vector<RecyclingWorld::BinStatus> RecyclingWorld::bin_status() const {
  std::vector<BinStatus> out;
  for (const auto& bin : layout_.bins) {
    BinStatus status;
    status.category = bin.category;
    status.count = count_in(bin);
    status.capacity = scene_.bin_capacity;
    status.full = status.count >= scene_.bin_capacity;
    const auto same = [&](const Job& job) { return !job.supply && job.bin == bin.category; };
    status.requested = (current_job_ && same(*current_job_)) || std::any_of(jobs_.begin(), jobs_.end(), same);
    out.push_back(status);
  }
  return out;
}

void RecyclingWorld::start_next_job() {
  if (operator_ == nullptr || current_job_ || jobs_.empty() || !operator_->idle()) {
    return;
  }
  current_job_ = jobs_.front();
  jobs_.pop_front();
  const auto& L = layout_;
  const auto& idle = L.operator_idle;
  std::vector<Waypoint> route;
  if (current_job_->supply) {
    // 하역장 마대에서 토트에 담아 → 매트에 붓고 → 돌아온다
    operator_->carry_color = {0.2F, 0.45F, 0.85F};
    route = {{2.0, 6.5, 0.0}, {2.2, 7.7, 0.0},
             {L.supply_pickup.x, L.supply_pickup.y, 2.5, CellAction::PickSupply},
             {2.2, 7.7, 0.0}, {L.mat_drop.x, 6.5, 0.0},
             {L.mat_drop.x, L.mat_drop.y, 2.5, CellAction::DumpSupply},
             {L.mat_drop.x, 6.5, 0.0}, {2.0, 6.5, 0.0}, {idle.x, idle.y, 0.5, CellAction::Done}};
    cell_state_ = "공급: 하역장으로";
  } else {
    // 바구니 앞에서 비워 → 종류별 대형 수거함에 붓고 → 돌아온다
    const BinSpec* bin = nullptr;
    for (const auto& b : L.bins) {
      if (b.category == current_job_->bin) bin = &b;
    }
    const auto drop = L.wheelie_drop.count(bin->category) ? L.wheelie_drop.at(bin->category) : srf::msgs::Pose2D{15.65, 2.05, 0};
    operator_->carry_color = bin->color;
    const double front_x = bin->x - bin->inner_x / 2 - 0.45;
    route = {{2.0, 6.5, 0.0}, {front_x - 0.4, 6.4, 0.0},
             {front_x, bin->y, 2.5, CellAction::CollectBin, bin->category},
             {front_x, 1.6, 0.0}, {9.6, 1.6, 0.0},
             {drop.x, drop.y, 2.5, CellAction::DumpWheelie, bin->category},
             {9.6, 1.6, 0.0}, {front_x, 1.6, 0.0}, {front_x - 0.4, 6.4, 0.0}, {2.0, 6.5, 0.0},
             {idle.x, idle.y, 0.5, CellAction::Done}};
    cell_state_ = std::string("비우기(") + category_name(bin->category) + "): 바구니로";
  }
  operator_->route = std::move(route);
  operator_->next = 0;
}

void RecyclingWorld::update() {
  // 1) 작업자가 지점에서 한 일 (step 밖이라 물체를 더하고 지워도 안전하다)
  for (const auto& [action, bin] : pending_) {
    switch (action) {
      case CellAction::PickSupply: cell_state_ = "공급: 매트로 운반"; break;
      case CellAction::DumpSupply: {
        std::vector<Category> list;
        const std::array<Category, 3> kinds{Category::Can, Category::Pet, Category::Paper};
        for (int i = 0; i < 4; ++i) {
          list.push_back(kinds[std::uniform_int_distribution<std::size_t>(0, 2)(supply_rng_)]);
        }
        place_items(list, supply_rng_);
        ++supplies_;
        mat_had_items_ = true;
        cell_state_ = "공급: 돌아가는 중";
        break;
      }
      case CellAction::CollectBin: {
        const BinSpec* spec = nullptr;
        for (const auto& b : layout_.bins) {
          if (b.category == bin) spec = &b;
        }
        auto& all = objects();
        all.erase(std::remove_if(all.begin(), all.end(),
                                 [&](const auto& object) {
                                   const auto* item = dynamic_cast<const RecyclableItem*>(object.get());
                                   if (item == nullptr || spec == nullptr || bin_containing(*item) != spec) {
                                     return false;
                                   }
                                   ++collected_[item->category];
                                   return true;
                                 }),
                  all.end());
        cell_state_ = std::string("비우기(") + category_name(bin) + "): 대형 수거함으로";
        break;
      }
      case CellAction::DumpWheelie: cell_state_ = std::string("비우기(") + category_name(bin) + "): 돌아가는 중"; break;
      case CellAction::Done:
        current_job_.reset();
        cell_state_ = "대기";
        break;
      case CellAction::None: break;
    }
  }
  pending_.clear();

  // 2) 다음 작업
  start_next_job();
}

std::vector<const RecyclableItem*> RecyclingWorld::items() const {
  std::vector<const RecyclableItem*> out;
  for (const auto& object : objects()) {
    if (const auto* item = dynamic_cast<const RecyclableItem*>(object.get())) {
      out.push_back(item);
    }
  }
  return out;
}

const BinSpec* RecyclingWorld::bin_containing(const RecyclableItem& item) const {
  if (item.held || item.on_robot) {
    return nullptr;  // 그리퍼에서 완전히 분리돼야 한다
  }
  for (const auto& bin : layout_.bins) {
    if (bin.inner().contains(item.pose.x, item.pose.y, 0.01) && item.z < bin.height) {
      return &bin;
    }
  }
  return nullptr;
}

std::string RecyclingWorld::truth_json(double time) const {
  std::ostringstream out;
  int correct = 0, wrong = 0, dropped = 0, remaining = 0, held = 0;
  out << "{\"time\":" << fixed(time, 3) << ",\"seed\":" << scene_.seed << ",\"scene\":\"" << scene_name(scene_.scene)
      << "\",\"target\":" << (scene_.target ? std::string("\"") + category_name(*scene_.target) + "\"" : "null")
      << ",\"items\":[";
  std::string robot_json = "null";
  for (const auto& object : objects()) {  // 진단용: 로봇의 진짜 자세 (학습·검증에서 위치 추정 오차를 잴 때)
    if (object && object->kind() == "waffle_pi_arm") {
      robot_json = "{\"x\":" + fixed(object->pose.x, 4) + ",\"y\":" + fixed(object->pose.y, 4) + ",\"yaw\":" + fixed(object->pose.theta, 4) + "}";
    }
  }
  bool first = true;
  for (const auto* item : items()) {
    const BinSpec* bin = bin_containing(*item);
    const std::string state = item->held ? "held" : item->on_robot ? "on_robot" : bin ? "bin"
                              : layout_.work_area.contains(item->pose.x, item->pose.y) ? "work_area" : "floor";
    if (bin) {
      (bin->category == item->category ? correct : wrong) += 1;
    } else if (item->held || item->on_robot) {
      ++held;
    } else {
      ++remaining;
    }
    dropped += item->dropped ? 1 : 0;
    out << (first ? "" : ",") << "{\"id\":" << item->id << ",\"category\":\"" << category_name(item->category)
        << "\",\"variant\":\"" << item->variant << "\",\"x\":" << fixed(item->pose.x, 4)
        << ",\"y\":" << fixed(item->pose.y, 4) << ",\"z\":" << fixed(item->z, 4)
        << ",\"yaw\":" << fixed(item->pose.theta, 3) << ",\"lying\":" << (item->lying ? "true" : "false")
        << ",\"state\":\"" << state << "\",\"bin\":"
        << (bin ? std::string("\"") + category_name(bin->category) + "\"" : "null") << ",\"correct\":"
        << (bin ? (bin->category == item->category ? "true" : "false") : "null") << ",\"bin_error_mm\":"
        << (bin ? fixed(std::hypot(item->pose.x - bin->x, item->pose.y - bin->y) * 1000.0, 1) : "null")
        << ",\"dropped\":" << (item->dropped ? "true" : "false") << ",\"releases\":" << item->releases << "}";
    first = false;
  }
  out << "],\"obstacles\":[";
  for (std::size_t i = 0; i < obstacles_.size(); ++i) {
    out << (i ? "," : "") << "{\"i\":" << i << ",\"x\":" << fixed(obstacles_[i].x, 4) << ",\"y\":" << fixed(obstacles_[i].y, 4)
        << ",\"yaw\":" << fixed(obstacles_[i].yaw, 4) << "}";
  }
  out << "],\"robot\":" << robot_json << ",\"summary\":{\"collisions\":" << obstacle_collisions_ + wall_collisions_ << ",\"box_collisions\":" << obstacle_collisions_
      << ",\"wall_collisions\":" << wall_collisions_ << ",\"total\":" << items().size() << ",\"correct\":" << correct << ",\"wrong\":" << wrong
      << ",\"dropped\":" << dropped << ",\"held\":" << held << ",\"remaining\":" << remaining << "}";
  // 바구니 채움 (VLM·규칙 정책이 쓴다)
  out << ",\"bins\":[";
  bool first_bin = true;
  for (const auto& status : bin_status()) {
    out << (first_bin ? "" : ",") << "{\"bin\":\"" << category_name(status.category) << "\",\"count\":" << status.count
        << ",\"capacity\":" << status.capacity << ",\"full\":" << (status.full ? "true" : "false") << "}";
    first_bin = false;
  }
  out << "]}";
  return out.str();
}

srf::msgs::OccupancyGrid RecyclingWorld::truth_map(double resolution) const {
  srf::msgs::OccupancyGrid grid;
  grid.header = srf::msgs::Header{0.0, "map"};
  const double margin = 0.5;
  grid.info.resolution = resolution;
  grid.info.width = static_cast<std::uint32_t>(std::ceil((layout_.hall_x + 2 * margin) / resolution));
  grid.info.height = static_cast<std::uint32_t>(std::ceil((layout_.hall_y + 2 * margin) / resolution));
  grid.info.origin.position = {-margin, -margin, 0.0};
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(static_cast<std::size_t>(grid.info.width) * grid.info.height, -1);
  for (std::uint32_t j = 0; j < grid.info.height; ++j) {
    for (std::uint32_t i = 0; i < grid.info.width; ++i) {
      const double x = -margin + (i + 0.5) * resolution, y = -margin + (j + 0.5) * resolution;
      // 지도는 물체 없이 고정 구조물(미로 벽·기둥·수거함)만 담는다: 앞쪽 fixed_wall_count_ 개. 그 뒤는 장면마다 바뀌는 박스다.
      // 벽(두께 1~2 cm)이 셀(5 cm)보다 얇아서 셀 중심 한 점만 보면 가로 벽이 통째로 빠진다 → 셀과 겹치면 점유로 칠한다.
      bool occupied = false;
      const double reach = resolution / 2 - 1e-6;
      for (std::size_t k = 0; k < fixed_wall_count_ && k < walls().size(); ++k) {
        const auto& w = walls()[k];
        if (std::abs(x - w.center_x) <= w.half_x + reach && std::abs(y - w.center_y) <= w.half_y + reach && w.height > 0.05) {
          occupied = true;
          break;
        }
      }
      const bool inside = x > 0 && y > 0 && x < layout_.hall_x && y < layout_.hall_y;
      grid.data[static_cast<std::size_t>(j) * grid.info.width + i] = occupied ? 100 : inside ? 0 : -1;
    }
  }
  return grid;
}

srf::msgs::MapMarkers RecyclingWorld::default_markers() const {
  using srf::msgs::MapMarker;
  using srf::msgs::MapZone;
  srf::msgs::MapMarkers m;
  const auto marker = [&](const std::string& name, const std::string& kind, double x, double y, double z, double yaw,
                          srf::msgs::Vector3 scale, std::vector<srf::msgs::KeyValue> properties) {
    MapMarker item;
    item.name = name;
    item.kind = kind;
    item.pose.position = {x, y, z};
    item.pose.orientation = {0, 0, std::sin(yaw / 2), std::cos(yaw / 2)};
    item.scale = scale;
    item.properties = std::move(properties);
    m.markers.push_back(item);
  };
  const auto rect = [&](const std::string& name, const std::string& kind, const Rect& r,
                        std::vector<srf::msgs::KeyValue> properties) {
    MapZone zone;
    zone.name = name;
    zone.kind = kind;
    zone.polygon = {{r.min_x, r.min_y, 0}, {r.max_x, r.min_y, 0}, {r.max_x, r.max_y, 0}, {r.min_x, r.max_y, 0}};
    zone.properties = std::move(properties);
    m.zones.push_back(zone);
  };
  const auto& L = layout_;
  marker("robot_home", "home", L.robot_start.x, L.robot_start.y, 0, L.robot_start.theta, {}, {{"role", "start"}});
  const auto& w = L.work_area;
  marker("work_mat", "pick", w.center_x(), w.center_y(), 0.002, 0, {w.max_x - w.min_x, w.max_y - w.min_y, 0},
         {{"role", "scatter_area"}});
  marker("work_mat_approach", "waypoint", L.work_approach.x, L.work_approach.y, 0, L.work_approach.theta, {}, {{"for", "work_mat"}});
  for (const auto& bin : L.bins) {
    const std::string c = category_name(bin.category);
    // 자세 = 상자 가운데 (크기의 반씩 위아래) — 윗면 높이를 넣으면 라벨 상자가 통 위 허공까지 반 칸 올라간다
    marker("bin_" + c, "drop", bin.x, bin.y, bin.height / 2, 0, {bin.inner_x, bin.inner_y, bin.height},
           {{"category", c}, {"capacity", std::to_string(scene_.bin_capacity)}});
    // bin_<종류>_approach 는 적지 않는다: coordinator 가 통 위치에서 계산한다 (통 앞면에서 로봇 앞끝이 5 cm)
  }
  for (const auto& tag : L.tags) {  // AprilTag (tag36h11): 수거함 안쪽 뒷벽
    marker("tag_" + std::to_string(tag.id), "tag", tag.x, tag.y, tag.z, tag.yaw,
           {tag.size, tag.size, 0}, {{"family", "tag36h11"}, {"id", std::to_string(tag.id)}});
  }
  rect("robot_cell", "info", L.robot_cell, {});
  m.zones.back().owner = "robot";
  rect("bins_slow", "speed", {L.bins.front().x - 0.45, L.bins.front().y - 0.3, L.bins.back().x + 0.1, L.bins.back().y + 0.3},
       {{"speed_limit", "0.10"}});
  return m;
}

// 박스: 골판지 상자 (큰 면 · 좁은 면 · 위아래 면은 실제 사진에서 만든 텍스처). 지역 좌표 x = 큰 면 방향.
void RecyclingWorld::add_obstacle_instances(std::vector<render::Instance>& out) const {
  {

    const auto textured = [](const char* name) {
      render::Material m = render::solid({1, 1, 1}, 0.04F, 12.0F);
      m.texture = textures::get(name);
      return m;
    };
    static const auto big = render::make_box(kObstacleWidth, 0.002, kObstacleHeight);
    static const auto side = render::make_box(0.002, kObstacleThickness, kObstacleHeight);
    static const auto cap = render::make_box(kObstacleWidth, kObstacleThickness, 0.002);
    static const render::Material big_m = textured("photo/cardboard-obstacle/big"), side_m = textured("photo/cardboard-obstacle/side"),
                                  cap_m = textured("photo/cardboard-obstacle/plain");
    const double t = kObstacleThickness / 2, w = kObstacleWidth / 2;
    int index = 0;
    for (const auto& o : obstacles_) {
      const int id = kObstacleIdBase + index++;
      // 가운데 기준: 물리가 알려 준 자세 (밀려 넘어진 것도 그대로). 아직 물리가 안 돌았으면 바닥에 세운 자세
      const Pose base = o.synced ? pose_of({o.x, o.y, o.z, o.q}) : Pose::translation(o.x, o.y, kObstacleHeight / 2) * Pose::yaw(o.yaw);
      const double hh = kObstacleHeight / 2;
      out.push_back({big, base * Pose::translation(0, t - 0.001, 0), big_m, id});
      out.push_back({big, base * Pose::translation(0, -t + 0.001, 0), big_m, id});
      out.push_back({side, base * Pose::translation(w - 0.001, 0, 0), side_m, id});
      out.push_back({side, base * Pose::translation(-w + 0.001, 0, 0), side_m, id});
      out.push_back({cap, base * Pose::translation(0, 0, hh - 0.001), cap_m, id});
      out.push_back({cap, base * Pose::translation(0, 0, -hh + 0.001), cap_m, id});
    }
  }
}

void RecyclingWorld::add_render_instances(std::vector<render::Instance>& out, bool opaque) const {
  out.insert(out.end(), static_instances_.begin(), static_instances_.end());
  add_conveyor_render(out);
  // 바구니 상태 램프 (칸막이): 초록 여유 · 주황 하나 남음 · 빨강 꽉 참 · 파랑 깜빡임 = 작업자가 비우러 옴
  static const auto lamp = render::make_cylinder(0.035, 0.03, 20);
  const auto status = bin_status();
  for (std::size_t i = 0; i < status.size() && i < layout_.bins.size(); ++i) {
    const auto& st = status[i];
    render::Color color = st.full ? render::Color{0.95F, 0.12F, 0.1F}
                          : st.count >= st.capacity - 1 ? render::Color{1.0F, 0.6F, 0.05F}
                                                        : render::Color{0.15F, 0.85F, 0.25F};
    if (st.requested && std::fmod(time(), 1.0) < 0.5) {
      color = {0.2F, 0.5F, 1.0F};
    }
    render::Material light = render::solid(color);
    light.emissive = 0.95F;
    out.push_back({lamp, Pose::translation(8.585, layout_.bins[i].y + 0.3, 0.55) * Pose::axis_angle({0, 1, 0}, kPi / 2), light});
  }
  // 호출 버튼: 눌린 동안 6 mm 내려가고, 누른 뒤 1.5 초 불이 들어온다
  static const auto cap = render::make_cylinder(kButtonRadius, kButtonCap, 24);
  for (std::size_t i = 0; i < layout_.call_buttons.size() && i < buttons_.size(); ++i) {
    const auto& spec = layout_.call_buttons[i];
    render::Material m = render::solid(spec.color, 0.3F, 40);
    if (buttons_[i].lit_until > time()) m.emissive = 0.9F;
    const double z = layout_.call_panel_height + kButtonCap / 2 - (buttons_[i].down ? 0.006 : 0.0);
    out.push_back({cap, Pose::translation(spec.x, spec.y, z), m});
  }
  add_obstacle_instances(out);
  for (const auto& object : objects()) {
    if (const auto* visual = dynamic_cast<const VisualObject*>(object.get())) {
      visual->add_render(out, time());
    }
  }
  if (opaque) {
    // 3D truth 뷰: 유리·비닐 같은 투명 재질도 불투명하게 그려 뒤가 비쳐 보이지 않게 한다.
    for (auto& instance : out) {
      if (instance.material.see_through) continue;  // 투명 PET 병은 비친다
      instance.material.blend = render::Blend::Opaque;
      instance.material.opacity = 1.0F;
    }
  }
}

}  // namespace srf_recycling_ws::sim
