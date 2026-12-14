// 프로젝트 3 폐쇄형 분리수거 미로 (정적): 바닥·테이프·벽판·기둥(파란 연결 기둥·끝은 알루미늄 프로파일)·출발 구역·AprilTag.
// 좌표: 미로 (0,0)~(2.4,2.0) m, 원점은 테이프 외곽 왼쪽 아래. 출발 구역은 서쪽 아래, 수거함은 동쪽 벽 앞.
#include <cmath>
#include <memory>
#include <random>
#include <vector>

#include "render/textures.hpp"
#include "world/recycling_world.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;

using render::Color;
using render::Material;
using render::Pose;

Material tex(const std::string& name, float su = 1, float sv = 1, Color tint = {1, 1, 1}, float specular = 0.05F,
             float shininess = 24.0F) {
  Material m = render::solid(tint, specular, shininess);
  m.texture = textures::get(name);
  m.uv_scale = {su, sv};
  return m;
}

// 텍스처 대비를 평균 둘레로 k 배 (새 텍스처 — 원본 공유 텍스처는 그대로)
std::shared_ptr<const render::Texture> with_contrast(const std::shared_ptr<const render::Texture>& source, float k) {
  if (!source) return source;
  auto out = std::make_shared<render::Texture>(*source);
  const std::size_t n = out->rgba.size() / 4;
  if (n == 0) return out;
  double mean[3] = {0, 0, 0};
  for (std::size_t i = 0; i < n; ++i)
    for (int c = 0; c < 3; ++c) mean[c] += out->rgba[i * 4 + static_cast<std::size_t>(c)];
  for (auto& m : mean) m /= static_cast<double>(n);
  for (std::size_t i = 0; i < n; ++i)
    for (int c = 0; c < 3; ++c) {
      auto& v = out->rgba[i * 4 + static_cast<std::size_t>(c)];
      v = static_cast<std::uint8_t>(std::clamp(mean[c] + (v - mean[c]) * k, 0.0, 255.0));
    }
  return out;
}

// 벽에 붙이는 판: 법선이 yaw 방향 (글씨가 바로 읽히게).
Pose facing(double x, double y, double z, double yaw) {
  return Pose::translation(x, y, z) * Pose::yaw(yaw + kPi / 2) * Pose::axis_angle({1, 0, 0}, kPi / 2);
}

}  // namespace

void RecyclingWorld::build_facility() {
  const auto& L = layout_;
  const double hx = L.hall_x, hy = L.hall_y, wh = L.wall_height;

  // ---- 바닥: 미로 둘레 1 m 까지 같은 바닥 ----
  const double margin = 1.0;
  // 바닥은 실제 카펫 사진 (타일 한 장 ≈ 0.6 m). 출발 구역은 따로 칠하지 않는다 (도면의 연두색은 구역 표시용).
  const float repeat = static_cast<float>((hx + 2 * margin) / 0.6);
  // 실물 카펫은 사진보다 어둡다 (주변광을 올려 옆면을 밝힌 만큼 바닥 텍스처를 낮춘다 — 실기 녹화의 바닥 평균 120~144)
  // 색: 실기 손목 영상 (2026-12-14) 바닥 평균 (104, 108, 108) — 시뮬 채도 0.6 을 거쳐 그렇게 나오게 R 을 조금 낮춘다 (예전 0.52 회색은 23 % 밝았다)
  Material carpet = tex("photo/carpet-floor/floor", repeat, static_cast<float>((hy + 2 * margin) / 0.6), {0.39F, 0.42F, 0.42F}, 0.02F, 8.0F);
  // 실기 손목 D435 (2026-12-14) 같은 거리 바닥과 맞춘다: 사진 텍스처 무늬가 실기 영상보다 거칠어 대비 0.7 배 (렌즈 흐림 0.7 px 과 같이)
  carpet.texture = with_contrast(carpet.texture, 0.7F);
  // 카펫은 평평하지 않다 (사용자 2026-12-14): 바닥 굴곡 ±3 mm (40 ~ 100 cm 물결 셋) + 카펫 결 ±1.5 mm (4 cm 칸마다). 그리기만 (컬러 · 깊이가 같은 바닥을 본다),
  //   물리 바닥은 평평 (카펫 털은 눌린다). 값은 어림 — 실기 깊이로 바닥 거칠기를 재면 맞춘다. 윗면 UV 는 상자 윗면과 같게 (텍스처가 그대로)
  {
    const double x0 = hx / 2 - (hx + 2 * margin) / 2, y0 = hy / 2 - (hy + 2 * margin) / 2, w = hx + 2 * margin, h = hy + 2 * margin, cell = 0.04;
    struct Wave {
      double kx, ky, phase, amp;
    };
    std::mt19937 rng(20261214);
    std::uniform_real_distribution<double> u(0.0, 1.0);
    std::vector<Wave> waves;
    for (int k = 0; k < 3; ++k) {
      const double dir = 2 * kPi * u(rng), len = 0.4 + 0.6 * u(rng);
      waves.push_back({2 * kPi / len * std::cos(dir), 2 * kPi / len * std::sin(dir), 2 * kPi * u(rng), 0.001});
    }
    const int nx = static_cast<int>(std::ceil(w / cell)), ny = static_cast<int>(std::ceil(h / cell));
    std::vector<double> pile(static_cast<std::size_t>((nx + 1) * (ny + 1)));
    for (auto& v : pile) v = (2 * u(rng) - 1) * 0.0015;
    const auto z_at = [&](int i, int j) {
      const double x = x0 + i * cell, y = y0 + j * cell;
      double z = pile[static_cast<std::size_t>(j * (nx + 1) + i)];
      for (const auto& wv : waves) z += wv.amp * std::sin(wv.kx * x + wv.ky * y + wv.phase);
      return z;
    };
    auto mesh = std::make_shared<render::Mesh>();
    const auto vertex = [&](int i, int j) { return render::F3{static_cast<float>(x0 + i * cell), static_cast<float>(y0 + j * cell), static_cast<float>(z_at(i, j))}; };
    const auto uv = [&](int i, int j) { return render::UV{static_cast<float>(i * cell / w), static_cast<float>(1.0 - j * cell / h)}; };
    const auto normal = [](const render::F3& a, const render::F3& b, const render::F3& c) {
      const double ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z, vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
      double nx2 = uy * vz - uz * vy, ny2 = uz * vx - ux * vz, nz2 = ux * vy - uy * vx;
      const double l = std::max(1e-12, std::sqrt(nx2 * nx2 + ny2 * ny2 + nz2 * nz2));
      return render::F3{static_cast<float>(nx2 / l), static_cast<float>(ny2 / l), static_cast<float>(nz2 / l)};
    };
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const auto a = vertex(i, j), b = vertex(i + 1, j), c = vertex(i + 1, j + 1), d = vertex(i, j + 1);
        const auto n1 = normal(a, b, c), n2 = normal(a, c, d);
        mesh->add({a, b, c}, {n1, n1, n1}, {uv(i, j), uv(i + 1, j), uv(i + 1, j + 1)});
        mesh->add({a, c, d}, {n2, n2, n2}, {uv(i, j), uv(i + 1, j + 1), uv(i, j + 1)});
      }
    mesh->finish();
    add_static({mesh, render::Pose{}, carpet});
  }
  // 외곽 테이프 (점선 느낌의 올리브색 띠)
  const Material tape = render::solid({0.46F, 0.45F, 0.38F});
  const double b = 0.012;
  add_box(hx / 2, 0.0, 0.001, hx, b, 0.0008, tape);
  add_box(hx / 2, hy, 0.001, hx, b, 0.0008, tape);
  add_box(0.0, hy / 2, 0.001, b, hy, 0.0008, tape);
  add_box(hx, hy / 2, 0.001, b, hy, 0.0008, tape);

  // ---- 벽판 (충돌·라이다) ----
  // 약간 반사가 있는 회색 아크릴 판 (실물 사진을 흐려 만든 텍스처 + 높은 광택)
  const Material panel = tex("photo/acrylic-wall/wall", 1, 1, {1, 1, 1}, 0.85F, 140);  // 실물은 더 파랗다 → 텍스처를 파랗게 만들었다
  const double t = L.wall_thickness;
  for (const auto& w : L.walls) {
    const double len = std::hypot(w.x1 - w.x0, w.y1 - w.y0);
    const bool horizontal = std::abs(w.y1 - w.y0) < 1e-9;
    const double cx = (w.x0 + w.x1) / 2, cy = (w.y0 + w.y1) / 2;
    add_box(cx, cy, wh / 2, horizontal ? len : t, horizontal ? t : len, wh, panel, true);
  }
  // ---- 기둥 ----
  //   벽판과 벽판을 잇는 곳: 파란 3D 프린트 연결 기둥 (나사 박힌 플라스틱).
  //   벽 하나만 닿는 곳 (안쪽 칸막이 I1·I2 의 튀어나온 끝): 알루미늄 프로파일 (각 면 가운데 T 홈).
  const Material connector = render::solid({0.08F, 0.22F, 0.92F}, 0.35F, 60);
  const Material aluminum = render::solid({0.78F, 0.80F, 0.83F}, 0.7F, 90);
  const Material slot = render::solid({0.30F, 0.31F, 0.33F}, 0.2F, 20);
  const auto walls_at = [&](double px, double py) {
    int n = 0;
    for (const auto& w : L.walls) {
      n += (std::hypot(w.x0 - px, w.y0 - py) < 1e-6) + (std::hypot(w.x1 - px, w.y1 - py) < 1e-6);
    }
    return n;
  };
  const double ps = L.pillar_size, h = wh + 0.005;
  for (const auto& [px, py] : L.pillars) {
    if (walls_at(px, py) != 1) {
      add_box(px, py, wh / 2, ps, ps, h, connector, true);
      continue;
    }
    add_box(px, py, wh / 2, ps, ps, h, aluminum, true);
    const double groove = ps * 0.2, inset = ps / 2 + 0.0005;  // 홈: 폭 = 한 변의 1/5, 면에서 살짝 밖에 어두운 띠로
    add_box(px + inset, py, wh / 2, 0.001, groove, h, slot);
    add_box(px - inset, py, wh / 2, 0.001, groove, h, slot);
    add_box(px, py + inset, wh / 2, groove, 0.001, h, slot);
    add_box(px, py - inset, wh / 2, groove, 0.001, h, slot);
  }

  // ---- AprilTag (수거함 구역 표지) ----
  for (const auto& tag : L.tags) {
    Material m = tex("photo/apriltag-36h11/tag" + std::to_string(tag.id), 1, 1, {1, 1, 1}, 0.0F, 1.0F);
    add_static({render::make_quad(tag.size, tag.size), facing(tag.x, tag.y, tag.z, tag.yaw), m});
  }
}

}  // namespace srf_recycling_ws::sim
