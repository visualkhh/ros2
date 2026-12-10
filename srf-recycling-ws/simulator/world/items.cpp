// 재활용품 카탈로그: 종류별 여러 변형 (크기는 OpenMANIPULATOR-X 그리퍼로 집을 수 있는 범위).
#include <cmath>

#include "render/textures.hpp"
#include "world/recycling_world.hpp"

namespace srf_recycling_ws::sim {

namespace {

constexpr double kPi = 3.14159265358979323846;
using render::Color;
using render::Material;
using render::Pose;

Pose up(double z) { return Pose::translation(0, 0, z); }

Material textured(const std::string& texture, Color tint = {1, 1, 1}, float specular = 0.05F, float shininess = 24.0F) {
  Material m = render::solid(tint, specular, shininess);
  m.texture = textures::get(texture);
  return m;
}

Material metal(Color color) { return render::solid(color, 0.65F, 60.0F); }

Material clear_plastic(Color tint, float opacity) {
  Material m = render::solid(tint, 0.7F, 80.0F);
  m.blend = render::Blend::Alpha;
  m.see_through = true;
  m.opacity = opacity;
  return m;
}

template <class T>
const T& pick(const std::vector<T>& list, std::mt19937& rng) {
  return list[std::uniform_int_distribution<std::size_t>(0, list.size() - 1)(rng)];
}

// 코카-콜라 250ml 캔 (이 시뮬레이터의 캔류는 이것 하나). 몸통 그림은 실제 제품 사진에서 만든 텍스처다
// (simulator/assets/photos/coca-cola-250ml, 출처·이용 범위는 SOURCE.md). 치수는 사용자 실측: 지름 52.5 mm, 높이 133 mm (찌그러진 것은 110 mm).
void can(RecyclableItem& item, std::mt19937& rng) {
  const bool crushed = std::bernoulli_distribution(0.25)(rng);
  item.diameter = 0.0525;
  item.length = crushed ? 0.110 : 0.133;
  item.can_lie = true;
  item.variant = crushed ? "can/crushed_coca_cola_250ml" : "can/coca_cola_250ml";
  const double r = item.diameter / 2;
  const Color alu{0.55F, 0.56F, 0.58F};  // 테 · 바닥 은색 (밝아진 조명에서 하얗게 날지 않게 — 실기 녹화의 무딘 은색)
  const double rim = 0.004;  // 사진에서 위·아래 알루미늄 테 약 3.7 mm
  const double body = item.length - 2 * rim;
  auto body_mesh = crushed ? render::make_crushed_cylinder(r, body, 0.28, static_cast<std::uint32_t>(rng()))
                           : render::make_cylinder(r, body);
  item.parts.push_back({render::make_frustum(r * 0.9, r, rim), up(rim / 2), metal(alu)});                                  // 바닥 테
  item.parts.push_back({body_mesh, up(rim + body / 2), textured("photo/coca-cola-250ml/can_wrap", {1, 1, 1}, 0.7F, 80)});  // 칠한 알루미늄: 좁고 밝은 반사
  item.parts.push_back({render::make_frustum(r, r * 0.86, rim, 32, false), up(item.length - rim / 2), metal(alu)});       // 어깨 (윗면은 뚜껑이 덮는다 — 막으면 흰 판이 뚜껑을 가렸다)
  // 뚜껑: 실물 (손목 RealSense) 은 하얗지 않고 무딘 은색 — 가장자리 홈 (어두운 띠) 안에 조금 밝은 판 (실기 2026-12-09 녹화와 맞춤)
  item.parts.push_back({render::make_cylinder(r * 0.84, 0.002), up(item.length - 0.0012), render::solid({0.20F, 0.21F, 0.22F}, 0.3F, 30)});  // 홈
  item.parts.push_back({render::make_cylinder(r * 0.76, 0.002), up(item.length - 0.001), render::solid({0.36F, 0.37F, 0.39F}, 0.45F, 40)});  // 뚜껑 판 (윗면은 천장 빛을 다 받아 이 값이면 실물 은색 밝기)
  item.parts.push_back({render::make_box(0.014, 0.008, 0.0015), Pose::translation(0.006, 0, item.length), metal({0.7F, 0.7F, 0.72F})});  // 따개
}

// 포켓몬 몬스터볼 소다맛 220ml PET (이 시뮬레이터의 페트병은 이것 하나). 치수는 사용자 실측:
//   높이(뚜껑 포함) 170 mm, 몸통은 5각 기둥(외접원 지름 52.8 mm), 뚜껑 지름 23 mm.
//   위쪽 몬스터볼(장난감 마개)은 뺀 일반 뚜껑이다.
// 몸통 그림은 제품 사진에서 만든 텍스처다 (simulator/assets/photos/pokemon-monsterball-soda-220ml, 출처·이용 범위는 SOURCE.md).
void bottle(RecyclableItem& item, std::mt19937& rng) {
  item.diameter = 0.0528;
  item.length = 0.170;
  item.can_lie = true;
  // 30% 는 라벨을 뜯은 빈 병 (패널 홈이 있는 투명 몸통), 라벨 있는 병의 25% 는 찌그러졌다 (몸통을 눌러 우그러짐, 높이 85%)
  const bool bare = std::bernoulli_distribution(0.3)(rng);
  const bool crushed = !bare && std::bernoulli_distribution(0.25)(rng);
  item.variant = bare ? "pet/monster_ball_soda_220ml_bare" : crushed ? "pet/crushed_monster_ball_soda_220ml" : "pet/monster_ball_soda_220ml";
  const double r = item.diameter / 2;          // 5각형 외접 반지름
  const double neck_r = 0.0105, cap_r = 0.0115;  // 뚜껑 지름 23 mm
  const double base = 0.010;                   // 바닥 굴곡
  const double shoulder_top = 0.150;           // 어깨가 목에 닿는 높이
  const double shoulder = 0.036;               // 어깨 높이 (몸통은 base..shoulder_top - shoulder)
  const double body_top = shoulder_top - shoulder;
  const double body = body_top - base;
  const Material plastic = clear_plastic({0.70F, 0.80F, 0.86F}, 0.26F);  // 투명 PET (뒤가 비친다)
  const Color cap_color = Color{0.85F, 0.08F, 0.06F};  // 제품 사진의 빨간 뚜껑
  // 투명 몸통 안쪽 음료: 25% 빈 병, 25% 가득, 나머지는 10~90% 아무 만큼 (병이 눕거나 서도 맞게 add_render 가 그린다)
  const double pick_fill = std::uniform_real_distribution<double>(0.0, 1.0)(rng);
  item.fill = pick_fill < 0.25 ? 0.0 : pick_fill < 0.5 ? 1.0 : std::uniform_real_distribution<double>(0.1, 0.9)(rng);
  item.fill_radius = r * 0.85;
  item.fill_start = base;
  item.fill_length = body;
  item.fill_material = clear_plastic({0.55F, 0.75F, 0.9F}, 0.4F);
  item.parts.push_back({render::make_frustum(r * 0.85, r, base, 5), up(base / 2), plastic});                    // 바닥
  // 5각 기둥 몸통 (제품 사진). 라벨이 없는 옆은 투명해서 뒤쪽 라벨·내용물이 비친다 (알파는 텍스처에 있다)
  Material wrap = textured(bare ? "photo/pokemon-monsterball-soda-220ml/pet_bare_wrap" : "photo/pokemon-monsterball-soda-220ml/pet_wrap", {1, 1, 1}, 0.5F, 60);
  wrap.blend = render::Blend::Alpha;
  wrap.see_through = true;
  item.parts.push_back({crushed ? render::make_crushed_cylinder(r, body, 0.32, static_cast<std::uint32_t>(rng()), 5)
                                : render::make_frustum(r, r, body, 5, false),
                        up(base + body / 2), wrap});  // 뚜껑면 없이 (윗면에 라벨이 늘어나 보인다)
  item.parts.push_back({render::make_frustum(r, neck_r, shoulder, 32, false), up(body_top + shoulder / 2), plastic});  // 어깨
  item.parts.push_back({render::make_cylinder(neck_r, item.length - shoulder_top - 0.012 + 0.004), up(shoulder_top + 0.004), plastic});  // 목
  // 실물 뚜껑 (사진 real_front · real_bare): 목에 흰 고리 (지름 26 mm · 3 mm) 위로 키 큰 빨간 스포츠 뚜껑 (17 mm).
  //   그 위 투명 돔 (몬스터볼 장난감 마개) 은 사용자 실측 170 mm 밖이라 넣지 않는다
  const double cap_h = 0.017, ring_h = 0.003;
  item.parts.push_back({render::make_cylinder(0.013, ring_h), up(item.length - cap_h - ring_h / 2), render::solid({0.93F, 0.93F, 0.90F}, 0.2F, 20)});  // 흰 고리
  item.parts.push_back({render::make_cylinder(cap_r, cap_h), up(item.length - cap_h / 2), render::solid(cap_color, 0.25F, 30)});  // 뚜껑
}

// 남양 에몽 190ml 카톤 (종이류의 우유팩): 초코에몽 · 말차에몽 두 가지 (반반). 면마다 실제 제품 사진에서 만든 그림을
// 얇은 판 네 장으로 입힌다 (simulator/assets/photos/namyang-{choco,malcha}emong-190ml, 출처·이용 범위는 각 SOURCE.md).
// 치수는 사용자 실측(초코에몽): 높이 118 mm (몸통 110 + 윗면 3 + 지붕 핀 5), 가로 50 mm, 세로 37 mm.
// 말차에몽은 같은 T/P 190ml 포맷이라 같은 치수를 쓴다 (실측 아님).
// 앞(+x) · 오른쪽(+y) · 뒤(-x) · 왼쪽(-y). 판 하나의 그림은 "바깥에서 본 모습" (렌더러 박스 UV 규약).
void milk_carton(RecyclableItem& item, std::mt19937& rng) {
  constexpr double W = 0.050, cap = 0.003, fin = 0.005, t = 0.0008;
  const bool matcha = std::bernoulli_distribution(0.5)(rng);
  // 25% 는 찌그러졌다: 앞뒤로 눌려 얇아지고 (세로 37 mm → 50~70 %) 조금 낮아지며 (85~95 %), 앞·뒤 판이 비뚤어진다
  const bool crushed = std::bernoulli_distribution(0.25)(rng);
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const double D = crushed ? 0.037 * (0.5 + 0.2 * u(rng)) : 0.037, H = crushed ? 0.110 * (0.85 + 0.1 * u(rng)) : 0.110;
  const double bend = crushed ? (u(rng) - 0.5) * 0.3 : 0.0;  // 앞·뒤 판 비틀림 (rad, ±8.6°)
  const std::string folder = matcha ? "photo/namyang-malchaemong-190ml/" : "photo/namyang-chocoemong-190ml/";
  item.diameter = W;
  item.can_lie = true;  // 우유팩도 눕는다 (바닥에 닿는 면은 roll 로 정한다)
  item.lay_thin = D;
  item.lay_wide = W;
  item.length = H + cap + fin;
  item.variant = crushed ? (matcha ? "paper/crushed_matcha_emong_190ml" : "paper/crushed_choco_emong_190ml")
                          : (matcha ? "paper/matcha_emong_190ml" : "paper/choco_emong_190ml");
  const auto face = [&](const char* name) { return textured(folder + name, {1, 1, 1}, 0.25F, 30); };
  item.parts.push_back({render::make_box(t, W, H), Pose::translation(D / 2 - t / 2, 0, H / 2) * Pose::yaw(bend), face("front")});
  item.parts.push_back({render::make_box(t, W, H), Pose::translation(-D / 2 + t / 2, 0, H / 2) * Pose::yaw(-bend), face("back")});
  item.parts.push_back({render::make_box(D, t, H), Pose::translation(0, W / 2 - t / 2, H / 2), face("right")});
  item.parts.push_back({render::make_box(D, t, H), Pose::translation(0, -W / 2 + t / 2, H / 2), face("left")});
  const Material top = render::solid(matcha ? Color{0.33F, 0.45F, 0.22F} : Color{0.42F, 0.19F, 0.14F}, 0.3F, 24.0F);
  item.parts.push_back({render::make_box(D, W, cap), Pose::translation(0, 0, H + cap / 2), top});                    // 윗면
  item.parts.push_back({render::make_box(0.004, W * 0.92, fin), Pose::translation(0, 0, H + cap + fin / 2), top});  // 지붕 접합 핀
}

}  // namespace

// 물품은 이 세 가지뿐: 코카-콜라 캔 · 몬스터볼 소다 PET · 에몽 우유팩 (Unknown/Other 는 만들지 않는다)
void build_item(RecyclableItem& item, std::mt19937& rng) {
  switch (item.category) {
    case Category::Can: can(item, rng); break;
    case Category::Pet: bottle(item, rng); break;
    case Category::Paper: milk_carton(item, rng); break;
    case Category::Unknown:
    case Category::Other: break;
  }
}

}  // namespace srf_recycling_ws::sim
