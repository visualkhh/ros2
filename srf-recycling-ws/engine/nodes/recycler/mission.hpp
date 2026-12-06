#pragma once

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "perception.hpp"

// 분리수거 미션의 판단 (순수 함수 — 노드·하드웨어 없이 시험한다). documents/strategy-1v.md
namespace srf_recycling_ws::recycler {

// 명령 → 분리수거 종류 "can" | "pet" | "paper". 세 가지 말고는 처리하지 않는다 (nullopt).
//   "캔 분리수거해" · "종이류(paper) 분리수거해" · "페트 분리수거해" · 종류 이름만 ("can") 도 받는다.
std::optional<std::string> category_of_command(const std::string& text);
// "처음위치로" (하던 일을 멈추고 출발 자리로) 명령인가
bool is_home_command(const std::string& text);

// 회수통 안쪽 뒷벽 AprilTag 번호 → 그 회수통 종류 (30 can · 31 pet · 32 paper). 모르는 번호면 빈 문자열
std::string category_of_tag(int id);
// 거꾸로: 종류 → 태그 번호. 모르는 종류면 -1
int tag_of_category(const std::string& category);

// 찾은 것 중 고르기: 그 종류(category) 중 bbox 가 가장 큰 것. skip 이 true 를 돌려주는 것은 뺀다.
std::optional<Detection> largest(const std::vector<Detection>& seen, const std::string& category,
                                 const std::function<bool(const Detection&)>& skip = {});
// lock on 중 같은 것을 이어 보기: 그 종류 중 (cx, cy) 에 가장 가까운 것
std::optional<Detection> nearest(const std::vector<Detection>& seen, const std::string& category, double cx, double cy);
// 회수통 고르기: 바라는 종류의 회수통(bin/<category>)을 먼저, 없으면 아무 회수통 중 가장 큰 것
std::optional<Detection> pick_bin(const std::vector<Detection>& seen, const std::string& category,
                                  const std::function<bool(const Detection&)>& skip = {});

// 화면 중심으로 맞추는 관절 변화 (rad). pan = joint1 (+ 왼쪽으로), tilt = joint4 (+ 아래로).
//   bbox 중심이 오른쪽이면 pan < 0, 아래쪽이면 tilt > 0. gain 은 한 번에 얼마나 (0~1).
struct Aim {
  double pan = 0.0;
  double tilt = 0.0;
};
Aim aim_correction(const Detection& target, double hfov_deg, double vfov_deg, double gain);
// bbox 중심이 화면 중심에서 tolerance (0~1, 화면 반 폭 기준) 안인가
bool centered(const Detection& target, double tolerance);

// 그리퍼는 화면 가로로만 벌어진다 → 물체의 긴 쪽이 화면 세로여야 집힌다.
//   가로가 세로의 ratio 배보다 길면 (화면에 가로로 누워 있다) false → 쳐서 돌린다. 서 있는 물체(위에서 보면 원)는 true.
bool upright_in_view(const Detection& target, double ratio = 1.15);

// bbox 안 (조금 넓혀서) 의 태그 번호. 여러 개면 bbox 중심에 가장 가까운 것
std::optional<int> tag_in(const std::vector<Tag>& tags, const std::array<double, 4>& bbox);

}  // namespace srf_recycling_ws::recycler
