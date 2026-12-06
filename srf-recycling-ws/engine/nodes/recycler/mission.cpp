#include "mission.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <utility>

namespace srf_recycling_ws::recycler {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string lower(std::string text) {
  std::transform(text.begin(), text.end(), text.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
  return text;
}

}  // namespace

std::optional<std::string> category_of_command(const std::string& text) {
  const std::string t = lower(text);
  // 종류 낱말 → 종류. 한 문장에 두 종류가 나오면 (예: "캔이랑 종이") 미션 밖이다.
  static const std::vector<std::pair<std::string, std::vector<std::string>>> kWords = {
      {"can", {"캔", "can", "깡통"}},
      {"pet", {"페트", "페티", "pet", "플라스틱"}},
      {"paper", {"종이", "paper", "우유팩", "종이팩"}},
  };
  std::optional<std::string> found;
  for (const auto& [category, words] : kWords) {
    for (const auto& word : words) {
      if (t.find(word) == std::string::npos) continue;
      if (found && *found != category) return std::nullopt;
      found = category;
      break;
    }
  }
  // 종류 없이 "분리수거해" · "모두/전부/다 분리수거해" → 세 종류 모두 (집은 물체의 종류대로 회수통에 넣는다)
  if (!found && (t.find("분리수거") != std::string::npos || t.find("모두") != std::string::npos || t.find("전부") != std::string::npos ||
                 t.find("all") != std::string::npos)) {
    return std::string("all");
  }
  return found;
}

bool is_home_command(const std::string& text) {
  const std::string t = lower(text);
  // "처음위치로" · "처음 위치로 가" · "원위치" · "출발 자리로" · "복귀" · "home"
  const bool first = t.find("처음") != std::string::npos && (t.find("위치") != std::string::npos || t.find("자리") != std::string::npos);
  return first || t.find("원위치") != std::string::npos || t.find("출발 자리") != std::string::npos || t.find("출발자리") != std::string::npos ||
         t.find("복귀") != std::string::npos || t.find("home") != std::string::npos;
}

std::string category_of_tag(int id) {
  switch (id) {
    case 30: return "can";
    case 31: return "pet";
    case 32: return "paper";
    default: return {};
  }
}

int tag_of_category(const std::string& category) {
  for (int id = 30; id <= 32; ++id) {
    if (category_of_tag(id) == category) return id;
  }
  return -1;
}

std::optional<Detection> largest(const std::vector<Detection>& seen, const std::string& category,
                                 const std::function<bool(const Detection&)>& skip) {
  std::optional<Detection> best;
  for (const auto& d : seen) {
    if (d.category != category || (skip && skip(d))) continue;
    if (!best || d.area() > best->area()) best = d;
  }
  return best;
}

std::optional<Detection> nearest(const std::vector<Detection>& seen, const std::string& category, double cx, double cy) {
  std::optional<Detection> best;
  double best_distance = 1e18;
  for (const auto& d : seen) {
    if (d.category != category) continue;
    const double distance = std::hypot(d.cx() - cx, d.cy() - cy);
    if (distance < best_distance) {
      best_distance = distance;
      best = d;
    }
  }
  return best;
}

std::optional<Detection> pick_bin(const std::vector<Detection>& seen, const std::string& category,
                                  const std::function<bool(const Detection&)>& skip) {
  std::optional<Detection> wanted, any;
  for (const auto& d : seen) {
    if (d.category != "bin" || (skip && skip(d))) continue;
    if (d.label == category && (!wanted || d.area() > wanted->area())) wanted = d;
    if (!any || d.area() > any->area()) any = d;
  }
  return wanted ? wanted : any;
}

Aim aim_correction(const Detection& target, double hfov_deg, double vfov_deg, double gain) {
  // 0~1000 → -1~1 (화면 반 폭 기준). 오른쪽(+x) → 로봇 오른쪽 = joint1 음수, 아래(+y) → 더 숙인다 = joint4 양수
  const double ex = (target.cx() - 500.0) / 500.0;
  const double ey = (target.cy() - 500.0) / 500.0;
  Aim aim;
  aim.pan = -std::atan(ex * std::tan(hfov_deg * kPi / 360.0)) * gain;
  aim.tilt = std::atan(ey * std::tan(vfov_deg * kPi / 360.0)) * gain;
  return aim;
}

bool centered(const Detection& target, double tolerance) {
  return std::abs(target.cx() - 500.0) <= tolerance * 500.0 && std::abs(target.cy() - 500.0) <= tolerance * 500.0;
}

bool upright_in_view(const Detection& target, double ratio) { return target.width() <= target.height() * ratio; }

std::optional<int> tag_in(const std::vector<Tag>& tags, const std::array<double, 4>& bbox) {
  const double pad_x = (bbox[2] - bbox[0]) * 0.15, pad_y = (bbox[3] - bbox[1]) * 0.15;
  const double cx = (bbox[0] + bbox[2]) / 2.0, cy = (bbox[1] + bbox[3]) / 2.0;
  std::optional<int> best;
  double best_distance = 1e18;
  for (const auto& tag : tags) {
    const double x = tag.center[0], y = tag.center[1];
    if (x < bbox[0] - pad_x || x > bbox[2] + pad_x || y < bbox[1] - pad_y || y > bbox[3] + pad_y) continue;
    const double distance = std::hypot(x - cx, y - cy);
    if (distance < best_distance) {
      best_distance = distance;
      best = tag.id;
    }
  }
  return best;
}

}  // namespace srf_recycling_ws::recycler
