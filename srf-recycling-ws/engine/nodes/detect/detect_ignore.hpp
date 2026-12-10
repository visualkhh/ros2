#pragma once
// 검출 거르기 — 카메라마다 한 파일: artifacts/configs/calibration/detect/<real|sim>_<realsense|picam>_ignore.json (다시 학습하지 않고 헛 검출을 줄인다)
//   클래스 = 모델 classes.json 의 "종류/이름" (예 "pet/monster_ball_soda_220ml"). 찾는 순서: 그 클래스 → 종류 전체 ("pet") → default (min · max 같다)
#include <map>
#include <string>

#include "srf/util/json.hpp"

namespace srf_recycling_ws::detector {

struct IgnoreRule {
  double min_area = 0.0;  // 상자 넓이 (화면 1000×1000 기준) 가 이보다 작으면 버린다, 0 = 끔
  double max_area = 0.0;  // 이보다 크면 버린다 (손목 화면을 덮는 헛 상자), 0 = 끔
  bool enabled = true;    // false = 이 클래스는 받지 않는다 (늘 버린다)
};

struct DetectIgnore {
  double mask_cover = 0.6;  // 그리퍼 무시 마스크가 상자를 이만큼 넘게 덮으면 버린다 (손목 RealSense 만 마스크가 있다)
  IgnoreRule fallback;
  std::map<std::string, IgnoreRule> classes;

  static DetectIgnore parse(const srf::Json& json) {
    const auto read = [](const srf::Json& j, IgnoreRule r) {  // 빠진 값은 r (default) 그대로
      if (j.contains("min_box_area")) r.min_area = j["min_box_area"].as_double();
      if (j.contains("max_box_area")) r.max_area = j["max_box_area"].as_double();
      if (j.contains("enabled")) r.enabled = j["enabled"].as_bool(true);
      return r;
    };
    DetectIgnore d;
    d.mask_cover = json["gripper_mask_cover"].as_double(0.6);
    d.fallback = read(json["default"], {});
    if (json["classes"].is_object())
      for (const auto& [name, rule] : json["classes"].as_object()) d.classes[name] = read(rule, d.fallback);
    return d;
  }
  const IgnoreRule& rule(const std::string& category, const std::string& label) const {
    if (const auto it = classes.find(category + "/" + label); it != classes.end()) return it->second;
    if (const auto it = classes.find(category); it != classes.end()) return it->second;
    return fallback;
  }
  bool drop(const std::string& category, const std::string& label, double area) const {
    const auto& r = rule(category, label);
    return !r.enabled || area < r.min_area || (r.max_area > 0 && area > r.max_area);
  }
};

}  // namespace srf_recycling_ws::detector
