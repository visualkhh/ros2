#pragma once
// 검출 거르기 — 카메라마다 한 파일: artifacts/configs/detector/<real|sim>_realsense_ignore.json (다시 학습하지 않고 헛 검출을 줄인다)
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

// 깊이만으로 잡는 형태 감지 (object_detector shape_loop) 의 거르기 — "depth" 항목
struct DepthIgnore {
  bool gripper_mask = true;   // 그리퍼 무시 마스크 (*_gripper_ignore_mask.json) 안의 깊이 화소는 쓰지 않는다 — 손목 카메라에 비친 자기 그리퍼
  double wall_ratio = 0.5;    // 덩어리 점의 이 비율 넘게 벽 (지도의 막힌 · 모르는 칸에서 wall_margin_m 안) 이면 버린다 (0 = 안 거른다)
  double wall_margin_m = 0.05;  // 벽으로 보는 거리 — 벽의 보이는 면은 빈 칸 쪽 경계에 있어 칸 안만 보면 놓친다
  // 로봇 몸체 (base_link, m): x_min < x < x_max 이고 |y| < y_abs 안의 점은 높이와 상관없이 쓰지 않는다 (자기 몸 · 접은 팔 · 그리퍼). 기존 검출의 "로봇 몸 위" 와 같은 값
  double body_x_min = -0.217, body_x_max = 0.09, body_y_abs = 0.16;
  double max_footprint = 0.5; // 발자국 긴 변이 이보다 길면 버린다 (m, 벽 · 큰 가구) — 0 = 안 거른다
  double max_height = 0.45;   // 바닥 위 이 높이까지가 덩어리 (m)
  int min_pixels = 40;        // 이보다 작은 덩어리는 잡음 (깊이 화소)
  // 마커로 낼 것 (장마다 조각을 모아 합친 뒤): 긴 변 · 높이가 이보다 작거나 본 장 수가 이보다 적으면 내지 않는다 (속에서는 계속 모은다 — 커지면 낸다)
  //   실기 카펫 바닥이 1~3 cm 떠 보여 (몸 기울기) 자잘한 마커가 지도에 가득했다 (사용자 2026-12-14). 0 = 안 거른다
  double min_footprint = 0.0, min_height = 0.0;
  double max_marker_height = 0.0;  // 0 = 안 본다. 모은 마커 높이가 이보다 크면 안 낸다 (벽 · 회수통 · 의자 다리 — max_height 는 장마다 점을 자르는 높이라 벽도 그 높이로 나왔다)  // 낼 때는 max_footprint (긴 변) 도 다시 본다 — 합쳐 커진 것
  bool keepout = true;  // 물품만 한 마커 둘레에 keepout 구역 (길 계획이 돌아간다) — false = 안 깐다 (밀고 지나가도 된다, 실기 2026-12-14)
  bool merge_overlap = true;
  bool floor_fit = false;    // 장마다 깊이로 바닥 평면을 맞춰 카메라 자세를 고친다 (detector::fit_floor) — 실기 바닥 잡음 (사용자 2026-12-14)
  bool require_yolo = false;  // YOLO 검출이 한 번이라도 그 마커 바닥 상자에 겹쳐야 마커로 낸다 (바닥 잡음 · 벽 조각 거르기, 사용자 2026-12-14) — YOLO 가 놓친 진짜 물체도 안 나온다  // 겹친 마커를 하나로 합친다 (상자가 겹치거나 모은 점이 3 칸 넘게 겹치고 높이가 두 배 안) — false = 따로 둔다
  int min_seen = 1;
};

struct DetectIgnore {
  DepthIgnore depth;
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
  // 파일 하나 (카메라마다): "rgb" = 컬러 영상 검출 상자 거르기 (parse) · "depth" = 깊이만으로 잡는 형태 감지 거르기
  static DetectIgnore from_file(const srf::Json& file) {
    DetectIgnore d = parse(file["rgb"]);
    if (const auto& j = file["depth"]; j.is_object()) {
      d.depth.gripper_mask = j["gripper_mask"].as_bool(d.depth.gripper_mask);
      d.depth.wall_ratio = j["wall_ratio"].as_double(d.depth.wall_ratio);
      d.depth.wall_margin_m = j["wall_margin_m"].as_double(d.depth.wall_margin_m);
      if (const auto& b = j["body"]; b.is_object()) {
        d.depth.body_x_min = b["x_min"].as_double(d.depth.body_x_min);
        d.depth.body_x_max = b["x_max"].as_double(d.depth.body_x_max);
        d.depth.body_y_abs = b["y_abs"].as_double(d.depth.body_y_abs);
      }
      d.depth.max_footprint = j["max_footprint_m"].as_double(d.depth.max_footprint);
      d.depth.max_height = j["max_height_m"].as_double(d.depth.max_height);
      d.depth.min_pixels = static_cast<int>(j["min_pixels"].as_int(d.depth.min_pixels));
      d.depth.min_footprint = j["min_footprint_m"].as_double(d.depth.min_footprint);
      d.depth.min_height = j["min_height_m"].as_double(d.depth.min_height);
      d.depth.min_seen = static_cast<int>(j["min_seen"].as_int(d.depth.min_seen));
      d.depth.merge_overlap = j["merge_overlap"].as_bool(d.depth.merge_overlap);
      d.depth.keepout = j["keepout"].as_bool(d.depth.keepout);
      d.depth.require_yolo = j["require_yolo"].as_bool(d.depth.require_yolo);
      d.depth.floor_fit = j["floor_fit"].as_bool(d.depth.floor_fit);
      d.depth.max_marker_height = j["max_marker_height_m"].as_double(d.depth.max_marker_height);
    }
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
