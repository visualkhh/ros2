#pragma once

#include <array>
#include <string>
#include <utility>
#include <vector>

// 손목 RealSense 에 비친 그리퍼 자리 — 검출 무시 영역 (ignore mask).
//   카메라가 link5 에 붙어 있어 화면 속 그리퍼는 그리퍼 벌림 하나로만 바뀐다. 실기에서 벌림마다 재 둔 다각형
//   (artifacts/configs/detector/real_realsense_gripper_ignore_mask.json, tools/gripper-mask/) 중 지금 벌림에 가장 가까운 것을 쓴다.
//   사용자 2026-12-09: 그리퍼를 종이팩 · 박스로 불렀다 — 이 안에 대부분 든 검출은 버린다.
namespace srf_recycling_ws::detector {

using Polygon = std::vector<std::array<double, 2>>;  // 영상 좌표 0~1000 (bbox 와 같다)

class GripperMask {
 public:
  GripperMask() = default;
  explicit GripperMask(const std::string& path);  // 없거나 못 읽으면 빈 것 (거르지 않는다)
  [[nodiscard]] bool empty() const { return masks_.empty(); }
  // grip: gripper_left_joint (m). 가장 가까운 측정. rgb = 컬러 영상 좌표 (검출 상자용) · depth = depth 영상 좌표 (깊이 화소용, 화각이 달라 따로 둔다)
  [[nodiscard]] const std::vector<Polygon>& at(double grip) const;
  [[nodiscard]] const std::vector<Polygon>& depth_at(double grip) const;

 private:
  struct Entry {
    double grip = 0.0;
    std::vector<Polygon> rgb, depth;
  };
  std::vector<Entry> masks_;
  const Entry* nearest(double grip) const;
};

// 상자 (0~1000) 가 다각형들에 덮인 비율 (0~1, 12 x 12 격자 표본). 다각형은 오목해도 된다
// shape (물체 윤곽, yolo-seg) 를 주면 상자 안에서도 윤곽 안 표본만 센다 — 상자만 그리퍼에 걸친 옆 물체를 버리지 않게
double covered(const std::array<double, 4>& bbox, const std::vector<Polygon>& polygons, const Polygon& shape = {});

}  // namespace srf_recycling_ws::detector
