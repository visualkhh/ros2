#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "gripper_mask.hpp"
#include "srf/msgs.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws::detector {

// 검출기 서버 (tools/detect_server.py POST /detect) 의 답 하나. 좌표는 영상 기준 0~1000.
struct Detection {
  std::string category;  // can | pet | paper | bin | tag | obstacle
  std::string label;     // coca_cola_250ml … · bin 이면 그 회수통 종류 (can|pet|paper)
  std::array<double, 4> bbox{};  // x0 y0 x1 y1
  // object_detector 가 채운다 (깊이가 있으면): 지금 base_link 위치 · 긴 축 · 실제 크기
  int track = 0;
  std::optional<srf::msgs::Vector3> base;
  double axis_yaw = 0.0;    // 물품: 바닥 위 긴 축 방향 (base_link, rad) — 깊이 덩어리에서
  double elongation = 1.0;  // 긴 축/짧은 축 (서 있는 원기둥 ~1, 누운 캔 ~2 이상)
  // 검출기가 낸 화면 속 긴 축 방향 (도, 화면 x 축에서 아래로 +) 과 그 확신 (0~1) — 누운 물품. 없으면 nullopt
  std::optional<double> image_angle_deg;
  double image_angle_confidence = 0.0;
  std::array<double, 2> size{};
  std::vector<std::array<double, 2>> polygon;  // 윤곽 (yolo-seg) 0~1000 — object_detector 가 raw 의 px 를 영상 크기로 바꿔 채운다
  srf::Json raw;      // 검출기 서버가 낸 물체 그대로 (polygon · score · 앞으로 늘 필드) — seen 에 다 싣는다 (사용자 2026-12-10: "모든 건 다 들어가야지")
  bool detected = false;  // 마지막 영상에서 검출됨 (아니면 움직인 만큼 예측한 상자)
  [[nodiscard]] double width() const { return bbox[2] - bbox[0]; }
  [[nodiscard]] double height() const { return bbox[3] - bbox[1]; }
  [[nodiscard]] double area() const { return width() * height(); }
  [[nodiscard]] double cx() const { return (bbox[0] + bbox[2]) / 2.0; }
  [[nodiscard]] double cy() const { return (bbox[1] + bbox[3]) / 2.0; }
};

// AprilTag tag36h11 (회수통 안쪽 뒷벽). 좌표 0~1000.
struct Tag {
  int id = -1;
  std::array<double, 2> center{};
  std::array<double, 4> bbox{};
  // 검출기가 AprilTag 자세를 풀어 준 것 (카메라 광학 좌표: +z 앞): 태그 가운데 · 면 법선 (카메라 쪽을 향한다)
  std::optional<std::array<double, 3>> position, normal;
};

struct Seen {
  std::vector<Detection> objects;
  std::vector<Tag> tags;
  // 검출기가 요청에 실린 것을 그대로 돌려준 것: 영상을 찍은 때의 odom ← base_link (없으면 nullopt)
  std::optional<srf::msgs::Transform> odom_from_base;
  double stamp = 0.0;  // 같은 영상의 시각
};

// POST /detect 본문 (영상 한 장)
// odom_from_base: 영상 찍은 때의 몸 자세 — 검출기가 답에 그대로 실어 돌려준다 (주기가 안 맞아도 그때 자세로 보정)
struct DetectRequest {
  std::string content_type;  // multipart/form-data; boundary=…
  std::string body;
};
// 영상은 바이트 그대로 (base64 로 부풀리지 않는다): 부분 "info" (JSON: encoding·width·height·meta) + "image" (원본 바이트)
// hfov_deg·tag_size (검은 테두리 한 변, m) 를 주면 검출기가 태그 자세도 푼다
DetectRequest detect_request(const srf::msgs::Image& image, const std::optional<srf::msgs::Transform>& odom_from_base = std::nullopt,
                             double hfov_deg = 0.0, double tag_size = 0.0, const srf::Json* meta = nullptr);
// /detect 답 → Seen. 형식이 틀리면 nullopt + error
std::optional<Seen> parse_detect_reply(const std::string& body, std::string& error);

// ---- 깊이 → 3D ----
// 깊이에서 물체 찾기: 검출기 bbox 가 가리키는 "바닥 위로 솟은 덩어리"를 깊이에서 잡아 그 덩어리의 3D 를 쓴다.
//   depth_mm: 16UC1 깊이 (mm, 0 = 없음). 내부 파라미터 fx fy cx cy 는 깊이 영상 기준.
//   box: 깊이 영상 화소 [x0,y0,x1,y1). base_from_optical: 카메라 광학 좌표 → base_link.
//   floor_z: base_link 에서 바닥 높이 (base_link 가 바닥 위 1 cm → -0.01).
//   radius: 물체 반지름 (보이는 앞면에서 중심까지 더한다)
struct DepthCamera {
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  int width = 0, height = 0;
};
struct FoundObject {
  srf::msgs::Vector3 center;  // base_link (m): x 앞 · z 중심 높이
  int pixels = 0;             // 덩어리 크기 (깊이 화소)
  std::array<int, 4> box{};   // 덩어리 상자 (깊이 화소)
  // 바닥 위 발자국(보이는 점들의 xy)의 긴 축: 방향(base_link yaw, rad, -90~90°)과 길쭉함(긴 축/짧은 축 표준편차 비)
  double axis_yaw = 0.0;
  double elongation = 1.0;
  std::array<double, 2> footprint{};  // 발자국 짧은 축 · 긴 축 길이 (m, 고른 직사각형으로 보고 √(12·분산))
  double height = 0.0;                // 바닥 위 윗면 높이 (m)
  std::vector<srf::msgs::Vector3> points;  // 덩어리의 점들 (base_link, 솎은 것) — 여러 장을 지도에 모아 형태를 다시 잴 때 (find_shapes 만 채운다)
};
struct FindStats {  // 진단용: 왜 못 찾았나
  int window_pixels = 0, valid = 0, solid = 0, blobs = 0, best_inside = 0, best_size = 0;
  double min_z = 1e9, max_z = -1e9;  // 창 안 점들의 base_link 높이 범위
};
std::optional<FoundObject> find_object(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera,
                                       const srf::msgs::Transform& base_from_optical, const std::array<int, 4>& box,
                                       double floor_z, double radius, FindStats* stats = nullptr,
                                       double top_z = 1e9,  // 이보다 높은 점은 뺀다 (그리퍼 끝 — 손목 카메라에 비친 자기 그리퍼)
                                       double max_height = 0.25);  // 바닥 위 이 높이까지가 덩어리 (물품 25 cm · 회수통 0.30 · 박스 0.45)


// 깊이만으로: 전체 영상에서 바닥 위로 솟은 덩어리를 전부 (검출기 없이). min_pixels 보다 작은 덩어리는 잡음. 자리는 보이는 면 (반지름 0)
std::vector<FoundObject> find_shapes(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera, const srf::msgs::Transform& base_from_optical,
                                     double floor_z, double top_z = 1e9, double max_height = 0.45, int min_pixels = 40,
                                     const std::array<double, 3>& body = {0, 0, 0});  // body = {x_min, x_max, |y|} base_link — 그 안의 점은 뺀다 (x_max <= x_min 이면 끔)

// 카메라 화각 (컬러·깊이) — 실기 pak D435 640x360 공장 보정값 (rs2 get_intrinsics 2026-12-14, 시뮬 d435_depth.hpp 도 같은 값으로 그린다).
// shortcut: 중심점은 화면 가운데로 본다 (실기 color 는 +5.5 px · 0.7° 어긋남) — 대상 좌우 몇 mm 가 문제가 되면 cx · cy 를 더한다
struct CameraModel {
  double color_hfov_deg = 70.36;
  double depth_hfov_deg = 89.90;
  double depth_vfov_deg = 58.63;
};

// 컬러 영상 + 같은 순간의 깊이 영상 (16UC1). base_from_camera: 카메라 광학 좌표 → base_link
struct Frame {
  srf::msgs::Image color;
  srf::msgs::Image depth;
  srf::msgs::Transform base_from_camera;
  CameraModel model;
  // depth 센서 (왼쪽 IR) 자세: RGB 와 15 mm 떨어져 있다. 없으면 base_from_camera (같은 자리로 본다)
  std::optional<srf::msgs::Transform> base_from_depth;
  double gripper_z = 1e9;  // 그 영상 시각의 그리퍼 끝 높이 (base_link) — 깊이 덩어리에서 이보다 높은 점(그리퍼 자신)은 뺀다
  // 찍은 때 TF 묶음 (보낼 때 찍어 두고 검출 요청 meta 로도 보낸다, 사용자 2026-12-10) — 답이 늦게 와도 마커 · 노란 + 는 이것으로
  std::optional<srf::msgs::Transform> map_from_base;
  std::optional<srf::msgs::Vector3> tcp;  // base_link ← end_effector_link
};

// 바닥의 물체: bbox(0~1000) → 깊이 덩어리 중심 (base_link). 못 잡으면 bbox 안 가까운 면(20 백분위) + 반지름
std::optional<srf::msgs::Vector3> locate_object(const Frame& frame, const std::array<double, 4>& bbox, double radius);
// 같지만 깊이 덩어리를 잡았으면 긴 축 방향·길쭉함까지 (못 잡으면 중심만, elongation 1)
// max_height: 덩어리로 보는 바닥 위 높이 한계 (큰 물체는 키운다). radius 0 이면 보이는 면 (앞면) 의 자리
// stats: 깊이 창 진단 (덩어리를 못 잡았을 때 창에 바닥이 보였나 — object_detector 가 빈 자리 증거로)
std::optional<FoundObject> locate_shape(const Frame& frame, const std::array<double, 4>& bbox, double radius, double max_height = 0.25, FindStats* stats = nullptr);
// find_shapes 를 한 장 (Frame) 에: 깊이만 쓴다 (그리퍼 끝보다 높은 점은 뺀다)
// mask: depth 영상 좌표 (0~1000) 다각형 (GripperMask::depth_at) — 그 안의 깊이 화소는 쓰지 않는다 (손목 카메라에 비친 그리퍼)
std::vector<FoundObject> locate_shapes(const Frame& frame, double max_height = 0.45, int min_pixels = 40, const std::vector<Polygon>& mask = {},
                                       const std::array<double, 3>& body = {0, 0, 0});
// 깊이 한 장 가공 (depth_processor 가 쓴다 — camera/depth/image_rect_raw/process, 사용자 2026-12-14):
//   원본 깊이 → 거르기 (그리퍼 마스크 · 로봇 몸 영역 · 범위 밖) → 걸러진 깊이로 바닥 평면 맞춤 (floor_fit) → 컬러에 맞춰 정렬 (컬러 크기 · 컬러 화각).
//   base_from_color: 고친 컬러 카메라 자세 (맞추지 않으면 frame.base_from_camera 그대로) — 정렬된 깊이 화소는 이 자세 · 컬러 화각으로 3D 가 된다
struct ProcessedDepth {
  std::vector<std::uint16_t> mm;  // 컬러 크기 (cw x ch), 0 = 없음
  int width = 0, height = 0;
  srf::msgs::Transform base_from_color;
  bool fitted = false;               // 바닥 맞춤을 했다
  double angle_deg = 0.0, dz_m = 0.0;  // 고친 각 · 높이
};
std::optional<ProcessedDepth> process_depth(const Frame& frame, const std::vector<Polygon>& mask, const std::array<double, 3>& body, bool floor_fit,
                                            double max_range_m = 3.0);
// 바닥 평면 맞춤 (실기): 모델 바닥 ±6 cm 의 깊이 점으로 RANSAC 평면 → 그 평면이 z = floor_z 가 되게 고친 base_from_optical.
//   실기 카메라 각 · 롤이 모델과 1 ~ 1.4° 달라 화면 한쪽 바닥이 2 ~ 3 cm 떠 물체로 잡혔다 (사용자 2026-12-14).
//   바닥 점이 모자라거나 (200 점 · 절반) 고칠 각이 5° · 높이 4 cm 넘으면 nullopt (모델 그대로)
std::optional<srf::msgs::Transform> fit_floor(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera, const srf::msgs::Transform& base_from_optical,
                                              double floor_z, const std::array<double, 3>& body = {0, 0, 0});
// bbox 안 한 점(0~1000)의 3D: 그 둘레 깊이의 percentile (0~1). 회수통처럼 큰 것의 앞면·윗면에 쓴다.
std::optional<srf::msgs::Vector3> locate_point(const Frame& frame, const std::array<double, 4>& bbox, double percentile);
// base_link 의 점 → 컬러 영상 좌표 (0~1000). 카메라 뒤면 nullopt (화면 밖이어도 값은 준다: 0~1000 밖)
std::optional<std::array<double, 2>> project(const Frame& frame, const srf::msgs::Vector3& base_point);
// base_link 의 점 → 깊이 영상 좌표 (0~1000, 깊이 카메라 내부 파라미터 · 깊이 광학 프레임). 카메라 뒤면 nullopt (영상 밖이어도 값은 준다)
std::optional<std::array<double, 2>> project_depth(const Frame& frame, const srf::msgs::Vector3& base_point);
// base_link 의 center 둘레 radius 안에 든 깊이 점 수 (그리퍼 마스크 안 = 손가락 자신은 뺀다) — 손끝 사이에 쥔 것이 있나
int points_near(const Frame& frame, const std::vector<Polygon>& mask, const srf::msgs::Vector3& center, double radius);
// base_link 점들 (형태 마커에 모은 점) 마다: 지금 깊이 영상이 그 점 뒤까지 비어 보이면 (그 자리 깊이가 점보다 margin_m 넘게 멀다) true —
//   물체가 움직여 떠난 칸을 지우는 데 쓴다. 영상 밖 · 깊이 없음 (0) · 앞이 가려진 점은 false (모른다)
std::vector<bool> seen_through(const Frame& frame, const std::vector<srf::msgs::Vector3>& base_points, double margin_m);
// 영상 점(0~1000) 의 시선이 base_link 높이 height 평면과 만나는 점 — 바운딩 박스 아래 끝 = 물체가 바닥에 닿는 가장 가까운 점
std::optional<srf::msgs::Vector3> floor_point(const Frame& frame, double u, double v, double height = 0.0);
// bbox 의 가로·세로 실제 길이 (m): 거리 z 에서 화소 → m
std::array<double, 2> metric_size(const Frame& frame, const std::array<double, 4>& bbox, double distance);

}  // namespace srf_recycling_ws::detector