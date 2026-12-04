#pragma once

#include <array>
#include <cstdint>
#include <atomic>
#include <future>
#include <thread>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/util/json.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf_recycling_ws {

// VLM 층: (task + 이력 + 영상 + 로봇 상태) → 다음 step 목록. 첫 step 만 실행되고, 끝나면 새 영상으로 다시 묻는다.
//   정책 (param step_policy):
//     model = SmolVLM2 sidecar(HTTP, tools/vlm_server.py /query)에 영상 + ai::step_prompt 글을 묻는다.
//             답이 어휘에 맞지 않으면 rule 로 대신한다 (source = rule_fallback).
//     rule  = ai::rule_steps (학습 전 대체이자 학습 라벨). 물체 고르기만 vlm/detect 로.
//   관측(observation)은 노드가 매번 모은다: 가까운 지도 마커(map TF), 쥔 것(시뮬레이터 진실 있을 때), 바구니 채움,
//   화면 안 지도 마커 상자. 센서 원본(라이다·깊이 배열)은 넣지 않는다. 깊이는 pick 의 bbox → 3D 에만 쓴다.
//   모든 질문 앞의 마커 맥락 한 줄(marker_context)은 학습(ml/vlm/vqa.py context_line)과 글자까지 같아야 한다.
// action:  vlm/step   (goal String JSON {"task":{...},"history":[...]} → result String JSON
//                      {"ok","source":"model|rule|rule_fallback","steps":[...],"observation":{...},"answer"?})
//            steps[0] 이 pick 이면 target_xyz (base_link, m) 를 붙인다 (깊이로 못 구하면 없음).
//          vlm/detect (goal String "{}" → result {"objects":[{"category","label","bbox","base_xyz","map_xyz"}],"answer"})
// topic:   vlm/objects (String JSON, 래치) — detect 할 때마다. ai_context 가 모아 LLM 에 주고 viz 가 박스를 그린다.
// service: object_marker/observe 를 async 로 호출해 같은 JSON 을 마커로 반영해 달라고 요청한다 (object_marker 는 토픽을 받지 않는다).
//          vlm/status  (String JSON) — 화면용
// service: vlm/models · vlm/model — sidecar 모델 목록·교체
// param:   step_policy ("rule" | "model"), observe_period (s, 0=끔) — 이 간격으로 스스로 detect
// 깊이로 물체 찾기: VLM bbox 는 위치가 부정확하다 (중심 오차 중앙값 ~12 %, IoU≥0.5 는 6 %) → bbox 가 가리키는 "바닥 위로 솟은 덩어리"를
// 깊이에서 잡아 그 덩어리의 3D 를 쓴다. bbox 는 어느 덩어리인지 고르는 데만 쓴다.
//   depth_mm: 16UC1 깊이 (mm, 0 = 없음). 내부 파라미터 fx fy cx cy 는 깊이 영상 기준.
//   box: 깊이 영상 화소 [x0,y0,x1,y1). base_from_optical: 카메라 광학 좌표 → base_link.
//   floor_z: base_link 에서 바닥 높이 (base_link 가 바닥 위 1 cm → -0.01).
//   radius: 물체 반지름 (보이는 앞면에서 중심까지 더한다: 캔 0.033 · 페트 0.035 · 종이 0.04)
struct DepthCamera {
  double fx = 0.0, fy = 0.0, cx = 0.0, cy = 0.0;
  int width = 0, height = 0;
};
struct FoundObject {
  srf::msgs::Vector3 center;  // base_link (m): x 앞 · z 중심 높이
  int pixels = 0;             // 덩어리 크기 (깊이 화소)
  std::array<int, 4> box{};   // 덩어리 상자 (깊이 화소)
};
struct FindStats {  // 진단용: 왜 못 찾았나
  int window_pixels = 0, valid = 0, solid = 0, blobs = 0, best_inside = 0, best_size = 0;
  double min_z = 1e9, max_z = -1e9;  // 창 안 점들의 base_link 높이 범위
};
std::optional<FoundObject> find_object(const std::vector<std::uint16_t>& depth_mm, const DepthCamera& camera,
                                       const srf::msgs::Transform& base_from_optical, const std::array<int, 4>& box,
                                       double floor_z, double radius, FindStats* stats = nullptr);

// 화면 안 지도 마커 하나 (0~1000 상자)
struct MarkerBox {
  std::string name;
  std::string kind;
  std::array<int, 4> bbox{};
};
// 마커 상자를 카메라로 투영 → 화소 상자 [x0,y0,x1,y1) (simulator/tools/dataset.cpp 와 같은 방법). 화면 밖이면 nullopt
std::optional<std::array<int, 4>> project_marker(const srf::msgs::MapMarker& marker, const srf::msgs::Transform& optical_from_map,
                                                 double fx, double fy, double cx, double cy, int width, int height);
// "Map markers in view: bin_can (drop) [x0,y0,x1,y1]; ..." (이름순) / "Map markers in view: none."
std::string marker_context(std::vector<MarkerBox> boxes);
// 화소 → 0~1000 (0.5 올림, vqa.py norm_box 와 같다)
int norm_coord(double value, double size);

class Vlm final : public srf::Node {
 public:
  struct Camera {
    std::string color_frame = "camera_color_optical_frame";
    std::string depth_topic = "camera/depth/image_rect_raw";
    double color_hfov_deg = 69.0;  // D435 color
    double depth_hfov_deg = 87.0;  // D435 depth (시뮬레이터는 color 와 같은 렌더라 color 화각)
    double depth_vfov_deg = 58.0;
    // true 면 depth 없이 바닥 평면으로 위치를 구한다 (Pi 카메라: bbox 아래 변이 바닥에 닿는 점의 광선 ∩ 바닥)
    bool ground_plane = false;
    double floor_z = -0.010;  // base_link 기준 바닥 높이 (base_link 는 base_footprint 보다 10 mm 위)
    // 검출 상자(bbox)를 카메라별 토픽으로 낸다: 이 카메라 → objects_topic. 다른 카메라(있으면)는 영상만 detect 해서 상자만 낸다
    // (위치·마커는 만들지 않는다 — 마커는 이 카메라 검출로만 만든다).
    // 카메라 방향·화각 토픽(camera/fov, latched) 에 낼 정보. 이 카메라(color_frame·color_hfov_deg)와 다른 카메라(extra_*)
    std::string name = "RealSense";
    double fov_range_m = 1.6;  // 화각을 그리는 거리 (RealSense: VLM 이 깊이로 위치를 믿는 한계, Pi: 바닥 투영 한계)
    std::string extra_name, extra_frame;
    double extra_hfov_deg = 0.0, extra_fov_range_m = 0.0;
    std::string detect_url;  // 물체 검출기 서버 (tools/detect_server.py /detect). 비었거나 실패하면 VLM 서버 /query 에 같은 질문을 한다
    std::string objects_topic = "vlm/rs_objects";
    std::string extra_image_topic;
    std::string extra_objects_topic;
  };

  Vlm(srf::Context& context, std::string url, std::string camera_topic, double timeout_s, Camera camera);
  ~Vlm() override;

  Vlm(const Vlm&) = delete;
  Vlm& operator=(const Vlm&) = delete;

 private:
  srf::msgs::String handle_step(const srf::msgs::String& request);
  srf::msgs::String handle_detect(const srf::msgs::String& request);
  // with_fixtures: 바구니·매트도 찾는다 (두 번째 질문 — 지도 없이 탐사할 때 회수통 위치를 알게). 규칙 정책의 물체 고르기는 끈다
  srf::Json detect(const srf::msgs::Image& image, bool with_fixtures = true);
  std::vector<std::pair<double, double>> scan_points_in_base();
  static bool scan_hit_near(const std::vector<std::pair<double, double>>& points, double x, double y);
  bool in_any_bin(double map_x, double map_y);
  srf::Json fixtures(const srf::msgs::Image& image);
  srf::Json observation(const srf::msgs::Image& image);
  void observe_loop();
  void publish_fov(const std::optional<srf::msgs::Image>& primary, const std::optional<srf::msgs::Image>& extra);  // camera/fov (latched)
  void boxes_loop();  // 두 카메라 영상의 물체 상자를 검출기 서버로 자주 낸다 (화면에 그리는 용도)
  std::optional<srf::msgs::Image> latest_image();
  // detect 질문: 검출기 서버가 먼저 답한다 (문맥과 무관한 영상 → bbox). 못 하면 VLM 서버(ask)로.
  std::optional<std::string> ask_detect(const srf::msgs::Image& image, const std::string& question, std::string& error,
                                        const std::string& context = "");
  void detect_boxes(const srf::msgs::Image& image, const std::string& objects_topic, const std::string& image_topic);  // 위치 없이 상자만 (검출기 서버만 쓴다)
  std::optional<std::string> ask_detector(const srf::msgs::Image& image);  // detect_url 의 검출기 서버. 없거나 실패하면 nullopt
  // sidecar 에 이 영상으로 묻는다 (앞에 마커 맥락 한 줄). 실패면 nullopt + error
  // context: 질문 앞 맥락 한 줄. 비우면 지도 마커로 만든다 (context_for)
  std::optional<std::string> ask(const srf::msgs::Image& image, const std::string& question, std::string& error,
                                 const std::string& context = {});
  // 이 프레임에서 본 지도 마커 맥락 한 줄 (map TF 가 없으면 none)
  std::string context_for(const srf::msgs::Image& image);
  // bbox(0~1000) → base_link 3D. 깊이·TF 가 없으면 nullopt
  bool depth_mm_ok(const srf::msgs::Image& depth) const;
  std::optional<srf::msgs::Vector3> locate_on_ground(const srf::msgs::Image& color, const std::array<double, 4>& bbox, bool half_width);
  // 라이다에 걸리는 큰 것(상자·회수통): bbox 좌우 방향 안의 라이다 점으로 거리를 정한다 (바닥 투영은 카메라가 낮아 멀수록 크게 틀린다)
  std::optional<srf::msgs::Vector3> locate_by_scan(const srf::msgs::Image& color, const std::array<double, 4>& bbox,
                                                   const std::vector<std::pair<double, double>>& points);
  std::optional<srf::msgs::Vector3> locate_depth(const srf::msgs::Image& color, const std::array<double, 4>& bbox, bool blob, bool half_width,
                                                 const std::string& frame, double color_hfov_deg);
  srf::Json wrist_objects();
  srf::Json with_memory(srf::Json objects);
  void aim_wrist(srf::Json& objects);
  std::optional<srf::msgs::Vector3> locate(const srf::msgs::Image& color, const std::array<double, 4>& bbox, bool blob = true,
                                                bool half_width = true);
  void status(const std::string& stage, srf::Json fields);

  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  std::vector<std::unique_ptr<Server>> servers_;
  std::string url_;
  Camera camera_;
  srf::Parameter<std::string> step_policy_;
  srf::Parameter<double> observe_period_;
  std::atomic<int> busy_{0};  // 진행 중인 sidecar 요청 수 (주기 관찰은 비어 있을 때만)
  std::atomic<bool> stop_{false};
  std::thread observe_thread_;
  std::thread boxes_thread_;
  srf::Parameter<double> boxes_period_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::string camera_topic_;
  double timeout_s_ = 60.0;

  std::mutex mutex_;
  srf::msgs::Image image_;
  bool image_seen_ = false;
  srf::msgs::Image extra_image_;  // camera_.extra_image_topic 의 최신 영상
  bool extra_seen_ = false;
  srf::Subscription<srf::msgs::Image> extra_subscription_;
  srf::msgs::Image depth_;
  bool depth_seen_ = false;
  srf::msgs::MapMarkers markers_;
  std::string truth_;  // 시뮬레이터 진실 (recycling/truth) — 있으면 쥔 것·바구니 채움을 여기서

  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::LaserScan> scan_subscription_;
  srf::msgs::LaserScan scan_;  // 가장 최근 스캔 (mutex_ 로 보호). 검출한 물체 가까이에 라이다가 맺혔는지 본다
  bool scan_seen_ = false;
  std::string last_detect_error_;  // ask_detector 가 마지막으로 알린 실패 사유 (같은 사유를 되풀이해 적지 않는다)
  srf::Subscription<srf::msgs::Image> camera_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  srf::Subscription<srf::msgs::String> truth_subscription_;
  std::mutex object_markers_mutex_;
  std::future<void> object_markers_call_;  // object_marker/observe async 호출 (진행 중이면 이번 것은 건너뛴다 — 다음 관찰이 최신이다)
};

}  // namespace srf_recycling_ws
