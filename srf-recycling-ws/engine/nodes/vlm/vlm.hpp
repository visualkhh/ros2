#pragma once

#include <array>
#include <atomic>
#include <thread>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf_recycling_ws {

// 최신 카메라 프레임을 SmolVLM2 sidecar(HTTP, tools/vlm_server.py)에 보내 묻는 노드.
// 모든 질문 앞에 맥락 한 줄 (marker_context): 지금 화면 안의 지도 마커(매트·바구니·호출 패널·버튼) 상자.
//   학습(ml/vlm/vqa.py context_line)과 글자까지 같은 형식·같은 계산이어야 한다 (꼭짓점 8 + 중심 2 투영).
// action (goal String JSON → feedback String {"stage":"asking"} → result String): 셋 다 같은 모양
//          vlm/query  (String JSON {"question":"..."}) -> 답 문자열
//          vlm/select (String JSON {"target":"can|pet|paper|all"}) -> String JSON
//            {"decision":"select|hold","reason":"ok|ambiguous|absent",
//             "target":{"category","label","bbox":[0~1000]}, "target_xyz":[x,y,z] (base_link, m), "answer":원출력}
//          vlm/detect (String "{}") -> String JSON {"objects":[{"category","label","bbox","base_xyz","map_xyz"}],"answer"}
//            보이는 물체 전부 (탐사 중 지도 마커). map_xyz 는 map TF 가 있을 때만.
//            깊이로 3D 를 못 찾은 것은 버린다 (화면 밖·허공 bbox = 지어낸 검출일 가능성).
// topic:   vlm/objects (String JSON, 래치) — detect 할 때마다 {"objects":[...]}. ai_context 가 모아 LLM 등에 준다.
// param:   observe_period (s, 0=끔) — 이 간격으로 스스로 detect 해서 "지금 보이는 것"을 늘 새로 둔다.
//            다른 VLM 요청이 진행 중이면 그 회차는 건너뛴다 (sidecar 하나를 나눠 쓴다).
//            학습 때(ml/vlm/vqa.py)와 같은 질문 문장을 쓴다. 3D 는 bbox 안 깊이(가까운 면) + TF.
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
  };

  Vlm(srf::Context& context, std::string url, std::string camera_topic, double timeout_s, Camera camera);
  ~Vlm() override;

  Vlm(const Vlm&) = delete;
  Vlm& operator=(const Vlm&) = delete;

 private:
  srf::msgs::String handle_query(const srf::msgs::String& request);
  srf::msgs::String handle_select(const srf::msgs::String& request);
  srf::msgs::String handle_detect(const srf::msgs::String& request);
  srf::msgs::String handle_models(const srf::msgs::String& request);
  srf::msgs::String handle_model(const srf::msgs::String& request);
  void observe_loop();
  // sidecar 에 묻는다. 실패면 nullopt + error
  std::optional<std::string> ask(const std::string& question, srf::msgs::Image& image, std::string& error);
  // 이 프레임에서 본 지도 마커 맥락 한 줄 (map TF 가 없으면 none)
  std::string context_for(const srf::msgs::Image& image);
  // bbox(0~1000) → base_link 3D. 깊이·TF 가 없으면 nullopt
  std::optional<srf::msgs::Vector3> locate(const srf::msgs::Image& color, const std::array<double, 4>& bbox);

  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  std::vector<std::unique_ptr<Server>> servers_;
  std::string url_;
  Camera camera_;
  srf::Parameter<double> observe_period_;
  std::atomic<int> busy_{0};  // 진행 중인 VLM 요청 수
  std::atomic<bool> stop_{false};
  std::thread observe_thread_;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::mutex depth_mutex_;
  srf::msgs::Image depth_;
  bool depth_seen_ = false;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  std::string camera_topic_;
  double timeout_s_ = 60.0;

  std::mutex image_mutex_;
  srf::msgs::Image image_;
  bool image_seen_ = false;

  std::mutex markers_mutex_;
  srf::msgs::MapMarkers markers_;

  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::Image> camera_subscription_;
};

}  // namespace srf_recycling_ws
