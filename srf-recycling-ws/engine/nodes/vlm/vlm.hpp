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
// topic:   vlm/objects (String JSON, 래치) — detect 할 때마다. ai_context 가 모아 LLM 에 준다.
//          vlm/status  (String JSON) — 화면용
// service: vlm/models · vlm/model — sidecar 모델 목록·교체
// param:   step_policy ("rule" | "model"), observe_period (s, 0=끔) — 이 간격으로 스스로 detect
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
  srf::msgs::String handle_step(const srf::msgs::String& request);
  srf::msgs::String handle_detect(const srf::msgs::String& request);
  srf::Json detect(const srf::msgs::Image& image);
  srf::Json observation(const srf::msgs::Image& image);
  void observe_loop();
  std::optional<srf::msgs::Image> latest_image();
  // sidecar 에 이 영상으로 묻는다 (앞에 마커 맥락 한 줄). 실패면 nullopt + error
  std::optional<std::string> ask(const srf::msgs::Image& image, const std::string& question, std::string& error);
  // 이 프레임에서 본 지도 마커 맥락 한 줄 (map TF 가 없으면 none)
  std::string context_for(const srf::msgs::Image& image);
  // bbox(0~1000) → base_link 3D. 깊이·TF 가 없으면 nullopt
  std::optional<srf::msgs::Vector3> locate(const srf::msgs::Image& color, const std::array<double, 4>& bbox);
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
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  std::string camera_topic_;
  double timeout_s_ = 60.0;

  std::mutex mutex_;
  srf::msgs::Image image_;
  bool image_seen_ = false;
  srf::msgs::Image depth_;
  bool depth_seen_ = false;
  srf::msgs::MapMarkers markers_;
  std::string truth_;  // 시뮬레이터 진실 (recycling/truth) — 있으면 쥔 것·바구니 채움을 여기서

  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::Image> camera_subscription_;
  srf::Subscription<srf::msgs::Image> depth_subscription_;
  srf::Subscription<srf::msgs::String> truth_subscription_;
};

}  // namespace srf_recycling_ws
