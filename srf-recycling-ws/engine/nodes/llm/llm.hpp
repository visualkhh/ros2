#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"
#include "srf/util/json.hpp"

#include "llm_client.hpp"

namespace srf_recycling_ws {

// 사람 말 → 할 일 하나 (coordinator 스킬 + 인자). 해석만 하고 실행하지 않는다 (실행은 coordinator).
//   규칙 없이 LLM(Ollama, PC 의 tools/llm_server.py 게이트웨이)만으로 해석한다. 매 요청마다 시스템 프롬프트를 새로 만든다:
//     · coordinator 가 내는 스킬 목록 (coordinator/skills, 래치) — 이름·인자·설명·예시. JSON 스키마의 intent 후보도 이것
//     · 지도 마커 (map_markers) — 장소 이름·종류·위치 ("주방으로 가" 의 주방)
//     · TF — 로봇 자세(map, 없으면 odom)와 프레임 트리
//     · 로봇 상태 (robot_context) — 라이다·팔·배터리·카메라·AI 서버 상태
//     · 지금 떠 있는 노드·토픽·서비스·액션
//   카메라 영상도 같이 준다 (include_image).
// service: llm/parse (String 문장 -> String JSON {"ok","source":"llm","model","plan":{"intent",...}} | {"ok":false,"error"})
class Llm final : public srf::Node {
 public:
  Llm(srf::Context& context, std::string url, std::string model, double timeout_s,
      std::string camera_topic = "camera/color/image_raw", bool include_image = true);
  ~Llm() override;

  Llm(const Llm&) = delete;
  Llm& operator=(const Llm&) = delete;

  // 문장 하나를 해석한다 (서비스와 시험이 같이 쓴다).
  [[nodiscard]] std::string parse(const std::string& text);
  // 지금 상태로 만든 시스템 프롬프트·스키마 (시험·디버그용)
  [[nodiscard]] std::string system_prompt();
  [[nodiscard]] srf::Json schema();

 private:
  std::unique_ptr<OllamaClient> client_;
  std::string model_;
  std::string camera_topic_;
  bool include_image_ = true;
  std::mutex mutex_;
  std::string robot_context_;
  srf::Json skills_ = srf::Json::array();
  srf::msgs::MapMarkers markers_;
  srf::msgs::Image image_;
  bool image_seen_ = false;
  srf::Buffer tf_buffer_;
  std::unique_ptr<srf::TransformListener> tf_listener_;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::String> skills_subscription_;
  srf::Subscription<srf::msgs::MapMarkers> markers_subscription_;
  srf::Subscription<srf::msgs::Image> image_subscription_;
};

}  // namespace srf_recycling_ws
