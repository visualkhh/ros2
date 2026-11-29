#pragma once

#include <memory>
#include <mutex>
#include <string>

#include "srf/action.hpp"
#include "srf/msgs.hpp"
#include "srf/node.hpp"
#include "srf/util/json.hpp"

#include "llm_client.hpp"

namespace srf_recycling_ws {

// 사람 말 → 할 일 하나 (coordinator 스킬 + 인자). 해석만 하고 실행하지 않는다 (실행은 coordinator).
//   규칙 없이 LLM(Ollama, PC 의 tools/llm_server.py 게이트웨이)만으로 해석한다. 매 요청마다 시스템 프롬프트를 새로 만든다:
//     · coordinator 가 내는 스킬 목록 (coordinator/skills, 래치) — 이름·인자·설명·예시. JSON 스키마의 intent 후보도 이것
//     · 로봇이 지금 아는 것 (robot_context → context_prompt, VLM·VLA 와 공통):
//       로봇 치수·자세, 지도, 아는 장소(지도 마커 전부), 구역, 카메라로 본 물체(VLM), 지금 작업, TF, 센서, AI 서버
//     · 지금 떠 있는 노드·토픽·서비스·액션 (llm 만)
//   카메라 영상도 같이 준다 (include_image).
// action: llm/parse (goal String 문장 → feedback String {"stage":"thinking"} →
//                    result String JSON {"ok","source":"llm","model","plan":{...}} | {"ok":false,"error"})
//   취소하면 결과를 버린다 (Ollama HTTP 는 끝까지 기다리지만 coordinator 는 바로 다음으로 간다).
// action: llm/ask (goal String 질문 → result String JSON {"ok":true,"answer":"..."} | {"ok":false,"error"})
//   카메라 프레임을 그대로 넣고 자유롭게 답한다 (JSON 스키마 없음). 물체 선택/bbox 는 vlm/select·detect 가 맡는다.
class Llm final : public srf::Node {
 public:
  Llm(srf::Context& context, std::string url, std::string model, double timeout_s,
      std::string camera_topic = "camera/color/image_raw", bool include_image = true);
  ~Llm() override;

  Llm(const Llm&) = delete;
  Llm& operator=(const Llm&) = delete;

  // 문장 하나를 해석한다 (서비스와 시험이 같이 쓴다).
  [[nodiscard]] std::string parse(const std::string& text);
  // 카메라 프레임 + 질문 → 자유 답변 (JSON {"ok":true,"answer":...} 문자열).
  [[nodiscard]] std::string answer_question(const std::string& question);
  // 지금 상태로 만든 시스템 프롬프트·스키마 (시험·디버그용)
  [[nodiscard]] std::string system_prompt();
  [[nodiscard]] srf::Json schema();

 private:
  using Server = srf::ActionServer<srf::msgs::String, srf::msgs::String, srf::msgs::String>;
  std::unique_ptr<OllamaClient> client_;
  std::unique_ptr<Server> server_;
  std::unique_ptr<Server> ask_server_;
  std::string model_;
  std::string camera_topic_;
  bool include_image_ = true;
  std::mutex mutex_;
  std::string robot_context_;
  srf::Json skills_ = srf::Json::array();
  srf::msgs::Image image_;
  bool image_seen_ = false;
  srf::Subscription<srf::msgs::String> context_subscription_;
  srf::Subscription<srf::msgs::String> skills_subscription_;
  srf::Subscription<srf::msgs::Image> image_subscription_;
};

}  // namespace srf_recycling_ws
