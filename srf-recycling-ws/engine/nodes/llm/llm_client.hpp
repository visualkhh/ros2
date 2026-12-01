#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace srf_recycling_ws {

struct OllamaReply {
  bool ok = false;
  std::string content;  // message.content (코드 울타리는 벗김)
  std::string model;    // 실제로 답한 모델 (게이트웨이가 고른 것)
  std::string error;
};

// Ollama /api/chat 최소 클라이언트 (PC 의 tools/llm_server.py 게이트웨이). 모델은 게이트웨이가 정한다.
class OllamaClient {
 public:
  OllamaClient(std::string base_url, double timeout_s);

  // format_schema 가 있으면 그 JSON 스키마로 출력을 강제한다. image_b64 는 user 메시지에 붙인다.
  OllamaReply chat(const std::string& system, const std::string& user, const std::string& format_schema,
                   const std::string& image_b64 = {}) const;
  [[nodiscard]] const std::string& base_url() const { return base_url_; }
  [[nodiscard]] double timeout() const { return timeout_s_; }

 private:
  std::string base_url_;
  double timeout_s_ = 30.0;
};

// Ollama /api/chat 응답 → {content, model}. message.content 가 없으면 nullopt
std::optional<OllamaReply> ollama_reply(std::string_view response);
// ```json … ``` 감싸기를 벗긴다
std::string strip_code_fence(std::string_view text);

}  // namespace srf_recycling_ws
