#include "llm_client.hpp"

#include <string>
#include <utility>

#include "srf/util/http.hpp"
#include "srf/util/json.hpp"

#include "llm_plan.hpp"

namespace srf_recycling_ws {

OllamaClient::OllamaClient(std::string base_url, std::string model, double timeout_s)
    : base_url_(std::move(base_url)),
      model_(std::move(model)),
      timeout_s_(timeout_s > 0.0 ? timeout_s : 10.0) {}

OllamaReply OllamaClient::chat(const std::string& system, const std::string& user,
                               const std::string& format_schema,
                               const std::string& image_b64) const {
  OllamaReply reply;
  const auto schema = srf::Json::parse(format_schema);
  if (!format_schema.empty() && !schema) {
    reply.error = "format 스키마가 JSON 이 아니다";
    return reply;
  }
  srf::Json system_message = srf::Json::object();
  system_message["role"] = "system";
  system_message["content"] = system;
  srf::Json user_message = srf::Json::object();
  user_message["role"] = "user";
  user_message["content"] = user;
  if (!image_b64.empty()) {
    user_message["images"].push(image_b64);
  }
  srf::Json request = srf::Json::object();
  request["model"] = model_;
  request["stream"] = false;
  if (schema) request["format"] = *schema;
  request["options"]["temperature"] = 0;
  request["options"]["num_predict"] = 320;  // sequence 여러 단계도 잘리지 않게
  request["messages"].push(std::move(system_message));
  request["messages"].push(std::move(user_message));
  const std::string body = request.dump();
  std::string url = base_url_;
  while (!url.empty() && url.back() == '/') {
    url.pop_back();
  }
  url += "/api/chat";
  const srf::http::Response http = srf::http::post_json(url, body, timeout_s_);
  reply.http_status = http.status;
  if (!http.ok) {
    reply.error = http.error;
    return reply;
  }
  auto content = llm::ollama_content(http.body);
  if (!content) {
    reply.error = "Ollama 응답에 message.content가 없다: " + http.body.substr(0, 200);
    return reply;
  }
  reply.ok = true;
  reply.content = std::move(*content);
  return reply;
}

}  // namespace srf_recycling_ws
