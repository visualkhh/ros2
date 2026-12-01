#include "llm_client.hpp"

#include <utility>

#include "srf/util/http.hpp"
#include "srf/util/json.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws {

std::string strip_code_fence(std::string_view text) {
  std::string view = srf::strings::trim(text);
  if (view.rfind("```", 0) == 0) {
    const std::size_t newline = view.find('\n');
    view = newline == std::string::npos ? std::string{} : view.substr(newline + 1);
    const std::size_t fence = view.rfind("```");
    if (fence != std::string::npos) view = view.substr(0, fence);
    view = srf::strings::trim(view);
  }
  return view;
}

std::optional<OllamaReply> ollama_reply(std::string_view response) {
  const auto doc = srf::Json::parse(response);
  if (!doc || !(*doc)["message"]["content"].is_string()) return std::nullopt;
  OllamaReply reply;
  reply.ok = true;
  reply.content = strip_code_fence((*doc)["message"]["content"].as_string());
  reply.model = (*doc)["model"].as_string();
  return reply;
}

OllamaClient::OllamaClient(std::string base_url, double timeout_s)
    : base_url_(std::move(base_url)), timeout_s_(timeout_s > 0.0 ? timeout_s : 30.0) {
  while (!base_url_.empty() && base_url_.back() == '/') base_url_.pop_back();
}

OllamaReply OllamaClient::chat(const std::string& system, const std::string& user, const std::string& format_schema,
                               const std::string& image_b64) const {
  OllamaReply reply;
  srf::Json request = srf::Json::object();
  request["stream"] = false;
  if (!format_schema.empty()) {
    const auto schema = srf::Json::parse(format_schema);
    if (!schema) {
      reply.error = "format 스키마가 JSON 이 아니다";
      return reply;
    }
    request["format"] = *schema;
  }
  request["options"]["temperature"] = 0;
  request["options"]["num_predict"] = 512;
  srf::Json system_message = srf::Json::object();
  system_message["role"] = "system";
  system_message["content"] = system;
  srf::Json user_message = srf::Json::object();
  user_message["role"] = "user";
  user_message["content"] = user;
  if (!image_b64.empty()) user_message["images"].push(image_b64);
  request["messages"].push(std::move(system_message));
  request["messages"].push(std::move(user_message));
  const srf::http::Response http = srf::http::post_json(base_url_ + "/api/chat", request.dump(), timeout_s_);
  if (!http.ok) {
    reply.error = http.error.empty() ? "http " + std::to_string(http.status) : http.error;
    return reply;
  }
  if (auto parsed = ollama_reply(http.body)) return *parsed;
  reply.error = "Ollama 응답에 message.content 가 없다: " + http.body.substr(0, 200);
  return reply;
}

}  // namespace srf_recycling_ws
