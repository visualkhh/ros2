#include "llm_plan.hpp"

#include "srf/util/json.hpp"
#include "srf/util/strings.hpp"

namespace srf_recycling_ws::llm {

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

std::optional<std::string> ollama_content(std::string_view response) {
  const auto doc = srf::Json::parse(response);
  if (!doc || !(*doc)["message"]["content"].is_string()) return std::nullopt;
  return strip_code_fence((*doc)["message"]["content"].as_string());
}

std::optional<srf::Json> parse_plan(std::string_view content) {
  auto doc = srf::Json::parse(strip_code_fence(content));
  if (!doc || !doc->is_object() || (*doc)["intent"].as_string().empty()) return std::nullopt;
  return doc;
}

}  // namespace srf_recycling_ws::llm
