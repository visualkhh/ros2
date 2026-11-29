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

std::optional<Plan> parse_plan(std::string_view content) {
  const auto doc = srf::Json::parse(strip_code_fence(content));
  if (!doc || (*doc)["intent"].as_string().empty()) return std::nullopt;
  const srf::Json& j = *doc;
  Plan plan;
  plan.intent = j["intent"].as_string();
  plan.meters = j["meters"].as_double();
  plan.degrees = j["degrees"].as_double();
  plan.direction = j["direction"].as_string();
  plan.preset = j["preset"].as_string();
  plan.question = j["question"].as_string();
  plan.target = j["target"].as_string();
  plan.melody = j["melody"].as_string();
  plan.style = j["style"].as_string();
  return plan;
}

}  // namespace srf_recycling_ws::llm
