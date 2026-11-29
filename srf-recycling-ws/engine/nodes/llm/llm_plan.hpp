#pragma once

#include <optional>
#include <string>
#include <string_view>

#include "srf/util/json.hpp"

namespace srf_recycling_ws::llm {

// 모델 출력의 ```json … ``` 감싸기를 벗긴다.
std::string strip_code_fence(std::string_view text);
// Ollama /api/chat 응답에서 message.content 를 꺼낸다 (코드 울타리는 벗김).
std::optional<std::string> ollama_content(std::string_view response);
// 모델이 만든 JSON → 계획 {"intent": 스킬 이름, 스킬 인자…}. intent 가 없거나 JSON 객체가 아니면 nullopt.
std::optional<srf::Json> parse_plan(std::string_view content);

}  // namespace srf_recycling_ws::llm
