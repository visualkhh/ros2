#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace srf_recycling_ws::llm {

// LLM(또는 규칙)이 해석한 할 일 하나.
struct Plan {
  std::string intent;
  double meters = 0.0;
  double degrees = 0.0;
  std::string direction;
  std::string preset;
  std::string question;
  std::string target;
  std::string melody;
  std::string style;
};

// 모델 출력의 ```json … ``` 감싸기를 벗긴다.
std::string strip_code_fence(std::string_view text);
// Ollama /api/chat 응답에서 message.content 를 꺼낸다 (코드 울타리는 벗김).
std::optional<std::string> ollama_content(std::string_view response);
// 모델이 만든 JSON → Plan. intent 가 없거나 JSON 이 아니면 nullopt.
std::optional<Plan> parse_plan(std::string_view content);

}  // namespace srf_recycling_ws::llm
