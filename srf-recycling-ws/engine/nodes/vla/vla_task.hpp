#pragma once

#include <string>

// VLA 지시문: 대상 종류 → 문장. 학습 시범 (simulator/tools/vla_demos.cpp, episodes.jsonl instruction → LeRobot task) 과
// 엔진 (mission_manager → vla_pilot goal task) 이 이 표 하나를 쓴다 — 글자가 하나라도 다르면 모델이 본 적 없는 지시문이다.
namespace srf_recycling_ws {

// category: "can" | "pet" | "paper" (검출 · 시뮬 category_name). 모르는 종류는 그 이름 그대로
inline std::string vla_pick_task(const std::string& category) {
  if (category == "can") return "pick up the can";
  if (category == "pet") return "pick up the plastic bottle";
  if (category == "paper") return "pick up the paper box";
  return "pick up the " + category;
}

}  // namespace srf_recycling_ws
