#pragma once

#include <string>

#include "srf/util/json.hpp"

namespace srf_recycling_ws {

// robot_context(AiContextNode 가 5Hz 로 모으는 JSON) → 시스템 프롬프트에 넣을 글.
// LLM·VLM·VLA 가 같이 쓰는 "로봇이 지금 아는 것" — 지어내지 말고 이 안에서만 답하게 하려고 숫자·이름을 그대로 넣는다.
//   로봇 (치수·자세·속도), 지도 (이름·크기·SLAM 모드), 아는 장소 (지도 마커 전부 + 속성), 구역,
//   TF (프레임 트리·카메라·손끝), 센서 (라이다·카메라·깊이), 팔·바퀴·배터리, AI 서버,
//   카메라로 본 물체 (VLM: 종류·bbox·base/map 좌표·몇 초 전), 지금 작업 (계획 단계와 상태), 지금 시각, 스케줄
// 각 노드는 이 뒤에 자기 것만 더 붙인다 (llm: 스킬·srf 그래프).
std::string context_prompt(const srf::Json& context);

}  // namespace srf_recycling_ws
