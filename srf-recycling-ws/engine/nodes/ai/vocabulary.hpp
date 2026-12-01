#pragma once

#include <optional>
#include <set>
#include <string>

#include "srf/util/json.hpp"

// LLM · VLM · VLA 가 고를 수 있는 것 (어휘)과 검사. 노드·시험·시뮬레이터 데이터 공장이 같이 쓴다.
//   task = LLM 출력 하나  {"task": 이름, ...인자}
//   step = VLM 출력 하나  {"step": 이름, ...인자}
// 어휘 표 하나가 프롬프트(설명·예시), 출력 스키마, 검사를 모두 만든다 → 셋이 어긋나지 않는다.
namespace srf_recycling_ws::ai {

// [{"name","kind":"vision"|"direct","description","args":{이름:{"type","enum"?,"description","required"?}},
//   "examples":[{"say","tasks":[...]}]}]
//   vision = VLM 이 step 을 만든다 (sort, press). direct = coordinator 가 바로 실행한다.
const srf::Json& task_vocabulary();
// [{"name","description","args":{...}}]
const srf::Json& step_vocabulary();

// 어휘 표에서 이름으로 (없으면 nullptr)
const srf::Json* find_task(const std::string& name);
const srf::Json* find_step(const std::string& name);

// 어휘 밖 이름 · 필수 인자 빠짐 · enum 밖 값 · 타입 틀림이면 이유 (사람이 읽는 글), 맞으면 nullopt
std::optional<std::string> check_task(const srf::Json& task);
std::optional<std::string> check_step(const srf::Json& step);

// task 가 쓰는 자원: base(바퀴) · arm(팔) · speaker(부저) · map(지도 파일). 같은 자원을 쓰는 일은 동시에 못 한다 → 무관한 일만 병렬이 된다.
//   이동·VLA 는 팔 자세도 쥔다 (팔이 라이다 앞을 가린다 — 이동 중에 팔을 움직이면 안 된다). stop 은 전부, 모르는 이름도 전부 (안전한 쪽).
//   reply · schedule_* 는 자원이 없다 (물리 동작이 아니다).
std::set<std::string> resources(const srf::Json& task);
bool conflicts(const std::set<std::string>& a, const std::set<std::string>& b);

// {"task":"sort","target":"can"} → "sort target=can" (화면·이력·프롬프트에 같은 모양으로)
std::string describe(const srf::Json& item);

// step → VLA 지시문. VLA 학습 데이터(simulator/tools/vla_demos.cpp)와 글자까지 같아야 한다.
//   pick can → "pick up the can", place bin_can → "put the can in the can bin", press supply → "press the supply button"
std::string vla_instruction(const srf::Json& step);

// 분류 이름 → 사람 말 (can → "can", pet → "PET bottle", paper → "paper")
std::string category_word(const std::string& category);

}  // namespace srf_recycling_ws::ai
