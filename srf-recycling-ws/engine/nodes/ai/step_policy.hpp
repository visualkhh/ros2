#pragma once

#include <optional>
#include <string>

#include "srf/util/json.hpp"

// vision task (sort·press) 의 "다음 step 고르기" — VLM 입력 글, VLM 출력 읽기, 규칙 정책.
//   vlm 노드(추론)와 시뮬레이터 데이터 공장(학습 라벨)이 같이 쓴다 → 학습과 추론의 글자가 같다.
//
// observation (vlm 노드가 매 호출 새로 모은다):
//   {"near": 가장 가까운 지도 마커 (0.35 m 안, 없으면 ""),
//    "holding": "can"|"pet"|"paper"|"" (모르면 키 없음 → 이력으로 추정),
//    "objects": [{"category","label","bbox":[0~1000]}]  (규칙 정책만 쓴다: vlm/detect 결과),
//    "bins": {"bin_can": {"capacity": 5, "count"?: 진실값}}}
// 화면 안 지도 마커 맥락 한 줄은 여기 넣지 않는다: vlm 노드(ask)와 학습(vqa.py)이 모든 질문 앞에 똑같이 붙인다.
// history: [{"step": {...}, "ok": bool, "error"?: "..."}]  (지금 task 에서 실행한 step, 오래된 것부터)
namespace srf_recycling_ws::ai {

// 지금 쥔 것: observation.holding 이 있으면 그것, 없으면 이력 (마지막 성공 pick 뒤에 성공 place 가 없으면 그 분류)
std::string holding_of(const srf::Json& history, const srf::Json& observation);
// 바구니 채움 {"bin_can": {"count","capacity"}} — 진실 count 가 없으면 이력 (마지막 성공 press empty 이후 성공 place 수)
srf::Json bins_of(const srf::Json& history, const srf::Json& observation);

// VLM 에 묻는 글 (이미지와 함께, 앞에 마커 맥락 한 줄이 붙는다). 마지막 history 4개만 넣는다.
std::string step_prompt(const srf::Json& task, const srf::Json& history, const srf::Json& observation);
// VLM 답 → step 목록 (검사까지). {"steps":[...]} 또는 [...] 를 받는다. 틀리면 nullopt + error
std::optional<srf::Json> parse_steps(const std::string& answer, std::string& error);

// 모델이 고른 첫 step 이 지금 상태와 모순이면 이유, 아니면 nullopt (쥐고 있는데 pick·wait·다른 바구니 place, 안 쥐고 place 등).
// vlm 노드가 모델 답을 쓰기 전에 걸러 규칙으로 대신하는 데 쓴다.
std::optional<std::string> inconsistent(const srf::Json& first, const srf::Json& history, const srf::Json& observation);

// 규칙 정책: 같은 입력 → 다음 step 목록 (첫 것만 실행된다). 학습 전 대체이자 학습 라벨.
srf::Json rule_steps(const srf::Json& task, const srf::Json& history, const srf::Json& observation);

}  // namespace srf_recycling_ws::ai
