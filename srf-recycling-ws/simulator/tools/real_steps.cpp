// 실사진 라벨(labeler 의 labels.jsonl) → VLM step 샘플 ("steps") 을 붙인 labels.jsonl.
//   srf_recycling_ws_real_steps --in <split>/labels.jsonl --out <dir>/labels.jsonl [--seed 1]
// 시뮬 데이터 공장(dataset.cpp step_samples)과 같은 규칙 · 같은 함수 (ai::step_prompt / ai::rule_steps) 로 만든다.
// 달라지는 것: 물체는 시뮬 진실값이 아니라 사람이 검수한 박스이고 (can·pet·paper 만, 보이는 것만),
// 지도 마커·위치가 없어서 near 는 work_mat_approach(70%) 또는 없음(30%) 로 가정한다 (바구니 앞 상황은 만들지 않는다).
// 뒤 단계는 ml/vlm/vqa.py 가 그대로 읽는다 (markers=[] → "Map markers in view: none.").
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <random>
#include <string>

#include "nodes/ai/step_policy.hpp"
#include "srf/util/json.hpp"

namespace {

constexpr double kMinRatio = 0.3;  // vqa.py MIN_RATIO · train.py MIN_RATIO 와 같다: 이보다 많이 가려진 것은 안 보인다고 친다

// 0~1000 (엔진 vlm.cpp norm_coord · vqa.py norm_box 와 같다: 0.5 올림)
int norm(double value, double size) { return static_cast<int>(std::floor(value * 1000.0 / size + 0.5)); }

srf::Json step(std::initializer_list<std::pair<const char*, srf::Json>> items) {
  srf::Json out = srf::Json::object();
  for (const auto& [key, value] : items) out[key] = value;
  return out;
}

srf::Json done(srf::Json s, bool ok = true) {
  srf::Json out = srf::Json::object();
  out["step"] = std::move(s);
  out["ok"] = ok;
  return out;
}

const srf::Json kBox = srf::Json::parse("[400,500,450,560]").value();  // 이력에 들어가는 지난 pick 의 bbox (dataset.cpp 와 같다)

srf::Json step_samples(const srf::Json& row, std::mt19937& rng) {
  using srf_recycling_ws::ai::rule_steps;
  using srf_recycling_ws::ai::step_prompt;
  std::uniform_real_distribution<double> u(0.0, 1.0);
  const double width = row["width"].as_double(1.0), height = row["height"].as_double(1.0);
  const char* categories[] = {"can", "pet", "paper"};

  srf::Json objects = srf::Json::array();
  for (const auto& o : row["objects"].as_array()) {
    const std::string category = o["category"].as_string();
    if (category != "can" && category != "pet" && category != "paper") continue;  // 상자·회수통·태그·그립퍼는 집을 대상이 아니다
    if (!o["visible"].as_bool(true) || o["visible_ratio"].as_double(1.0) < kMinRatio) continue;
    const auto& b = o["bbox"].as_array();
    if (b.size() != 4) continue;
    srf::Json item = srf::Json::object();
    item["category"] = category;
    item["bbox"].push(norm(b[0].as_double(), width));
    item["bbox"].push(norm(b[1].as_double(), height));
    item["bbox"].push(norm(b[2].as_double(), width));
    item["bbox"].push(norm(b[3].as_double(), height));
    objects.push(std::move(item));
  }

  srf::Json bins = srf::Json::object();
  const int full_bin = u(rng) < 0.15 ? static_cast<int>(rng() % 3) : -1;
  for (int i = 0; i < 3; ++i) {
    const std::string bin = std::string("bin_") + categories[i];
    bins[bin]["capacity"] = 5;
    bins[bin]["count"] = i == full_bin ? 5 : static_cast<int>(rng() % 5);
  }
  const bool at_mat = u(rng) < 0.7;
  srf::Json observation = srf::Json::object();
  observation["near"] = at_mat ? "work_mat_approach" : "";
  observation["objects"] = objects;
  observation["bins"] = bins;

  const auto sample = [&](const srf::Json& task, const srf::Json& history, const std::string& holding) {
    srf::Json obs = observation;
    obs["holding"] = holding;
    const srf::Json steps = rule_steps(task, history, obs);
    srf::Json answer = srf::Json::object();
    answer["steps"] = steps;
    srf::Json out = srf::Json::object();
    out["question"] = step_prompt(task, history, obs);
    out["answer"] = answer.dump();
    out["expect"] = steps.as_array().at(0)["step"];
    return out;
  };
  srf::Json task = step({{"task", "sort"}, {"target", u(rng) < 0.3 ? "all" : categories[rng() % 3]}});
  if (u(rng) < 0.2) task["where"] = "here";
  const srf::Json to_mat = step({{"step", "navigate"}, {"marker", "work_mat_approach"}});
  srf::Json out = srf::Json::array();
  if (at_mat) {
    // 매트 앞: 고르기 · 다시 보기 · 실패 뒤 다시 · 한 개 넣고 돌아온 뒤
    srf::Json history = srf::Json::array();
    history.push(done(to_mat));
    const double r = u(rng);
    if (r < 0.2) {
      history.push(done(step({{"step", "pick"}, {"category", categories[rng() % 3]}, {"bbox", kBox}}), false));
    } else if (r < 0.35) {
      history.push(done(step({{"step", "wait"}, {"seconds", 0.5}, {"reason", "look_again"}})));
    } else if (r < 0.5) {
      const std::string c = categories[rng() % 3];
      history.push(done(step({{"step", "pick"}, {"category", c}, {"bbox", kBox}})));
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      history.push(done(step({{"step", "place"}, {"bin", "bin_" + c}})));
      history.push(done(to_mat));
    }
    out.push(sample(task, history, ""));
  } else {
    out.push(sample(task, srf::Json::array(), ""));  // 처음: 매트로 (where=here 면 바로 고르기)
  }
  {
    // 상태 구멍 메우기 (dataset.cpp 와 같다): 쥔 직후 · 이동 성공 직후 · 넣은 직후
    const std::string c = categories[rng() % 3];
    srf::Json history = srf::Json::array();
    history.push(done(to_mat));
    history.push(done(step({{"step", "pick"}, {"category", c}, {"bbox", kBox}})));
    const double r = u(rng);
    if (r < 0.5) {
      out.push(sample(task, history, c));
    } else if (r < 0.75) {
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      out.push(sample(task, history, c));
    } else {
      history.push(done(step({{"step", "navigate"}, {"marker", "bin_" + c + "_approach"}})));
      history.push(done(step({{"step", "place"}, {"bin", "bin_" + c}})));
      out.push(sample(task, history, ""));
    }
  }
  return out;
}

}  // namespace

int main(int argc, char** argv) {
  std::string in_path, out_path;
  unsigned seed = 1;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--in" && i + 1 < argc) in_path = argv[++i];
    else if (arg == "--out" && i + 1 < argc) out_path = argv[++i];
    else if (arg == "--seed" && i + 1 < argc) seed = static_cast<unsigned>(std::strtoul(argv[++i], nullptr, 10));
    else { std::cerr << "사용: srf_recycling_ws_real_steps --in labels.jsonl --out labels.jsonl [--seed N]\n"; return 2; }
  }
  if (in_path.empty() || out_path.empty()) { std::cerr << "--in 과 --out 이 필요하다\n"; return 2; }
  std::ifstream in(in_path);
  if (!in) { std::cerr << "열 수 없다: " << in_path << "\n"; return 1; }
  std::ofstream out(out_path);
  if (!out) { std::cerr << "쓸 수 없다: " << out_path << "\n"; return 1; }
  std::mt19937 rng(seed);
  std::string line;
  int rows = 0, samples = 0;
  while (std::getline(in, line)) {
    if (line.empty()) continue;
    auto parsed = srf::Json::parse(line);
    if (!parsed) { std::cerr << "JSON 이 아닌 줄을 건너뜀\n"; continue; }
    srf::Json row = std::move(*parsed);
    row["steps"] = step_samples(row, rng);
    row["markers"] = srf::Json::array();  // 실사진: 지도 마커 정답이 없다 → 맥락은 "none"
    row["scene"] = step({{"type", "real"}});
    samples += static_cast<int>(row["steps"].as_array().size());
    out << row.dump() << "\n";
    ++rows;
  }
  std::printf("[real_steps] %d 장 → step 샘플 %d 개 → %s\n", rows, samples, out_path.c_str());
  return 0;
}
