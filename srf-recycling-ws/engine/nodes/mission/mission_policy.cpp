#include "nodes/mission/mission_policy.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <functional>
#include <stdexcept>

#include "srf/util/yaml.hpp"

namespace srf_recycling_ws {

namespace {

const srf::Json kNull;

// "a.b.c" 로 찾는다. 없으면 null
const srf::Json& at_path(const srf::Json& j, const std::string& path, bool schema) {
  const srf::Json* cur = &j;
  std::size_t from = 0;
  for (;;) {
    const auto dot = path.find('.', from);
    const std::string key = path.substr(from, dot == std::string::npos ? std::string::npos : dot - from);
    if (schema) cur = &(*cur)["properties"];
    if (!cur->is_object() || !cur->contains(key)) return kNull;
    cur = &(*cur)[key];
    if (dot == std::string::npos) return *cur;
    from = dot + 1;
  }
}

srf::Json to_json(double v) { return v; }
srf::Json to_json(int v) { return v; }
srf::Json to_json(bool v) { return v; }
srf::Json to_json(const std::string& v) { return v; }
template <class C>
srf::Json to_json(const C& list) {
  auto a = srf::Json::array();
  for (const auto& v : list) a.push(to_json(v));
  return a;
}

bool numbers(const srf::Json& j, std::size_t n_or_0) {
  if (!j.is_array() || (n_or_0 != 0 && j.as_array().size() != n_or_0)) return false;
  return std::all_of(j.as_array().begin(), j.as_array().end(), [](const srf::Json& v) { return v.is_number(); });
}

// 형이 맞으면 넣고 "" , 아니면 무엇이 틀렸는지
std::string assign(double& out, const srf::Json& j) { return j.is_number() ? (out = j.as_double(), "") : "숫자여야 한다"; }
std::string assign(int& out, const srf::Json& j) {
  if (!j.is_number() || j.as_double() != std::floor(j.as_double())) return "정수여야 한다";
  return out = static_cast<int>(j.as_int()), "";
}
std::string assign(bool& out, const srf::Json& j) { return j.is_bool() ? (out = j.as_bool(), "") : "true/false 여야 한다"; }
std::string assign(std::string& out, const srf::Json& j) { return j.is_string() ? (out = j.as_string(), "") : "문자열이어야 한다"; }
std::string assign(std::vector<double>& out, const srf::Json& j) {
  if (!numbers(j, 0)) return "숫자 목록이어야 한다";
  out.clear();
  for (const auto& v : j.as_array()) out.push_back(v.as_double());
  return "";
}
std::string assign(std::array<double, 4>& out, const srf::Json& j) {
  if (!numbers(j, 4)) return "숫자 4 개 목록이어야 한다";
  for (std::size_t i = 0; i < 4; ++i) out[i] = j.as_array()[i].as_double();
  return "";
}
std::string assign(Table& out, const srf::Json& j) {
  if (!j.is_array()) return "목록의 목록이어야 한다";
  Table t;
  for (const auto& row : j.as_array()) {
    if (!numbers(row, 0)) return "목록의 목록 (숫자) 이어야 한다";
    t.emplace_back();
    for (const auto& v : row.as_array()) t.back().push_back(v.as_double());
  }
  return out = std::move(t), "";
}

// 숫자 (목록이면 원소마다) 가 schema 의 minimum · maximum 안인가
std::string in_range(const srf::Json& value, const srf::Json& rule) {
  if (value.is_array()) {
    for (const auto& v : value.as_array())
      if (auto e = in_range(v, rule); !e.empty()) return e;
    return "";
  }
  if (!value.is_number()) return "";
  const double v = value.as_double();
  if (rule["minimum"].is_number() && v < rule["minimum"].as_double()) return "최솟값 " + rule["minimum"].dump() + " 보다 작다";
  if (rule["maximum"].is_number() && v > rule["maximum"].as_double()) return "최댓값 " + rule["maximum"].dump() + " 보다 크다";
  return "";
}

// 값 파일의 잎 (객체가 아닌 값) 경로를 모은다
void leaves(const srf::Json& j, const std::string& prefix, std::vector<std::string>& out) {
  for (const auto& [k, v] : j.as_object()) {
    const std::string path = prefix.empty() ? k : prefix + "." + k;
    if (v.is_object()) leaves(v, path, out);
    else out.push_back(path);
  }
}

bool safe_name(const std::string& name) {
  return !name.empty() && name.size() < 64 && std::all_of(name.begin(), name.end(), [](unsigned char c) { return std::isalnum(c) || c == '-' || c == '_' || c == '.'; }) &&
         name.find("..") == std::string::npos;
}

// name 을 extends 를 따라 읽어 합친다 (부모 → 자식). stack 은 돌고 도는 extends 를 막는다
srf::Json load_chain(const std::string& dir, const std::string& name, std::vector<std::string>& stack, std::vector<std::string>& chain) {
  if (!safe_name(name)) throw std::runtime_error("정책 이름 \"" + name + "\" — 영문 · 숫자 · - _ . 만");
  if (std::find(stack.begin(), stack.end(), name) != stack.end()) throw std::runtime_error("extends 가 돌고 돈다: " + name);
  if (stack.size() >= 8) throw std::runtime_error("extends 가 8 단보다 깊다");
  const srf::Json file = srf::yaml::load((std::filesystem::path(dir) / (name + ".yaml")).string());
  if (!file.is_object()) throw std::runtime_error(name + ".yaml 이 맵이 아니다");
  stack.push_back(name);
  srf::Json merged = srf::Json::object();
  const auto& ext = file["extends"];
  std::vector<std::string> parents;
  if (ext.is_string()) parents.push_back(ext.as_string());
  else if (ext.is_array()) for (const auto& p : ext.as_array()) parents.push_back(p.as_string());
  else if (!ext.is_null()) throw std::runtime_error(name + ".yaml extends 는 이름 또는 이름 목록");
  for (const auto& p : parents) merged = merge_policy(merged, load_chain(dir, p, stack, chain));
  srf::Json own = srf::Json::object();
  for (const auto& [k, v] : file.as_object())
    if (k != "extends") own[k] = v;
  stack.pop_back();
  chain.push_back(name);
  return merge_policy(merged, own);
}

}  // namespace

srf::Json merge_policy(const srf::Json& base, const srf::Json& over) {
  if (!base.is_object() || !over.is_object()) return over;
  srf::Json out = base;
  for (const auto& [k, v] : over.as_object()) out[k] = out.contains(k) ? merge_policy(out[k], v) : v;
  return out;
}

PolicyLoad load_mission_policy(const std::string& dir, const std::string& name) {
  PolicyLoad r;
  std::vector<std::string> stack;
  const srf::Json values = load_chain(dir, name, stack, r.chain);
  const srf::Json schema = srf::yaml::load((std::filesystem::path(dir) / "schema.yaml").string());
  r.policy.name = values["name"].as_string(name);
  const MissionPolicy defaults;
  std::vector<std::string> known{"name"};
  visit_policy(r.policy, [&](const char* path, auto& field) {
    known.emplace_back(path);
    const auto& rule = at_path(schema, path, true);
    if (rule.is_null()) r.warnings.push_back(std::string(path) + ": schema.yaml 에 없다");
    const auto& v = at_path(values, path, false);
    if (v.is_null()) return;
    auto before = field;
    std::string why = assign(field, v);
    if (why.empty() && !rule.is_null()) why = in_range(v, rule);
    if (!why.empty()) {
      field = before;
      r.warnings.push_back(std::string(path) + " = " + v.dump() + ": " + why + " → 기본값 " + to_json(field).dump());
    }
  });
  std::vector<std::string> paths;
  leaves(values, "", paths);
  for (const auto& p : paths)
    if (std::find(known.begin(), known.end(), p) == known.end()) r.warnings.push_back(p + ": 모르는 키 (오타?) — 안 쓴다");
  // 기본값과 다른 값 (로그용)
  std::vector<std::pair<std::string, std::string>> base_dump;
  visit_policy(const_cast<MissionPolicy&>(defaults), [&](const char* path, auto& field) { base_dump.emplace_back(path, to_json(field).dump()); });
  std::size_t i = 0;
  visit_policy(r.policy, [&](const char* path, auto& field) {
    if (const auto now = to_json(field).dump(); now != base_dump[i++].second) r.changed.push_back(std::string(path) + "=" + now);
  });
  return r;
}

std::pair<MissionPolicy, std::vector<std::string>> policy_from_schema(const std::string& dir) {
  const srf::Json schema = srf::yaml::load((std::filesystem::path(dir) / "schema.yaml").string());
  MissionPolicy p;
  std::vector<std::string> problems;
  visit_policy(p, [&](const char* path, auto& field) {
    const auto& rule = at_path(schema, path, true);
    if (rule.is_null()) return problems.push_back(std::string(path) + ": schema 에 없다");
    if (!rule.contains("default")) return problems.push_back(std::string(path) + ": default 가 없다");
    const auto code = to_json(field).dump();
    if (const auto why = assign(field, rule["default"]); !why.empty()) return problems.push_back(std::string(path) + ": default " + why);
    if (to_json(field).dump() != code) problems.push_back(std::string(path) + ": schema default " + to_json(field).dump() + " ≠ 코드 " + code);
  });
  return {p, problems};
}

}  // namespace srf_recycling_ws
