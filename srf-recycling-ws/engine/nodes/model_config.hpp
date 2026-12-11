#pragma once
// 쓸 AI 모델 — artifacts/configs/ml/model.json: {"detector": {"model": "sim_v3"}, "vla": {"model": "<run>/<step>", "url": "http://<서버>/act"}}
//   vla.url: viz VLA 패널에서 고른 서버 — 있으면 정책 파일의 pick.vla.url 대신 쓴다 (다시 켜도 그 서버, 사용자 2026-12-11)
//   노드가 켜질 때 읽고, viz 에서 고르면 (service object_detector/model · vla_pilot/model) 노드가 여기를 고친다 → 다시 켜도 그 모델.
//   위치: SRF_RECYCLING_WS_CONFIG_DIR (기본 artifacts/configs)
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>

#include "srf/util/env.hpp"
#include "srf/util/json.hpp"

#ifndef SRF_RECYCLING_WS_CONFIG_DIR
#define SRF_RECYCLING_WS_CONFIG_DIR "artifacts/configs"
#endif

namespace srf_recycling_ws {

inline std::filesystem::path model_config_path() {
  return std::filesystem::path(srf::env::get("SRF_RECYCLING_WS_CONFIG_DIR", SRF_RECYCLING_WS_CONFIG_DIR)) / "ml" / "model.json";
}

inline std::mutex& model_config_mutex() {
  static std::mutex m;
  return m;
}

inline srf::Json read_model_config_unlocked() {
  std::ifstream in(model_config_path());
  std::stringstream text;
  text << in.rdbuf();
  auto j = srf::Json::parse(text.str()).value_or(srf::Json::object());
  return j.is_object() ? j : srf::Json::object();
}

// key ("detector" · "vla") 의 field ("model" · "url") — 없으면 ""
inline std::string configured_value(const std::string& key, const std::string& field) {
  std::lock_guard<std::mutex> lock(model_config_mutex());
  const srf::Json j = read_model_config_unlocked();
  return j[key][field].as_string();
}
inline std::string configured_model(const std::string& key) { return configured_value(key, "model"); }

// key 의 field 를 바꿔 쓴다 (다른 값은 그대로). 임시 파일에 쓰고 바꿔 끼워 반쯤 쓴 파일이 남지 않게
inline bool set_configured_value(const std::string& key, const std::string& field, const std::string& value, std::string& error) {
  std::lock_guard<std::mutex> lock(model_config_mutex());
  srf::Json j = read_model_config_unlocked();
  if (!j[key].is_object()) j[key] = srf::Json::object();
  j[key][field] = value;
  const auto path = model_config_path();
  const auto tmp = path.string() + ".tmp";
  std::error_code ec;
  std::filesystem::create_directories(path.parent_path(), ec);
  {
    std::ofstream out(tmp);
    out << j.dump() << "\n";
    if (!out) return error = "못 썼다: " + tmp, false;
  }
  std::filesystem::rename(tmp, path, ec);
  if (ec) return error = "못 바꿨다: " + path.string() + " (" + ec.message() + ")", false;
  return true;
}
inline bool set_configured_model(const std::string& key, const std::string& name, std::string& error) { return set_configured_value(key, "model", name, error); }

}  // namespace srf_recycling_ws
