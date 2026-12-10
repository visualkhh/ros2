#pragma once
// VLA 서버 (tools/vla_server.py POST /act/<run>/<step>) 와 주고받는 꼴 — 엔진 vla_pilot 과 시뮬 vla_demos --policy (닫힌 루프 평가) 가 같이 쓴다 (헤더만)
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/util/json.hpp"

namespace srf_recycling_ws {

using VlaAction = std::array<double, 8>;  // v, w, j1, j2, j3, j4, grip, done

// 서버 요청 (multipart: info JSON + realsense · pi · depth 영상 그대로 — jpeg · rgb8 · 16UC1 은 서버가 푼다). pi 가 nullptr 이면 (pick) 그 부분을 뺀다
struct VlaRequest {
  std::string content_type, body;
};
namespace vla_detail {
inline srf::Json image_info(const srf::msgs::Image& image) {
  srf::Json info = srf::Json::object();
  info["encoding"] = image.encoding;
  info["width"] = static_cast<std::int64_t>(image.width);
  info["height"] = static_cast<std::int64_t>(image.height);
  return info;
}
}  // namespace vla_detail

inline VlaRequest vla_request(const std::string& task, const std::vector<double>& state, const srf::msgs::Image& realsense, const srf::msgs::Image* pi,
                              const srf::msgs::Image& depth) {
  srf::Json info = srf::Json::object();
  info["task"] = task;
  auto s = srf::Json::array();
  for (const double v : state) s.push(v);
  info["state"] = s;
  info["realsense"] = vla_detail::image_info(realsense);
  if (pi != nullptr) info["pi"] = vla_detail::image_info(*pi);
  info["depth"] = vla_detail::image_info(depth);
  const std::string boundary = "srfvla5e1b77";
  VlaRequest request;
  request.content_type = "multipart/form-data; boundary=" + boundary;
  const auto part = [&](const std::string& name, const std::string& type) {
    request.body += "--" + boundary + "\r\nContent-Disposition: form-data; name=\"" + name + "\"\r\nContent-Type: " + type + "\r\n\r\n";
  };
  part("info", "application/json");
  request.body += info.dump() + "\r\n";
  for (const auto& [name, image] : {std::pair<const char*, const srf::msgs::Image*>{"realsense", &realsense}, {"pi", pi}, {"depth", &depth}}) {
    if (image == nullptr) continue;
    part(name, "application/octet-stream");
    request.body.append(reinterpret_cast<const char*>(image->data.data()), image->data.size());
    request.body += "\r\n";
  }
  request.body += "--" + boundary + "--\r\n";
  return request;
}

// pick 꼴 state 9 (to_lerobot FORMATS["pick"]): joints = 위치 5 · 전류 5 (joint1~4, gripper), offset 을 뺀 (학습 팔 기준) 관절 4 · 그리퍼 · 그리퍼 전류 · 대상 xyz
inline std::vector<double> vla_pick_state(const std::array<double, 10>& joints, const std::array<double, 4>& offset, const std::array<double, 3>& target) {
  std::vector<double> s(joints.begin(), joints.begin() + 5);
  for (std::size_t i = 0; i < 4; ++i) s[i] -= offset[i];  // VLA 는 학습한 팔 기준으로 본다
  s.push_back(joints[9]);  // 그리퍼 전류
  s.insert(s.end(), target.begin(), target.end());
  return s;
}

// 모델 꼴 ("pick" | "v10" | "" 모름): 서버 /health (server_health) 의 loaded[] 에서 그 모델 (tools/vla_server.py), 없으면 맨 위 format (옛 serve_smolvla — 모델 하나)
inline std::string vla_model_format(const srf::Json& health, const std::string& model) {
  if (health["loaded"].is_array())
    for (const auto& m : health["loaded"].as_array())
      if (m["name"].as_string() == model) return m["format"].as_string();
  return health["format"].as_string();
}

// 서버 답 {"actions": [[8 개 v, w, j1~4, grip, done] 또는 6 개 (pick: j1~4, grip, done → v · w 0)], …]} → 행동 묶음. 틀리면 nullopt 와 error
inline std::optional<std::vector<VlaAction>> parse_vla_reply(const std::string& body, std::string& error) {
  const auto json = srf::Json::parse(body);
  if (!json || !json->is_object()) return error = "답이 JSON 이 아니다", std::nullopt;
  if ((*json)["error"].is_string()) return error = (*json)["error"].as_string(), std::nullopt;
  const auto& rows = (*json)["actions"];
  if (!rows.is_array() || rows.as_array().empty()) return error = "actions 가 없다", std::nullopt;
  std::vector<VlaAction> out;
  for (const auto& row : rows.as_array()) {
    const std::size_t n = row.is_array() ? row.as_array().size() : 0;
    if (n != 8 && n != 6) return error = "행동은 8 개 (v10) 또는 6 개 (pick) 씩이어야 한다", std::nullopt;
    VlaAction a{};
    for (std::size_t i = 0; i < n; ++i) {
      if (!row.as_array()[i].is_number()) return error = "행동 값이 숫자가 아니다", std::nullopt;
      a[i + 8 - n] = row.as_array()[i].as_double();  // pick 6 개는 v · w (0) 뒤로
    }
    out.push_back(a);
  }
  return out;
}

}  // namespace srf_recycling_ws
