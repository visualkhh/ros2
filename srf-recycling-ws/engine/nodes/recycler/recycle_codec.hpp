#pragma once

#include <any>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "srf/msgs.hpp"
#include "srf/net/rpc.hpp"
#include "srf/net/rpc_codec.hpp"

namespace srf_recycling_ws {

// action "recycle" (goal·feedback·result 모두 String) 을 네트워크로 주고받는 코덱.
//   srf 의 도메인 액션 코덱 등록 방식 (srf/net/rpc.hpp register_action_codec). 로봇(recycler)과 viz-web 양쪽이 부른다.
inline void register_recycle_action_codec() {
  static std::once_flag once;
  std::call_once(once, [] {
    const auto encode = [](const std::any& value) -> std::vector<std::uint8_t> {
      const auto* text = std::any_cast<srf::msgs::String>(&value);
      if (text == nullptr) return {};
      srf::net::RpcWriter w;
      w.str(text->data);
      return std::move(w.data);
    };
    const auto decode = [](const std::uint8_t* data, std::size_t size) -> std::any {
      srf::net::RpcReader r(data, size);
      srf::msgs::String text{r.str()};
      if (!r.ok()) return {};
      return std::any(std::move(text));
    };
    srf::net::ActionCodec codec;
    codec.name = "recycle";
    codec.encode_goal = encode;
    codec.decode_goal = decode;
    codec.encode_feedback = encode;
    codec.decode_feedback = decode;
    codec.encode_result = encode;
    codec.decode_result = decode;
    srf::net::register_action_codec(std::move(codec));
  });
}

}  // namespace srf_recycling_ws
