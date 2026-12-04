#pragma once

#include <string>

namespace srf_recycling_ws {

// 엔진 실행기. default_profile 은 "full" 또는 "data-maker".
//   --profile full|data-maker
//   --disable name[,name...]   (lidar, map, nav2, moveit, llm, vlm, vla, ...)
//   --enable  name[,name...]   (disable 보다 나중에 적용)
int run_engine(int argc, char** argv, const std::string& default_profile = "full");

}  // namespace srf_recycling_ws
