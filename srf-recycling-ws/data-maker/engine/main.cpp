// data-maker 엔진: engine 라이브러리의 run_engine을 data-maker 프로필로 시작한다.
// 노드 선택은 EngineOptions/--profile/--disable 로 결정된다.
#include "run.hpp"

int main(int argc, char** argv) { return srf_recycling_ws::run_engine(argc, argv, "data-maker"); }
