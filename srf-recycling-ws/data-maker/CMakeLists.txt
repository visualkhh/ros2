find_package(Qt6 6.4 QUIET COMPONENTS Core Gui Widgets)
if(NOT Qt6_FOUND)
  message(STATUS "data-maker: Qt6 Widgets 를 찾지 못해 건너뛴다")
  return()
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

add_executable(srf_recycling_ws_data_maker
  main.cpp
  data_maker.cpp
  data_maker.hpp
  main_window.cpp
  main_window.hpp
)

target_link_libraries(srf_recycling_ws_data_maker
  PRIVATE
    srf::core
    Qt6::Core
    Qt6::Gui
    Qt6::Widgets
)

target_compile_options(srf_recycling_ws_data_maker PRIVATE -Wall -Wextra -Wpedantic)

# 다른 실행기들과 같이 빌드 루트에 둔다 (./build-mac/srf_recycling_ws_data_maker).
set_target_properties(srf_recycling_ws_data_maker PROPERTIES
  RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}")
