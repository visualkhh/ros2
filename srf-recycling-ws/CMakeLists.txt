cmake_minimum_required(VERSION 3.25)
project(srf_recycling_ws VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# srf core는 프레임워크/노드만 빌드한다 (sim/viz/Qt 없음).
set(SRF_BUILD_TESTS OFF)
set(SRF_BUILD_BENCH OFF)
set(SRF_BUILD_VIZ OFF)
set(SRF_BUILD_EXAMPLES OFF)
add_subdirectory(../srf/engine engine_build)

# 실기 D435 물체 검출. OpenCV가 없으면 GraspDetectorNode는 no-op으로 빌드된다.
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs)

set(SRF_RECYCLING_WS_REAL_SOURCES
  engine/main.cpp
  engine/run.cpp
  engine/engine.cpp
  engine/nodes/robot_status/robot_status.cpp
  engine/nodes/llm/llm.cpp
  engine/nodes/coordinator/coordinator.cpp
  engine/nodes/prompt_input/prompt_input.cpp
  engine/nodes/llm/llm_client.cpp
  engine/nodes/coordinator/coordinator_tasks.cpp
  engine/nodes/coordinator/coordinator_steps.cpp
  engine/nodes/ai/vocabulary.cpp
  engine/nodes/ai/step_policy.cpp
  engine/nodes/vla/vla.cpp
  engine/nodes/vlm/vlm.cpp
  engine/nodes/pick_place/pick_place_node.cpp
  engine/nodes/nav_behavior/nav_behavior_node.cpp
  engine/nodes/grasp_detector/grasp_detector_node.cpp
  engine/nodes/ai_context/ai_context_node.cpp
  engine/nodes/object_marker/object_marker.cpp
  engine/nodes/scan_object_filter/scan_object_filter.cpp
  engine/nodes/ai_context/ai_prompt.cpp
  engine/controls/opencr/opencr_control.cpp
  engine/hardwares/lds03/lds03_device.cpp
  engine/sensors/lds03/lds03_sensor.cpp
  engine/sensors/opencr/opencr_imu.cpp
  engine/sensors/realsense/realsense_sensor.cpp
  engine/hardwares/picamera/pi_camera.cpp
  engine/sensors/picamera/pi_camera_sensor.cpp
  engine/hardwares/opencr/opencr_protocol.cpp
  engine/hardwares/opencr/opencr_serial.cpp
  engine/hardwares/serial.cpp
)

# RealSense D435: librealsense2 + libjpeg가 있을 때만 Hardware/Sensor를 포함한다.
# 없으면 srf_recycling_ws_real은 카메라 없이 빌드되고 --no-camera와 같은 상태가 된다.
# ROS 경로를 하드코딩하지 않는다. standalone prefix는 SRF_RECYCLING_WS_REALSENSE_ROOT,
# CMAKE_PREFIX_PATH, PKG_CONFIG_PATH 중 하나로 지정한다.
option(SRF_RECYCLING_WS_BUILD_REALSENSE "Build RealSense D435 hardware/sensor" ON)
set(SRF_RECYCLING_WS_REALSENSE_ROOT "" CACHE PATH
    "librealsense2 install prefix (optional; CMake/pkg-config가 찾지 못할 때)")
set(SRF_RECYCLING_WS_REALSENSE_FOUND OFF)
if(SRF_RECYCLING_WS_BUILD_REALSENSE)
  if(SRF_RECYCLING_WS_REALSENSE_ROOT)
    list(PREPEND CMAKE_PREFIX_PATH "${SRF_RECYCLING_WS_REALSENSE_ROOT}")
    set(ENV{PKG_CONFIG_PATH}
        "${SRF_RECYCLING_WS_REALSENSE_ROOT}/lib/pkgconfig:${SRF_RECYCLING_WS_REALSENSE_ROOT}/lib/aarch64-linux-gnu/pkgconfig:$ENV{PKG_CONFIG_PATH}")
  endif()
  find_package(realsense2 QUIET)
  if(NOT realsense2_FOUND)
    find_package(PkgConfig QUIET)
    if(PkgConfig_FOUND)
      pkg_check_modules(SRF_RECYCLING_WS_RS2 QUIET IMPORTED_TARGET realsense2)
    endif()
  endif()
  if(realsense2_FOUND OR SRF_RECYCLING_WS_RS2_FOUND)
    find_package(JPEG QUIET)
    if(JPEG_FOUND)
      list(APPEND SRF_RECYCLING_WS_REAL_SOURCES
        engine/hardwares/realsense/realsense_device.cpp
        engine/hardwares/realsense/frame_encode.cpp)
      set(SRF_RECYCLING_WS_REALSENSE_FOUND ON)
      message(STATUS "srf_recycling_ws: RealSense D435 활성 (librealsense2 + libjpeg)")
    else()
      message(STATUS "srf_recycling_ws: libjpeg 없음 — RealSense 비활성")
    endif()
  else()
    message(STATUS "srf_recycling_ws: librealsense2 없음 — RealSense 비활성")
  endif()
endif()

# RL nav: ONNX Runtime을 찾으면 GPU(CUDA/CoreML) → CPU 순으로 쓴다.
# 못 찾아도 RL 컨트롤러 플러그인은 빌드한다. 정책 없이 fallback 컨트롤러로 주행하고
# diagnostics에 onnxruntime=false를 남긴다.
option(SRF_RECYCLING_WS_BUILD_RL_NAV "Build ONNX RL navigation controller" ON)
if(DEFINED ENV{ONNXRUNTIME_ROOT} AND EXISTS "$ENV{ONNXRUNTIME_ROOT}")
  set(_srf_recycling_ws_ort_default "$ENV{ONNXRUNTIME_ROOT}")
elseif(EXISTS "$ENV{HOME}/opt/onnxruntime-gpu/1.26.0")
  set(_srf_recycling_ws_ort_default "$ENV{HOME}/opt/onnxruntime-gpu/1.26.0")
else()
  set(_srf_recycling_ws_ort_default "")
endif()
set(SRF_RECYCLING_WS_ONNXRUNTIME_ROOT "${_srf_recycling_ws_ort_default}" CACHE PATH
    "ONNX Runtime vendor root (include/, lib/)")
set(SRF_RECYCLING_WS_RL_NAV_FOUND OFF)
if(SRF_RECYCLING_WS_BUILD_RL_NAV)
  list(APPEND SRF_RECYCLING_WS_REAL_SOURCES
    engine/ml/onnx_policy.cpp
    engine/nodes/rl_nav/rl_nav_controller.cpp)
  find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h
    HINTS "${SRF_RECYCLING_WS_ONNXRUNTIME_ROOT}" ENV ONNXRUNTIME_ROOT ENV HOMEBREW_PREFIX
    PATH_SUFFIXES include include/onnxruntime)
  find_library(ONNXRUNTIME_LIBRARY onnxruntime
    HINTS "${SRF_RECYCLING_WS_ONNXRUNTIME_ROOT}" ENV ONNXRUNTIME_ROOT ENV HOMEBREW_PREFIX
    PATH_SUFFIXES lib)
  if(ONNXRUNTIME_INCLUDE_DIR AND ONNXRUNTIME_LIBRARY)
    set(SRF_RECYCLING_WS_RL_NAV_FOUND ON)
  else()
    message(STATUS "srf_recycling_ws: ONNX Runtime 없음 — RL은 CPU fallback 컨트롤러로만 동작한다")
  endif()
endif()

add_executable(srf_recycling_ws_real ${SRF_RECYCLING_WS_REAL_SOURCES})

target_include_directories(srf_recycling_ws_real PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/engine
  ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(srf_recycling_ws_real PRIVATE srf::core)

# bag 녹화 (--record PATH). srf::bag(srf/tools/srf/bag)은 엔진에만 의존한다.
add_subdirectory(../srf/tools/srf/bag bag_build)
target_link_libraries(srf_recycling_ws_real PRIVATE srf::bag)

# ROS 2 브리지 (선택). ROS 2 환경(source /opt/ros/<distro>/setup.bash)에서만 켠다.
option(SRF_RECYCLING_WS_WITH_ROS2 "srf_recycling_ws_real에 ROS 2 브리지를 넣는다 (--ros2로 켬)" OFF)
if(SRF_RECYCLING_WS_WITH_ROS2)
  add_subdirectory(../srf/bridges/ros2 ros2_bridge_build)
  target_link_libraries(srf_recycling_ws_real PRIVATE srf::ros2_bridge)
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_WITH_ROS2=1)
  message(STATUS "srf_recycling_ws: ROS 2 브리지 포함 (--ros2로 켠다)")
endif()
if(OpenCV_FOUND)
  target_include_directories(srf_recycling_ws_real PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(srf_recycling_ws_real PRIVATE ${OpenCV_LIBS})
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_HAS_OPENCV=1)
  message(STATUS "srf_recycling_ws: OpenCV ${OpenCV_VERSION} — 실기 D435 grasp detector 활성")
else()
  message(STATUS "srf_recycling_ws: OpenCV 없음 — 실기 grasp detector 비활성")
endif()
if(SRF_RECYCLING_WS_REALSENSE_FOUND)
  set(_srf_rs2_target "")
  if(TARGET realsense2::realsense2)
    set(_srf_rs2_target realsense2::realsense2)
  elseif(TARGET PkgConfig::SRF_RECYCLING_WS_RS2)
    set(_srf_rs2_target PkgConfig::SRF_RECYCLING_WS_RS2)
  endif()
  target_link_libraries(srf_recycling_ws_real PRIVATE ${_srf_rs2_target} JPEG::JPEG)
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_HAS_REALSENSE=1)

  set(_srf_rs2_rpath_dirs "")
  if(TARGET realsense2::realsense2)
    get_target_property(_srf_rs2_library realsense2::realsense2 IMPORTED_LOCATION)
    if(NOT _srf_rs2_library)
      get_target_property(_srf_rs2_library realsense2::realsense2 IMPORTED_LOCATION_NONE)
    endif()
    if(_srf_rs2_library)
      get_filename_component(_srf_rs2_library_dir "${_srf_rs2_library}" DIRECTORY)
      list(APPEND _srf_rs2_rpath_dirs "${_srf_rs2_library_dir}")
    endif()
  elseif(SRF_RECYCLING_WS_RS2_LIBRARY_DIRS)
    list(APPEND _srf_rs2_rpath_dirs ${SRF_RECYCLING_WS_RS2_LIBRARY_DIRS})
  endif()
  foreach(_srf_rs2_dir IN LISTS _srf_rs2_rpath_dirs)
    set_property(TARGET srf_recycling_ws_real APPEND PROPERTY BUILD_RPATH "${_srf_rs2_dir}")
    set_property(TARGET srf_recycling_ws_real APPEND PROPERTY INSTALL_RPATH "${_srf_rs2_dir}")
  endforeach()
endif()
target_compile_definitions(srf_recycling_ws_real PRIVATE
  SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf"
  SRF_RECYCLING_WS_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps"
  SRF_RECYCLING_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/models"
)
if(SRF_RECYCLING_WS_BUILD_RL_NAV)
  target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_ENABLE_RL_NAV=1)
  if(SRF_RECYCLING_WS_RL_NAV_FOUND)
    target_include_directories(srf_recycling_ws_real PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(srf_recycling_ws_real PRIVATE ${ONNXRUNTIME_LIBRARY})
    if(UNIX AND NOT APPLE)
      target_link_options(srf_recycling_ws_real PRIVATE -Wl,--disable-new-dtags)
    endif()
    target_compile_definitions(srf_recycling_ws_real PRIVATE SRF_RECYCLING_WS_HAS_ONNXRUNTIME=1)
    get_filename_component(ONNXRUNTIME_LIBRARY_DIR "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
    set_target_properties(srf_recycling_ws_real PROPERTIES
      BUILD_RPATH "${ONNXRUNTIME_LIBRARY_DIR}"
      INSTALL_RPATH "${ONNXRUNTIME_LIBRARY_DIR}")
  endif()
endif()
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
  target_compile_options(srf_recycling_ws_real PRIVATE -Wno-psabi)
endif()
target_compile_options(srf_recycling_ws_real PRIVATE -Wall -Wextra -Wpedantic)

# data-maker Pi 엔진: 같은 engine 라이브러리 소스를 쓰고 main 만 data-maker/engine/main.cpp.
# run_engine(..., true) 가 EngineOptions 노드 조합을 데이터 수집용으로 바꾼다.
set(SRF_RECYCLING_WS_ENGINE_SOURCES ${SRF_RECYCLING_WS_REAL_SOURCES})
list(REMOVE_ITEM SRF_RECYCLING_WS_ENGINE_SOURCES engine/main.cpp)
add_executable(srf_recycling_ws_data_engine
  data-maker/engine/main.cpp
  ${SRF_RECYCLING_WS_ENGINE_SOURCES})
foreach(_prop INCLUDE_DIRECTORIES COMPILE_DEFINITIONS COMPILE_OPTIONS LINK_LIBRARIES LINK_OPTIONS)
  get_target_property(_value srf_recycling_ws_real ${_prop})
  if(_value)
    set_target_properties(srf_recycling_ws_data_engine PROPERTIES ${_prop} "${_value}")
  endif()
endforeach()
foreach(_prop BUILD_RPATH INSTALL_RPATH)
  get_target_property(_value srf_recycling_ws_real ${_prop})
  if(_value)
    set_target_properties(srf_recycling_ws_data_engine PROPERTIES ${_prop} "${_value}")
  endif()
endforeach()

# PC 전용 시뮬레이터. Pi(ARM)에서는 타깃을 만들지 않는다.
if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
  add_subdirectory(../srf/simulator simulator_build)
  # 시뮬레이터 버저 소리: Qt Multimedia가 있으면 실제 스피커로 낸다.
  find_package(Qt6 QUIET COMPONENTS Core Gui Widgets OpenGL OpenGLWidgets Multimedia)
  find_package(JPEG REQUIRED)  # 시뮬레이터 Pi 카메라가 JPEG 로 인코딩한다 (실기 pi_camera/image_raw 와 같은 형식)
  # macOS SDK에는 AGL.framework가 없다. Qt가 WrapOpenGL에 다시 넣는 경우가 있어
  # Multimedia find 이후 한 번 더 걷어낸다 (srf/simulator 쪽 필터와 같은 처리).
  if(APPLE AND TARGET WrapOpenGL::WrapOpenGL)
    get_target_property(_srf_recycling_ws_wrap_libs WrapOpenGL::WrapOpenGL INTERFACE_LINK_LIBRARIES)
    if(_srf_recycling_ws_wrap_libs)
      list(FILTER _srf_recycling_ws_wrap_libs EXCLUDE REGEX "AGL")
      set_target_properties(WrapOpenGL::WrapOpenGL PROPERTIES
        INTERFACE_LINK_LIBRARIES "${_srf_recycling_ws_wrap_libs}")
    endif()
  endif()

  # 재활용 선별장 월드 + 3D 카메라 렌더러 (시뮬레이터·테스트·스냅샷 도구가 같이 쓴다)
  add_library(srf_recycling_ws_sim_world STATIC
    simulator/render/scene_renderer.cpp
    simulator/render/textures.cpp
    simulator/robot/arm_collision.cpp
    simulator/world/recycling_world.cpp
    simulator/world/items.cpp
    simulator/world/facility.cpp
    simulator/world/agents.cpp)
  target_include_directories(srf_recycling_ws_sim_world PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  # 텍스처 생성에 QImage/QPainter를 쓴다 (렌더러 자체는 Qt를 모른다)
  target_link_libraries(srf_recycling_ws_sim_world PUBLIC srf::core srf::simulator Qt6::Gui)
  target_compile_options(srf_recycling_ws_sim_world PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(srf_recycling_ws_sim_world PRIVATE SRF_RECYCLING_WS_PHOTO_DIR="${CMAKE_CURRENT_SOURCE_DIR}/simulator/assets/photos")

  # 헤드리스 스냅샷: 시드·장면 → 카메라 RGB/깊이, 전경, 진실 JSON
  if(TARGET Qt6::Gui)
    add_executable(srf_recycling_ws_snapshot simulator/tools/snapshot.cpp)
    target_link_libraries(srf_recycling_ws_snapshot PRIVATE srf_recycling_ws_sim_world Qt6::Gui)
    target_compile_definitions(srf_recycling_ws_snapshot PRIVATE
      SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf")
    # 헤드리스 학습 데이터 생성기 (VLM): 이미지 + 물품·지도 마커·구역 정답
    add_executable(srf_recycling_ws_dataset simulator/tools/dataset.cpp
      engine/nodes/ai/vocabulary.cpp engine/nodes/ai/step_policy.cpp)  # step 샘플 = 엔진과 같은 함수
    target_include_directories(srf_recycling_ws_dataset PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/engine)
    target_link_libraries(srf_recycling_ws_dataset PRIVATE srf_recycling_ws_sim_world Qt6::Gui)
    target_compile_definitions(srf_recycling_ws_dataset PRIVATE
      SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf"
      SRF_RECYCLING_WS_MARKERS_PATH="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps/recycling_facility/markers.yaml")
  endif()

  # 실사진 라벨(labeler) → VLM step 샘플: Qt·시뮬레이터 없이 엔진의 step_prompt / rule_steps 만 쓴다
  add_executable(srf_recycling_ws_real_steps simulator/tools/real_steps.cpp
    engine/nodes/ai/vocabulary.cpp engine/nodes/ai/step_policy.cpp)
  target_include_directories(srf_recycling_ws_real_steps PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/engine)
  target_link_libraries(srf_recycling_ws_real_steps PRIVATE srf::core)

  # 헤드리스 VLA 시범 데이터: 조교가 진실값으로 바퀴·팔·그리퍼·부저를 움직이고 관측·행동을 기록
  add_executable(srf_recycling_ws_vla_demos
    simulator/tools/vla_demos.cpp
    simulator/robot/waffle_pi_arm.cpp
    simulator/robot/urdf_robot_visualizer.cpp
    simulator/hardwares/opencr/simulator_opencr.cpp
    simulator/hardwares/opencr/simulator_buzzer.cpp
    simulator/hardwares/realsense/simulator_realsense.cpp
    engine/hardwares/realsense/frame_encode.cpp)
  target_link_libraries(srf_recycling_ws_vla_demos PRIVATE JPEG::JPEG)
  target_include_directories(srf_recycling_ws_vla_demos PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine ${CMAKE_CURRENT_SOURCE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  target_link_libraries(srf_recycling_ws_vla_demos PRIVATE srf::core srf::simulator srf::simulator_assets
    srf_recycling_ws_sim_world Qt6::Gui Qt6::Widgets)
  target_compile_definitions(srf_recycling_ws_vla_demos PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf")

  add_executable(srf_recycling_ws_simulator
    simulator/main.cpp
    simulator/hardwares/opencr/simulator_opencr.cpp
    simulator/hardwares/opencr/simulator_buzzer.cpp
    simulator/hardwares/lds03/simulator_lds.cpp
    simulator/robot/waffle_pi_arm.cpp
    simulator/robot/urdf_robot_visualizer.cpp
    simulator/panels/arm_panel.cpp
    simulator/panels/camera_panel.cpp
    simulator/view/recycling_view.cpp
    simulator/view/gpu_recycling_view.cpp
    engine/engine.cpp
    engine/nodes/robot_status/robot_status.cpp
      engine/nodes/llm/llm.cpp
  engine/nodes/coordinator/coordinator.cpp
  engine/nodes/prompt_input/prompt_input.cpp
    engine/nodes/llm/llm_client.cpp
    engine/nodes/coordinator/coordinator_tasks.cpp
    engine/nodes/coordinator/coordinator_steps.cpp
    engine/nodes/ai/vocabulary.cpp
    engine/nodes/ai/step_policy.cpp
    engine/nodes/vla/vla.cpp
    engine/nodes/vlm/vlm.cpp
    engine/nodes/pick_place/pick_place_node.cpp
    engine/nodes/nav_behavior/nav_behavior_node.cpp
    engine/nodes/grasp_detector/grasp_detector_node.cpp
    engine/nodes/ai_context/ai_context_node.cpp
    engine/nodes/object_marker/object_marker.cpp
    engine/nodes/scan_object_filter/scan_object_filter.cpp
    engine/nodes/ai_context/ai_prompt.cpp
    engine/controls/opencr/opencr_control.cpp
    engine/sensors/lds03/lds03_sensor.cpp
    engine/sensors/opencr/opencr_imu.cpp
    engine/sensors/realsense/realsense_sensor.cpp
    engine/hardwares/picamera/pi_camera.cpp
    engine/sensors/picamera/pi_camera_sensor.cpp
    simulator/hardwares/realsense/simulator_realsense.cpp
    engine/hardwares/realsense/frame_encode.cpp
  )
  target_link_libraries(srf_recycling_ws_simulator PRIVATE JPEG::JPEG)
  target_include_directories(srf_recycling_ws_simulator PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
  if(NOT TARGET srf::simulator_qt)
    message(FATAL_ERROR "srf_recycling_ws_simulator: Qt6 simulator window가 필요하다")
  endif()
  target_link_libraries(srf_recycling_ws_simulator PRIVATE
    srf::core srf::simulator_assets srf::simulator srf::simulator_qt srf_recycling_ws_sim_world)
  if(TARGET Qt6::OpenGLWidgets)
    target_link_libraries(srf_recycling_ws_simulator PRIVATE Qt6::OpenGLWidgets)
    target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_HAS_OPENGL=1)
    message(STATUS "srf_recycling_ws: GPU(OpenGL) 진실 화면 활성 — GPU가 없으면 CPU로 자동 대체")
  else()
    message(STATUS "srf_recycling_ws: Qt6OpenGLWidgets 없음 — CPU 소프트웨어 렌더러만 사용")
  endif()
  if(OpenCV_FOUND)
    target_include_directories(srf_recycling_ws_simulator PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(srf_recycling_ws_simulator PRIVATE ${OpenCV_LIBS})
    target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_HAS_OPENCV=1)
  endif()
  if(TARGET Qt6::Multimedia)
    target_link_libraries(srf_recycling_ws_simulator PRIVATE Qt6::Multimedia)
    target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_SIM_AUDIO=1)
    message(STATUS "srf_recycling_ws: 시뮬레이터 버저 소리 활성 (Qt6Multimedia)")
  else()
    message(STATUS "srf_recycling_ws: Qt6Multimedia 없음 — 시뮬레이터 버저 소리 비활성")
  endif()
  target_compile_definitions(srf_recycling_ws_simulator PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf"
    SRF_RECYCLING_WS_MAPS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/maps"
    SRF_RECYCLING_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/models")
  target_compile_options(srf_recycling_ws_simulator PRIVATE -Wall -Wextra -Wpedantic)
  if(SRF_RECYCLING_WS_BUILD_RL_NAV)
    target_sources(srf_recycling_ws_simulator PRIVATE
      engine/ml/onnx_policy.cpp
      engine/nodes/rl_nav/rl_nav_controller.cpp)
    target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_ENABLE_RL_NAV=1)
    if(SRF_RECYCLING_WS_RL_NAV_FOUND)
      target_include_directories(srf_recycling_ws_simulator PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
      target_link_libraries(srf_recycling_ws_simulator PRIVATE ${ONNXRUNTIME_LIBRARY})
      if(UNIX AND NOT APPLE)
        target_link_options(srf_recycling_ws_simulator PRIVATE -Wl,--disable-new-dtags)
      endif()
      target_compile_definitions(srf_recycling_ws_simulator PRIVATE SRF_RECYCLING_WS_HAS_ONNXRUNTIME=1)
      get_filename_component(ONNXRUNTIME_LIBRARY_DIR "${ONNXRUNTIME_LIBRARY}" DIRECTORY)
      set_target_properties(srf_recycling_ws_simulator PROPERTIES
        BUILD_RPATH "${ONNXRUNTIME_LIBRARY_DIR}"
        INSTALL_RPATH "${ONNXRUNTIME_LIBRARY_DIR}")
    endif()
  endif()

  # 데이터 수집기 (Qt): 로봇을 스텝으로 움직이며 D435 color/depth + Pi color 저장.
  add_subdirectory(data-maker data_maker_build)
endif()

option(SRF_RECYCLING_WS_BUILD_TESTS "Build srf_recycling_ws tests" ON)
if(SRF_RECYCLING_WS_BUILD_TESTS)
  enable_testing()
  add_executable(srf_recycling_ws_tests
    tests/test_protocol.cpp
    tests/test_serial.cpp
    tests/test_moveit_stack.cpp
    tests/test_models.cpp
    tests/test_rl_nav_plugin.cpp
    tests/test_llm.cpp
    tests/test_coordinator.cpp
    tests/test_vlm_context.cpp
    tests/test_ai.cpp
    tests/test_pi_camera.cpp
      engine/hardwares/picamera/pi_camera.cpp
    engine/nodes/llm/llm.cpp
    engine/nodes/llm/llm_client.cpp
    engine/nodes/coordinator/coordinator.cpp
    engine/nodes/prompt_input/prompt_input.cpp
    engine/nodes/coordinator/coordinator_tasks.cpp
    engine/nodes/coordinator/coordinator_steps.cpp
    engine/nodes/ai/vocabulary.cpp
    engine/nodes/ai/step_policy.cpp
    engine/nodes/ai_context/ai_context_node.cpp
    engine/nodes/object_marker/object_marker.cpp
    engine/nodes/scan_object_filter/scan_object_filter.cpp
    engine/nodes/ai_context/ai_prompt.cpp
    engine/nodes/vlm/vlm.cpp
    engine/ml/onnx_policy.cpp
    engine/nodes/rl_nav/rl_nav_controller.cpp
    engine/hardwares/lds03/lds03_device.cpp
    engine/hardwares/opencr/opencr_protocol.cpp
    engine/hardwares/opencr/opencr_serial.cpp
    engine/hardwares/serial.cpp
    ${CMAKE_CURRENT_SOURCE_DIR}/../srf/engine/tests/test_main.cpp
  )
  target_include_directories(srf_recycling_ws_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/engine
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/../srf/engine/tests
  )
  target_link_libraries(srf_recycling_ws_tests PRIVATE srf::core)
  find_package(JPEG QUIET)  # RealSense 프레임 가공(JPEG 인코딩·decimation)은 librealsense 없이 시험한다
  if(JPEG_FOUND)
    target_sources(srf_recycling_ws_tests PRIVATE tests/test_frame_encode.cpp engine/hardwares/realsense/frame_encode.cpp)
    target_link_libraries(srf_recycling_ws_tests PRIVATE JPEG::JPEG)
  endif()
  if(NOT (CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|armv.*)$"))
    target_sources(srf_recycling_ws_tests PRIVATE
      tests/test_sim_robot.cpp
      tests/test_sim_realsense.cpp
      tests/test_recycling_world.cpp
      tests/test_scene_edit.cpp
      tests/test_scan_object_filter.cpp
      tests/test_arm_collision.cpp
      simulator/robot/waffle_pi_arm.cpp
      simulator/robot/urdf_robot_visualizer.cpp
      simulator/hardwares/realsense/simulator_realsense.cpp)
    target_include_directories(srf_recycling_ws_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/simulator)
    target_link_libraries(srf_recycling_ws_tests PRIVATE srf::simulator_assets srf_recycling_ws_sim_world)
  endif()
  target_compile_definitions(srf_recycling_ws_tests PRIVATE
    SRF_RECYCLING_WS_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/urdf/turtlebot3_manipulation.urdf"
    SRF_RECYCLING_WS_SRDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/engine/description/turtlebot3_manipulation_description/srdf/turtlebot3_manipulation.srdf"
    SRF_RECYCLING_WS_MODELS_DIR="${CMAKE_CURRENT_SOURCE_DIR}/artifacts/models")
  if(SRF_RECYCLING_WS_RL_NAV_FOUND)
    target_include_directories(srf_recycling_ws_tests PRIVATE ${ONNXRUNTIME_INCLUDE_DIR})
    target_link_libraries(srf_recycling_ws_tests PRIVATE ${ONNXRUNTIME_LIBRARY})
    if(UNIX AND NOT APPLE)
      target_link_options(srf_recycling_ws_tests PRIVATE -Wl,--disable-new-dtags)
    endif()
    target_compile_definitions(srf_recycling_ws_tests PRIVATE SRF_RECYCLING_WS_HAS_ONNXRUNTIME=1)
  endif()
  if(UNIX AND NOT APPLE)
    target_link_libraries(srf_recycling_ws_tests PRIVATE util)
  endif()
  if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
    target_compile_options(srf_recycling_ws_tests PRIVATE -Wno-psabi)
  endif()
  target_compile_options(srf_recycling_ws_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_recycling_ws_tests COMMAND srf_recycling_ws_tests)
endif()
