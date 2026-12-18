cmake_minimum_required(VERSION 3.16)
project(as2w_land_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for LAND")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# as2w-landing-18b9-dr-hard-19000 (delivery 2026-11-26): the two-leg ->
# four-wheel bearing transition that ends a rear-wheel glide.
# One ONNX input (observation 53) and one output (raw_action 16), 50 Hz,
# delivered PD 40/1 legs + 0/1 wheels, delivered bias/scale wrapper, and the
# four-wheel Fz latch replaced by the IMU attitude proxy (documented deviation).
# Every delivered constant is hard-validated in load_config().
#
#   AS2W_LAND_CANDIDATE : controller library + sensor-tape replay for parity.
#                         The field build links the same library from
#                         ../v66glideland/CMakeLists.txt.
option(AS2W_LAND_CANDIDATE "Build the LAND controller library and replay tool" OFF)
if(AS2W_LAND_CANDIDATE)
  add_library(as2w_land_controller STATIC land_controller.cpp)
  target_compile_definitions(as2w_land_controller PRIVATE AS2W_LAND_CANDIDATE=1)
  target_include_directories(as2w_land_controller PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_land_controller PUBLIC "${ort_library}" yaml-cpp)

  add_executable(as2w_land_replay land_replay.cpp land_controller.cpp)
  target_compile_definitions(as2w_land_replay PRIVATE AS2W_LAND_REPLAY_TESTING=1)
  target_include_directories(as2w_land_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_land_replay PRIVATE "${ort_library}" yaml-cpp)
endif()
