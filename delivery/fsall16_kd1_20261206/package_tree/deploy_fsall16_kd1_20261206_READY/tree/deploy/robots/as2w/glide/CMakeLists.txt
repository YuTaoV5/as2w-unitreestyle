cmake_minimum_required(VERSION 3.16)
project(as2w_glide_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for GLIDE")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# as2w-biped-glide-26000 (delivery 2026-11-26): two-leg rear-wheel gliding.
# Three ONNX inputs (observation 50 + history 10x50 + command 3), two outputs
# (issued/raw 16), 50 Hz, ten masked axes, plus the ported Commands/Parking
# outer wrapper. Every delivered constant is hard-validated in load_config();
# the one deployment variant (parking position term) is a yaml switch whose
# effect is asserted by --offline-audit.
#
#   AS2W_GLIDE_CANDIDATE : controller library + sensor-tape replay for parity.
#                          The field build links the same library from
#                          ../c1glide/CMakeLists.txt.
option(AS2W_GLIDE_CANDIDATE "Build the GLIDE controller library and replay tool" OFF)
if(AS2W_GLIDE_CANDIDATE)
  add_library(as2w_glide_controller STATIC glide_controller.cpp)
  target_compile_definitions(as2w_glide_controller PRIVATE AS2W_GLIDE_CANDIDATE=1)
  target_include_directories(as2w_glide_controller PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_glide_controller PUBLIC "${ort_library}" yaml-cpp)

  add_executable(as2w_glide_replay glide_replay.cpp glide_controller.cpp)
  target_include_directories(as2w_glide_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_glide_replay PRIVATE "${ort_library}" yaml-cpp)
endif()
