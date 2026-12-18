cmake_minimum_required(VERSION 3.16)
project(as2w_c1_9000_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for C1-9000")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# AS2W_V6.6_C1_9000 (delivery 2026-11-26): single actor that rises from the
# quadruped ready pose onto the two rear wheels. obs53 -> action16, 50 Hz,
# no filter/ramp/wheel lock, PLUS the explicit front-wheel action mask
# (policy order 12/13 zeroed after the clip, before the history). Delivered
# gains are legs 25/0.8 and wheels 0/0.5 (B14000 was 40/1 and 0/1 so the wheel
# damping is the one non-weight contract change to watch). Every contract
# constant is hard-validated in load_config(); the deployment additions
# (empty-command guard, reared-posture guard, settled detector) are inert
# unless the controller is armed and are asserted by --offline-audit.
#
#   AS2W_C1_9000            : build this directory (root option)
#   AS2W_C1_9000_CANDIDATE  : controller library + tape replay for parity
#   AS2W_C1GLIDE_FACTORY    : two-stage field build (c1_9000 rise + glide),
#                             built by ../c1glide/CMakeLists.txt; this
#                             directory then only contributes the library.
option(AS2W_C1_9000_CANDIDATE "Build the C1-9000 controller library and replay tool" OFF)
if(AS2W_C1_9000_CANDIDATE)
  add_library(as2w_c1_9000_controller STATIC c1_9000_controller.cpp)
  target_compile_definitions(as2w_c1_9000_controller PRIVATE AS2W_C1_9000_CANDIDATE=1)
  target_include_directories(as2w_c1_9000_controller PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_c1_9000_controller PUBLIC "${ort_library}" yaml-cpp)

  # Replay compiles the controller a SECOND time with
  # AS2W_C1_9000_REPLAY_TESTING so the seeded parity can inject the tape's
  # recorded previous_action each frame; the field binary links the macro-free
  # library and can never call that hook.
  add_executable(as2w_c1_9000_replay c1_9000_replay.cpp c1_9000_controller.cpp)
  target_compile_definitions(as2w_c1_9000_replay PRIVATE AS2W_C1_9000_REPLAY_TESTING=1)
  target_include_directories(as2w_c1_9000_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_c1_9000_replay PRIVATE "${ort_library}" yaml-cpp)
endif()
