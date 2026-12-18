cmake_minimum_required(VERSION 3.16)
project(as2w_t15_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for T15")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# Base library: the delivered chain (obs -> ONNX -> leg wrap +
# LayeredWheelController) with the frozen contract constants pinned by
# load_config. Out-of-envelope commands disarm (like the R4000 adapter).
add_library(as2w_t15 t15_controller.cpp)
target_include_directories(as2w_t15 PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_t15 PUBLIC "${ort_library}" yaml-cpp)

add_executable(as2w_t15_replay t15_replay.cpp)
target_link_libraries(as2w_t15_replay PRIVATE as2w_t15)

# Gated zero-B publisher: A=FixedStand fixed PD, B=one bounded cycle
# (2 s zero-speed handoff -> PolicyWalk with centered sticks -> 30 s cap
# -> auto Brake -> ReturnStand -> Y squat), X=emergency damping. Sticks
# never command motion in this build.
option(AS2W_T15_PUBLISH "Build the gated T15 zero-B publisher" OFF)
option(AS2W_T15_ZERO_B_TRIAL "Allow one bounded T15 zero-B cycle" OFF)
if(AS2W_T15_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_t15_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_t15_publish PRIVATE AS2W_POLICY_T15=1)
  target_link_libraries(as2w_t15_publish PRIVATE as2w_t15 unitree_sdk2 Threads::Threads)
  if(AS2W_T15_ZERO_B_TRIAL)
    target_compile_definitions(as2w_t15_publish PRIVATE AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  endif()
  if(BUILD_TESTING)
    add_test(NAME t15-zerob-startup-audit COMMAND as2w_t15_publish
      "${CMAKE_SOURCE_DIR}/models/t15/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()

# Bounded joystick candidate: LY -> vx and RX -> wz within the deploy.yaml
# envelope (vx <= 0.20 m/s, wz <= 0.12 rad/s -- the dual-engine verified
# domain), one bounded B cycle, 30 s PolicyWalk cap, zero command from
# centered sticks (the contract's native parking behaviour). A brakes,
# Y squats, X emergency. No command slew into the observation (training
# contract uses step commands; the controller smooths the wheel common
# channel internally at 1 m/s^2).
option(AS2W_T15_JOYSTICK_CANDIDATE "Build the T15 bounded joystick candidate" OFF)
if(AS2W_T15_JOYSTICK_CANDIDATE)
  if(NOT AS2W_T15_PUBLISH)
    message(FATAL_ERROR "AS2W_T15_JOYSTICK_CANDIDATE requires AS2W_T15_PUBLISH")
  endif()
  add_executable(as2w_t15_joystick_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_t15_joystick_publish PRIVATE
    AS2W_POLICY_T15=1 AS2W_T15_JOYSTICK_CANDIDATE=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  target_link_libraries(as2w_t15_joystick_publish PRIVATE
    as2w_t15 unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME t15-joystick-startup-audit COMMAND as2w_t15_joystick_publish
      "${CMAKE_SOURCE_DIR}/models/t15/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()

# Isolated STIFF candidate: leg PD 85/3.2 with the SAME policy targets
# (training contract is 55/2, so this is a NEW actuation revision -- see
# t15_controller.hpp). Field-equivalent MuJoCo pressure validation
# (mass x1.3 + COM -0.03 m reproduces the measured rear sag signature):
# sag 0.24-0.33 -> 0.03-0.06 rad, zero non-wheel contact, no side
# effects at nominal mass (this server, 2026-11-17). The launcher pins
# the same envelope; the already-audited binaries above are NOT rebuilt.
option(AS2W_T15_STIFF_CANDIDATE "Build the T15 85/3.2 leg-PD stiff candidate" OFF)
if(AS2W_T15_STIFF_CANDIDATE)
  if(NOT AS2W_T15_PUBLISH)
    message(FATAL_ERROR "AS2W_T15_STIFF_CANDIDATE requires AS2W_T15_PUBLISH")
  endif()
  add_library(as2w_t15_stiff t15_controller.cpp)
  target_compile_definitions(as2w_t15_stiff PRIVATE AS2W_T15_STIFF_CANDIDATE=1)
  target_include_directories(as2w_t15_stiff PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_t15_stiff PUBLIC "${ort_library}" yaml-cpp)
  add_executable(as2w_t15_stiff_replay t15_replay.cpp)
  target_compile_definitions(as2w_t15_stiff_replay PRIVATE AS2W_T15_STIFF_CANDIDATE=1)
  target_link_libraries(as2w_t15_stiff_replay PRIVATE as2w_t15_stiff)
  add_executable(as2w_t15_stiff_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_t15_stiff_publish PRIVATE
    AS2W_POLICY_T15=1 AS2W_T15_JOYSTICK_CANDIDATE=1 AS2W_T15_STIFF_CANDIDATE=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  target_link_libraries(as2w_t15_stiff_publish PRIVATE
    as2w_t15_stiff unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME t15-stiff-startup-audit COMMAND as2w_t15_stiff_publish
      "${CMAKE_SOURCE_DIR}/models/t15/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()
