cmake_minimum_required(VERSION 3.16)
project(as2w_armd_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for armD")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# Base library: zero-command only (zero-B gate). No free motion target is
# provided at any level of this option tree.
add_library(as2w_armd armd_controller.cpp)
target_include_directories(as2w_armd PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_armd PUBLIC "${ort_library}" yaml-cpp)

add_executable(as2w_armd_replay armd_replay.cpp)
target_link_libraries(as2w_armd_replay PRIVATE as2w_armd)

# Offline parity replay with the command gate disabled. This target exists
# so the full recorded matrix fixtures (including banned commands) can be
# replayed frame-accurately. It links no DDS/publisher code and is NEVER
# given any publish or motion target.
add_library(as2w_armd_parity armd_controller.cpp)
target_compile_definitions(as2w_armd_parity PRIVATE AS2W_ARMD_REPLAY_UNGATED=1)
target_include_directories(as2w_armd_parity PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_armd_parity PUBLIC "${ort_library}" yaml-cpp)
add_executable(as2w_armd_parity_replay armd_replay.cpp)
target_compile_definitions(as2w_armd_parity_replay PRIVATE AS2W_ARMD_REPLAY_UNGATED=1)
target_link_libraries(as2w_armd_parity_replay PRIVATE as2w_armd_parity)

# Gated publisher: A=FixedStand fixed PD, B=one bounded zero-B cycle
# (2 s handoff -> forced-zero PolicyWalk capped 10 s -> auto Brake ->
# ReturnStand -> Y squat), X=emergency damping. Sticks never command motion.
option(AS2W_ARMD_PUBLISH "Build the gated armD zero-B publisher" OFF)
option(AS2W_ARMD_ZERO_B_TRIAL "Allow one bounded armD zero-B cycle" OFF)
if(AS2W_ARMD_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_armd_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_armd_publish PRIVATE AS2W_POLICY_ARMD=1)
  target_link_libraries(as2w_armd_publish PRIVATE as2w_armd unitree_sdk2 Threads::Threads)
  if(AS2W_ARMD_ZERO_B_TRIAL)
    target_compile_definitions(as2w_armd_publish PRIVATE AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  endif()
  if(BUILD_TESTING)
    add_test(NAME armd-startup-frame-audit COMMAND as2w_armd_publish
      "${CMAKE_SOURCE_DIR}/models/armd/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()

# Isolated bounded forward candidate (offline first; same shape as the
# R1199 forward candidate). Never rebuilt into the zero-B binaries.
option(AS2W_ARMD_FORWARD_CANDIDATE "Build bounded forward trial candidate" OFF)
if(AS2W_ARMD_FORWARD_CANDIDATE)
  add_library(as2w_armd_forward armd_controller.cpp)
  target_compile_definitions(as2w_armd_forward PRIVATE AS2W_ARMD_FORWARD_CANDIDATE=1)
  target_include_directories(as2w_armd_forward PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_armd_forward PUBLIC "${ort_library}" yaml-cpp)
  add_executable(as2w_armd_forward_replay armd_replay.cpp)
  target_compile_definitions(as2w_armd_forward_replay PRIVATE AS2W_ARMD_FORWARD_CANDIDATE=1)
  target_link_libraries(as2w_armd_forward_replay PRIVATE as2w_armd_forward)
  if(AS2W_ARMD_PUBLISH)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_armd_forward_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_armd_forward_publish PRIVATE
      AS2W_POLICY_ARMD=1 AS2W_ARMD_FORWARD_CANDIDATE=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
    target_link_libraries(as2w_armd_forward_publish PRIVATE
      as2w_armd_forward unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME armd-forward-startup-audit COMMAND as2w_armd_forward_publish
        "${CMAKE_SOURCE_DIR}/models/armd/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    endif()
  endif()
endif()

# armD bounded joystick candidate: LY -> vx within deploy.yaml (0.25),
# RX -> right yaw only (-0.05) while vx >= 0.10; LX/left-yaw/pure-turn
# banned (dual-simulator failures). Pins the R1199-field-proven 40 ms
# leg-only low-pass via the launcher. Envelope re-verified in MuJoCo on
# this revision (straight +-0.10/0.15/0.20, arc_right 0.15/-0.03 and
# 0.20/-0.04, stick-release; 2026-11-17 this server).
option(AS2W_ARMD_JOYSTICK_CANDIDATE "Build the armD bounded joystick candidate" OFF)
if(AS2W_ARMD_JOYSTICK_CANDIDATE)
  if(NOT AS2W_ARMD_PUBLISH)
    message(FATAL_ERROR "AS2W_ARMD_JOYSTICK_CANDIDATE requires AS2W_ARMD_PUBLISH")
  endif()
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_armd_joystick_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_armd_joystick_publish PRIVATE
    AS2W_POLICY_ARMD=1 AS2W_ARMD_JOYSTICK_CANDIDATE=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_ENABLE_POLICY_LOWPASS=1)
  target_link_libraries(as2w_armd_joystick_publish PRIVATE
    as2w_armd unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME armd-joystick-startup-audit COMMAND as2w_armd_joystick_publish
      "${CMAKE_SOURCE_DIR}/models/armd/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()

# armD-LP40: isolated zero-B candidate with the R1199-field-proven 40 ms
# first-order low-pass on LEG position targets only (wheels bypass; the
# armD training contract has filter:none, so this is a NEW policy revision —
# MuJoCo envelope re-verified 6/6 x3 states, tracking unchanged, on this
# server 2026-11-16). The launcher pins --policy-lowpass-ms 40; the binary
# itself accepts 0..200 but any other value lacks offline verification.
# The already-audited plain zero-B binaries above are NOT rebuilt here.
option(AS2W_ARMD_LOWPASS_CANDIDATE "Build the armD 40ms leg-lowpass zero-B candidate" OFF)
if(AS2W_ARMD_LOWPASS_CANDIDATE)
  if(NOT AS2W_ARMD_PUBLISH)
    message(FATAL_ERROR "AS2W_ARMD_LOWPASS_CANDIDATE requires AS2W_ARMD_PUBLISH")
  endif()
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_armd_lowpass_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_armd_lowpass_publish PRIVATE
    AS2W_POLICY_ARMD=1 AS2W_ENABLE_POLICY_LOWPASS=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  target_link_libraries(as2w_armd_lowpass_publish PRIVATE
    as2w_armd unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME armd-lowpass-startup-audit COMMAND as2w_armd_lowpass_publish
      "${CMAKE_SOURCE_DIR}/models/armd/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    # The low-pass math itself is exercised by the shared audit section
    # (PolicyTargetLowpass brake-bypass + OFF checks) whenever
    # AS2W_ENABLE_POLICY_LOWPASS is defined.
  endif()
endif()
