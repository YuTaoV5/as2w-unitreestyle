cmake_minimum_required(VERSION 3.16)
project(as2w_r4000_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for R4000")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# The rolling-4000 training contract (5 Hz leg filter, 0.9 rad/s slew,
# pure_turn_common_scale=0) is the runtime of record for this policy; the
# library below is therefore only built as the bounded joystick candidate
# and is always paired with its parity fixture.
option(AS2W_R4000_JOYSTICK_CANDIDATE "Build bounded R4000 joystick trial candidate" OFF)
option(AS2W_R4000_PUBLISH "Build the gated R4000 FSM publisher" OFF)
option(AS2W_R4000_FACTORY_STAND "Build the R4000 policy on the factorystand A-rise contract (measured ai_stand_up tape 200/4 -> 55/2, then B = r4000 zero-B handoff)" OFF)
option(AS2W_R4000_HIP_PROBE "Build the bounded standing single-hip identification candidate (A rise, one hip smoothstep offset, Y squats; B inert)" OFF)
if(AS2W_R4000_FACTORY_STAND AND NOT (AS2W_R4000_JOYSTICK_CANDIDATE AND AS2W_R4000_PUBLISH))
  message(FATAL_ERROR "AS2W_R4000_FACTORY_STAND needs AS2W_R4000_JOYSTICK_CANDIDATE=ON and AS2W_R4000_PUBLISH=ON")
endif()
if(AS2W_R4000_HIP_PROBE AND NOT (AS2W_R4000_JOYSTICK_CANDIDATE AND AS2W_R4000_PUBLISH))
  message(FATAL_ERROR "AS2W_R4000_HIP_PROBE needs AS2W_R4000_JOYSTICK_CANDIDATE=ON and AS2W_R4000_PUBLISH=ON")
endif()
if(AS2W_R4000_JOYSTICK_CANDIDATE)
  add_library(as2w_r4000_joystick r4000_controller.cpp)
  target_compile_definitions(as2w_r4000_joystick PRIVATE AS2W_R4000_JOYSTICK_CANDIDATE=1)
  target_include_directories(as2w_r4000_joystick PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_r4000_joystick PUBLIC "${ort_library}" yaml-cpp)
  add_executable(as2w_r4000_joystick_replay r4000_replay.cpp)
  target_compile_definitions(as2w_r4000_joystick_replay PRIVATE AS2W_R4000_JOYSTICK_CANDIDATE=1)
  target_link_libraries(as2w_r4000_joystick_replay PRIVATE as2w_r4000_joystick)
  if(AS2W_R4000_PUBLISH)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_r4000_joystick_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_r4000_joystick_publish PRIVATE
      AS2W_POLICY_R4000=1 AS2W_R4000_JOYSTICK_CANDIDATE=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
    target_link_libraries(as2w_r4000_joystick_publish PRIVATE
      as2w_r4000_joystick unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME r4000-joystick-startup-audit COMMAND as2w_r4000_joystick_publish
        "${CMAKE_SOURCE_DIR}/models/r4000/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    endif()
    if(AS2W_R4000_FACTORY_STAND)
      # 2026-11-23 combined contract: the A/FixStand rise is the measured
      # factory ai_stand_up tape at 200/4 (same contract as the standalone
      # factorystand build), the automatic 5 s gain blend settles to 55/2,
      # and B starts the bounded r4000 zero-command handoff + joystick walk.
      # AS2W_FACTORY_STAND_CONTRACT also makes the shared publisher convert
      # the stored pose constants into the hip frame declared by the map.
      add_executable(as2w_r4000_factory_publish ../common/as2w_publish.cpp)
      target_compile_definitions(as2w_r4000_factory_publish PRIVATE
        AS2W_POLICY_R4000=1 AS2W_R4000_JOYSTICK_CANDIDATE=1
        AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
      target_link_libraries(as2w_r4000_factory_publish PRIVATE
        as2w_r4000_joystick unitree_sdk2 Threads::Threads)
      if(BUILD_TESTING)
        add_test(NAME r4000-factory-startup-audit COMMAND as2w_r4000_factory_publish
          "${CMAKE_SOURCE_DIR}/models/r4000/deploy.yaml"
          "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
          --stand t2 --zero-b-trial
          --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
          --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
          --offline-audit)
      endif()
    endif()
    if(AS2W_R4000_HIP_PROBE)
      # 2026-11-23 hip-sign identification candidate. Stand-only: A rises on
      # the factory tape, FixedStand applies one bounded smoothstep offset to
      # a single hip after the gain blend, Y squats. B is inert
      # (AS2W_ENABLE_POLICY_STAND_TRIAL), so the policy can never start.
      add_executable(as2w_r4000_hip_probe_publish ../common/as2w_publish.cpp)
      target_compile_definitions(as2w_r4000_hip_probe_publish PRIVATE
        AS2W_POLICY_R4000=1 AS2W_R4000_JOYSTICK_CANDIDATE=1
        AS2W_ENABLE_POLICY_STAND_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1
        AS2W_R4000_HIP_PROBE=1)
      target_link_libraries(as2w_r4000_hip_probe_publish PRIVATE
        as2w_r4000_joystick unitree_sdk2 Threads::Threads)
      if(BUILD_TESTING)
        add_test(NAME r4000-hip-probe-startup-audit COMMAND as2w_r4000_hip_probe_publish
          "${CMAKE_SOURCE_DIR}/models/r4000/deploy.yaml"
          "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
          --stand t2 --stand-trial --interp-sec 3 --squat-sec 4
          --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
          --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
          --hip-probe-index 0 --hip-probe-amplitude 0.05
          --hip-probe-delay 6 --hip-probe-ramp 0.5 --hip-probe-hold 1
          --offline-audit)
      endif()
    endif()
  endif()
endif()
