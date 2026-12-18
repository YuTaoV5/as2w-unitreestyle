cmake_minimum_required(VERSION 3.16)
project(as2w_quiet_acq_b_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for QUIET_ACQ_B")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# AS2W_QUIET_ACQ_B (delivery 2026-12-04, package as2w-flatstep-speedup-20261204):
# 57 obs / 16 act, 50 Hz, no filter / no clip / no history beyond last_action.
# Legs are position-servoed at the delivered 55/2 with the per-axis action scale
# (hip 0.125, thigh/calf 0.25); the four wheels are velocity-servoed at kp0/kd2
# with dq = action*5.0 rad/s. The policy cannot rise: A is the 2026-11-25
# factorystand tape (200/4, no 55/2 blend) and B takes over on the official
# pigeon-toe stand. Every contract constant is hard-validated in load_config()
# and asserted by --offline-audit.
#
#   AS2W_QUIET_ACQ_B          : build this directory (root option)
#   AS2W_QUIET_ACQ_B_CANDIDATE: controller library + tape replay for parity
#   AS2W_QUIET_ACQ_B_FACTORY  : the field target (factorystand A-rise + policy B)
option(AS2W_QUIET_ACQ_B_CANDIDATE "Build the QUIET_ACQ_B controller library and replay tool" OFF)
option(AS2W_QUIET_ACQ_B_FACTORY "Build the quiet_acq_b field publisher on the factorystand A-rise" OFF)

if(AS2W_QUIET_ACQ_B_CANDIDATE OR AS2W_QUIET_ACQ_B)
  add_library(as2w_quiet_acq_b_controller STATIC quiet_acq_b_controller.cpp)
  target_compile_definitions(as2w_quiet_acq_b_controller PRIVATE AS2W_QUIET_ACQ_B_CANDIDATE=1)
  target_include_directories(as2w_quiet_acq_b_controller PUBLIC .
    "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_quiet_acq_b_controller PUBLIC "${ort_library}" yaml-cpp)

  # Offline tape parity: replays the delivered sensor tape frame by frame
  # through THIS controller and reports max|d| against the delivered ONNX
  # action, so the C++ port is compared on the same inputs the training side
  # used (CHECKLIST §3.3).
  add_executable(as2w_quiet_acq_b_replay quiet_acq_b_replay.cpp quiet_acq_b_controller.cpp)
  # Replay-only hooks (history injection + envelope bypass). The field binary
  # compiles the controller without this macro, so neither hook can be reached.
  target_compile_definitions(as2w_quiet_acq_b_replay PRIVATE
    AS2W_QUIET_ACQ_B_REPLAY_TESTING=1)
  target_include_directories(as2w_quiet_acq_b_replay PRIVATE .
    "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_quiet_acq_b_replay PRIVATE "${ort_library}" yaml-cpp)
endif()

if(AS2W_QUIET_ACQ_B_FACTORY OR AS2W_QUIET_ACQ_B)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_quiet_acq_b_publish
    ../common/as2w_publish.cpp
    quiet_acq_b_controller.cpp)
  target_compile_definitions(as2w_quiet_acq_b_publish PRIVATE
    AS2W_POLICY_QUIET_ACQ_B=1 AS2W_POLICY_FLATSTEP=1 AS2W_FS_FAMILY=1 AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1
    AS2W_FACTORY_STAND_CONTRACT=1)
  target_include_directories(as2w_quiet_acq_b_publish PRIVATE
    . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_quiet_acq_b_publish PRIVATE
    "${ort_library}" yaml-cpp unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME quiet_acq_b-startup-audit
      COMMAND as2w_quiet_acq_b_publish
      "${CMAKE_SOURCE_DIR}/models/quiet_acq_b/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
      --stand t2 --zero-b-trial
      --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
      --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
      --offline-audit)
  endif()
endif()
