cmake_minimum_required(VERSION 3.16)
project(as2w_getup1201v2_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for GETUP1201V2")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# GETUP1201V2 = delivery AS2W_FALLRECOVERY_DUAL_DEPLOY_v1.2_20261201 (rev2,
# 2026-12-01): the POLICY IS BYTE-IDENTICAL to GETUP1201 (same ONNX d9c3479f /
# fa1bc7b4 and the same controller); only the deployment-layer pre-open patch
# changed: prone joint tidy P0 thigh 1.53 -> P1/P2 hip +-0.15 -> P3 calf -2.40,
# explicit 200/4, no takeover ramp.
# ONE field executable, one bounded get-up chain per session, no walking path:
#   B (from Passive, prone entry gate) = one get-up chain:
#       prone joint tidy (~2.5 s) + settle gate
#       -> PolicyGetup (random_getup model_599; push_retry takes over on the
#          same timeline if disturbed; 12 s cap; policy gains 85/3.2)
#       -> GetupHold (frozen last target, policy 85/3.2, Y or the hold timeout
#          squats)
#   A is DISABLED (a FixStand would destroy the fall pose), Y = FixSquat,
#   X = emergency passive.
option(AS2W_GETUP1201V2_PUBLISH "Build the gated GETUP1201V2 field publisher" ON)
if(AS2W_GETUP1201V2_PUBLISH)
  add_library(as2w_getup1201v2 ../getup1201/getup1201_controller.cpp)
  target_include_directories(as2w_getup1201v2 PUBLIC
    ../getup1201 "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_getup1201v2 PUBLIC "${ort_library}" yaml-cpp)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_getup1201v2_publish ../common/as2w_publish.cpp)
  target_include_directories(as2w_getup1201v2_publish PRIVATE ../getup1201)
  target_compile_definitions(as2w_getup1201v2_publish PRIVATE
    AS2W_POLICY_GETUP1201=1 AS2W_GETUP1201V2=1
    AS2W_GETUP1201V2_CANDIDATE=1 AS2W_ENABLE_GETUP_TRIAL=1)
  target_link_libraries(as2w_getup1201v2_publish PRIVATE
    as2w_getup1201v2 unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME getup1201v2-startup-audit COMMAND as2w_getup1201v2_publish
      "${CMAKE_SOURCE_DIR}/models/getup1201v2/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
      --getup-trial --offline-audit)
  endif()
endif()

if(AS2W_GETUP1201V2_PUBLISH OR BUILD_TESTING)
  # Offline chain parity: the controller/policy is identical to GETUP1201, so
  # the same delivery chain tape fixture applies (240 frames, real weights).
  add_executable(as2w_getup1201v2_replay ../getup1201/getup1201_replay.cpp
    ../getup1201/getup1201_controller.cpp)
  target_compile_definitions(as2w_getup1201v2_replay PRIVATE AS2W_GETUP1201_REPLAY_TESTING=1)
  target_link_libraries(as2w_getup1201v2_replay PRIVATE "${ort_library}" yaml-cpp)
  target_include_directories(as2w_getup1201v2_replay PRIVATE
    ../getup1201 "${ONNXRUNTIME_ROOT}/include" ../../../include)
  if(BUILD_TESTING)
    add_test(NAME getup1201v2-replay-parity COMMAND as2w_getup1201v2_replay
      "${CMAKE_SOURCE_DIR}/models/getup1201v2/fixture_tape.csv")
    set_tests_properties(getup1201v2-replay-parity PROPERTIES
      ENVIRONMENT "GETUP1201_DEPLOY_YAML=${CMAKE_SOURCE_DIR}/models/getup1201v2/deploy.yaml")
  endif()
endif()
