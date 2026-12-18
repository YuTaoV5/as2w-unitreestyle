cmake_minimum_required(VERSION 3.16)
project(as2w_rise63_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for RISE63")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# AS2W_V6.3_from0_model_2000 (delivery 2026-11-20): single actor that rises
# from the quadruped ready pose onto the two rear wheels and holds with a
# fixed zero command. obs53 -> action16, 50 Hz, no filter/ramp/wheel lock.
# Every contract constant is hard-validated in load_config(); the deployment
# additions (empty-command guard, reared-posture guard) are inert unless the
# controller is armed and asserted by --offline-audit.
#
#   AS2W_RISE63            : build this directory (root option)
#   AS2W_RISE63_CANDIDATE  : controller library + tape replay for parity
#   AS2W_RISE63_PUBLISH    : the gated FSM publisher (needs unitree_sdk2)
option(AS2W_RISE63_CANDIDATE "Build the RISE63 controller library and replay tool" OFF)
option(AS2W_RISE63_PUBLISH "Build the gated RISE63 FSM publisher" OFF)
option(AS2W_RISE63_HOLD15_CANDIDATE "Build an isolated RISE63 15-second B-hold publisher" OFF)
option(AS2W_RISE63_HOLD50_CANDIDATE "Build an isolated, unvalidated RISE63 50-second B-hold publisher" OFF)
option(AS2W_RISE63_OFFICIAL_STAND_CANDIDATE "Build isolated RISE63 factory-pose A-only stand publisher; B locked" OFF)
option(AS2W_RISE63_FACTORY_STAND "RISE63 policy on the 2026-11-23 factorystand A-rise (measured tape 200/4 -> 5 s -> 55/2), B = rise63" OFF)
if(AS2W_RISE63_CANDIDATE)
  add_library(as2w_rise63_controller STATIC rise63_controller.cpp)
  target_compile_definitions(as2w_rise63_controller PRIVATE AS2W_RISE63_CANDIDATE=1)
  target_include_directories(as2w_rise63_controller PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_rise63_controller PUBLIC "${ort_library}" yaml-cpp)

  # Replay compiles the controller a SECOND time with
  # AS2W_RISE63_REPLAY_TESTING so the seeded parity can inject the tape's
  # recorded previous_action each frame; the field binary links the
  # macro-free library and can never call that hook.
  add_executable(as2w_rise63_replay rise63_replay.cpp rise63_controller.cpp)
  target_compile_definitions(as2w_rise63_replay PRIVATE AS2W_RISE63_REPLAY_TESTING=1)
  target_include_directories(as2w_rise63_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_rise63_replay PRIVATE "${ort_library}" yaml-cpp)

  if(AS2W_RISE63_PUBLISH)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_rise63_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_rise63_publish PRIVATE
      AS2W_POLICY_RISE63=1 AS2W_RISE63_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
    target_link_libraries(as2w_rise63_publish PRIVATE
      as2w_rise63_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME rise63-startup-audit COMMAND as2w_rise63_publish
        "${CMAKE_SOURCE_DIR}/models/rise63/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    endif()
  endif()
  if(AS2W_RISE63_HOLD50_CANDIDATE)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_rise63_publish_hold50 ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_rise63_publish_hold50 PRIVATE
      AS2W_POLICY_RISE63=1 AS2W_RISE63_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_RISE63_HOLD50_CANDIDATE=1)
    target_link_libraries(as2w_rise63_publish_hold50 PRIVATE
      as2w_rise63_controller unitree_sdk2 Threads::Threads)
  endif()
  if(AS2W_RISE63_HOLD15_CANDIDATE)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_rise63_publish_hold15 ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_rise63_publish_hold15 PRIVATE
      AS2W_POLICY_RISE63=1 AS2W_RISE63_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_RISE63_HOLD15_CANDIDATE=1)
    target_link_libraries(as2w_rise63_publish_hold15 PRIVATE
      as2w_rise63_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME rise63-hold15-startup-audit COMMAND as2w_rise63_publish_hold15
        "${CMAKE_SOURCE_DIR}/models/rise63/deploy-hold15-candidate.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    endif()
  endif()
  if(AS2W_RISE63_OFFICIAL_STAND_CANDIDATE)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_rise63_publish_official_stand ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_rise63_publish_official_stand PRIVATE
      AS2W_POLICY_RISE63=1 AS2W_RISE63_OFFICIAL_STAND_CANDIDATE=1
      AS2W_RISE63_HOLD15_CANDIDATE=1 AS2W_ENABLE_POLICY_STAND_TRIAL=1
      # 2026-11-23: the official-stand candidate IS the factory-stand contract
      # (200/4 on the measured pose, optional tape, automatic gain blend). It
      # was left implicit before the factorystand refactor moved
      # kLegStandEndKp/Kd and the --stand-trajectory/--stand-gain-transition
      # arguments behind this macro; without it the target does not compile and
      # the audit would assert 200/4 against an 85/3.2 definition.
      AS2W_FACTORY_STAND_CONTRACT=1)
    target_link_libraries(as2w_rise63_publish_official_stand PRIVATE
      as2w_rise63_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME rise63-official-stand-startup-audit
        COMMAND as2w_rise63_publish_official_stand
        "${CMAKE_SOURCE_DIR}/models/rise63/deploy-official-stand-candidate.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --stand t2 --offline-audit)
    endif()
  endif()
  if(AS2W_RISE63_FACTORY_STAND)
    # 2026-11-23: the rise63 policy on the factorystand A-rise contract. The
    # policy contract (53 obs / 16 act, 40/1 legs, 0.5 s handoff, RiseDescend)
    # is unchanged; only A/FixStand becomes the measured ai_stand_up tape at
    # 200/4 followed by the 5 s blend to 55/2.
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_rise63_factory_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_rise63_factory_publish PRIVATE
      AS2W_POLICY_RISE63=1 AS2W_RISE63_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
    target_link_libraries(as2w_rise63_factory_publish PRIVATE
      as2w_rise63_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME rise63-factory-startup-audit
        COMMAND as2w_rise63_factory_publish
        "${CMAKE_SOURCE_DIR}/models/rise63/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --offline-audit)
    endif()
  endif()
endif()
