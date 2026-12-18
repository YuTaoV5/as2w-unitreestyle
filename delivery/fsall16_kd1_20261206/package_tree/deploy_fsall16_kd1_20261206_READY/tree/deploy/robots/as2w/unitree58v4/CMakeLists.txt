cmake_minimum_required(VERSION 3.16)
project(as2w_unitree58v4_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ── AS2-W A400 / unitree-wheeldiff v4.x (58 obs / 12 action) ────────────────
# Integrated 2026-11-23 from AS2W_A400_DEPLOY_20261123 (SHA 53/53 verified).
# The policy contract is frozen by the delivery: 58 obs / 12 leg actions,
# leg-major joint order, wheels from an analytic vx/wz differential inside the
# controller, leg/wheel 5 Hz filters, legs 55/2, wheels 0/2.
#
# Deployment stand (operator decision 2026-11-23): the A-rise is the measured
# factory ai_stand_up tape at legs 200/4 / wheels 0/0.5, followed by the
# automatic 5 s blend to the 55/2 standing contract; B then starts the bounded
# zero-command handoff. That is the AS2W_FACTORY_STAND_CONTRACT target below.
set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for unitree58v4")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

option(AS2W_UNITREE58V4_PUBLISH "Build the gated A400 FSM publisher" OFF)
option(AS2W_UNITREE58V4_ZERO_B_TRIAL "Allow one bounded A400 zero-B cycle" OFF)
option(AS2W_UNITREE58V4_FACTORY_STAND "A-rise = measured factory tape 200/4 -> 55/2 (the deployable target)" OFF)
option(AS2W_UNITREE58V4_JOY "Also build the bounded A400 joystick candidate" OFF)
option(AS2W_UNITREE58V4_LP "Deployment-side 40 ms leg-target lowpass candidate (new execution contract)" OFF)
option(AS2W_UNITREE58V4_JOY_LP "A400 joystick + 40 ms leg-target lowpass combined candidate" OFF)
option(AS2W_UNITREE58V4_WIDE "A400 wide-envelope joystick (vx .60 / vy .45 / yaw .30) + 40 ms LP candidate" OFF)
if((AS2W_UNITREE58V4_ZERO_B_TRIAL OR AS2W_UNITREE58V4_JOY OR AS2W_UNITREE58V4_JOY_LP) AND NOT AS2W_UNITREE58V4_PUBLISH)
  message(FATAL_ERROR "AS2W_UNITREE58V4_ZERO_B_TRIAL/JOY/JOY_LP require AS2W_UNITREE58V4_PUBLISH")
endif()

# Offline core (no DDS): controller library + DDS-free replay.
add_library(as2w_unitree58v4 unitree58v4_controller.cpp)
target_compile_definitions(as2w_unitree58v4 PRIVATE AS2W_UNITREE58_LP5=1)
target_include_directories(as2w_unitree58v4 PUBLIC
  . "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_unitree58v4 PUBLIC "${ort_library}" yaml-cpp)

add_executable(as2w_unitree58v4_replay unitree58v4_replay.cpp)
target_link_libraries(as2w_unitree58v4_replay PRIVATE as2w_unitree58v4)

if(AS2W_UNITREE58V4_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)

  # Delivery-equivalent zero-B build (kept for parity with the delivered bin).
  add_executable(as2w_unitree58v4_lp5_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_unitree58v4_lp5_publish PRIVATE
    AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  target_link_libraries(as2w_unitree58v4_lp5_publish PRIVATE
    as2w_unitree58v4 unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME unitree58v4-startup-audit COMMAND as2w_unitree58v4_lp5_publish
      "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map" --offline-audit)
  endif()

  if(AS2W_UNITREE58V4_FACTORY_STAND)
    # DEPLOYABLE TARGET: A/FixStand = measured factory tape at 200/4 on the
    # factory pose, automatic 5 s gain blend to 55/2, B = 2 s zero handoff +
    # bounded zero-command policy hold. AS2W_FACTORY_STAND_CONTRACT also makes
    # the shared publisher convert the stored pose constants into the hip frame
    # declared by config/unitree58_measured.map (hips +1).
    add_executable(as2w_unitree58v4_factory_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_unitree58v4_factory_publish PRIVATE
      AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
    target_link_libraries(as2w_unitree58v4_factory_publish PRIVATE
      as2w_unitree58v4 unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME unitree58v4-factory-startup-audit
        COMMAND as2w_unitree58v4_factory_publish
        "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --offline-audit)
    endif()
  endif()

  if(AS2W_UNITREE58V4_JOY)
    # Bounded joystick candidate: LY vx / LX vy / RX wz inside deploy.yaml,
    # sticks live only during the single bounded B cycle.
    add_executable(as2w_unitree58v4_joy_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_unitree58v4_joy_publish PRIVATE
      AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_UNITREE58_JOY=1
      AS2W_FACTORY_STAND_CONTRACT=1)
    target_link_libraries(as2w_unitree58v4_joy_publish PRIVATE
      as2w_unitree58v4 unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME unitree58v4-joy-startup-audit
        COMMAND as2w_unitree58v4_joy_publish
        "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --offline-audit)
    endif()
  endif()

  if(AS2W_UNITREE58V4_LP)
    # Deployment-side 40 ms leg-target lowpass candidate (2026-11-23). This is
    # a NEW execution contract: the trained loop already has a 5 Hz controller
    # filter, so the extra lag must go through its own zero-B comparison.
    add_executable(as2w_unitree58v4_lp_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_unitree58v4_lp_publish PRIVATE
      AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1
      AS2W_ENABLE_POLICY_LOWPASS=1 AS2W_UNITREE58_LOWPASS_CANDIDATE=1)
    target_link_libraries(as2w_unitree58v4_lp_publish PRIVATE
      as2w_unitree58v4 unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME unitree58v4-lp-startup-audit
        COMMAND as2w_unitree58v4_lp_publish
        "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --policy-lowpass-ms 40 --offline-audit)
    endif()
  endif()

  if(AS2W_UNITREE58V4_JOY_LP)
    # A400 joystick + 40 ms leg-target lowpass (2026-11-23). Bounded
    # forward/back (LY, +-0.10) and left/right (LX, +-0.05); RX/yaw is not
    # mapped. Same A-rise/B chain as the other A400 candidates.
    add_executable(as2w_unitree58v4_joy_lp_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_unitree58v4_joy_lp_publish PRIVATE
      AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1
      AS2W_UNITREE58_JOY=1 AS2W_ENABLE_POLICY_LOWPASS=1
      AS2W_UNITREE58_LOWPASS_CANDIDATE=1)
    target_link_libraries(as2w_unitree58v4_joy_lp_publish PRIVATE
      as2w_unitree58v4 unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME unitree58v4-joy-lp-startup-audit
        COMMAND as2w_unitree58v4_joy_lp_publish
        "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --vx-limit 0.10 --vy-limit 0.05 --wz-limit 0.10
        --policy-lowpass-ms 40 --offline-audit)
    endif()
  endif()

  if(AS2W_UNITREE58V4_WIDE)
    # Wide-envelope candidate (2026-11-23 operator decision): vx +-0.60,
    # vy +-0.45 (CLI), yaw +-0.30, plus the 40 ms leg lowpass. Uses
    # models/unitree58-v4x/deploy-wide.yaml at runtime; the controller
    # hard-checks vx<=0.60 / wz<=0.60.
    add_executable(as2w_unitree58v4_wide_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_unitree58v4_wide_publish PRIVATE
      AS2W_POLICY_UNITREE58=1 AS2W_UNITREE58_LP5=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1
      AS2W_UNITREE58_JOY=1 AS2W_UNITREE58_YAW=1
      AS2W_ENABLE_POLICY_LOWPASS=1 AS2W_UNITREE58_LOWPASS_CANDIDATE=1)
    target_link_libraries(as2w_unitree58v4_wide_publish PRIVATE
      as2w_unitree58v4 unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME unitree58v4-wide-startup-audit
        COMMAND as2w_unitree58v4_wide_publish
        "${CMAKE_SOURCE_DIR}/models/unitree58-v4x/deploy-wide.yaml"
        "${CMAKE_SOURCE_DIR}/config/unitree58_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --vx-limit 0.60 --vy-limit 0.45 --wz-limit 0.30
        --policy-lowpass-ms 40 --offline-audit)
    endif()
  endif()
endif()
