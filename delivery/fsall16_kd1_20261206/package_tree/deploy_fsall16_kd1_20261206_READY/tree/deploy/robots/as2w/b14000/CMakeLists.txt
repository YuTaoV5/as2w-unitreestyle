cmake_minimum_required(VERSION 3.16)
project(as2w_b14000_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for B14000")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# AS2W_V7.5_24000 (delivery 2026-11-30): single actor that rises from the
# quadruped ready pose onto the two rear wheels and holds with a fixed zero
# command. obs53 -> action16, 50 Hz, no filter/ramp/wheel lock, PLUS the V6.6
# explicit front-wheel action mask (policy order 12/13 zeroed after the
# clip, before the history). Every contract constant is hard-validated in
# load_config(); the deployment additions (empty-command guard,
# reared-posture guard) are inert unless the controller is armed and are
# asserted by --offline-audit.
#
#   AS2W_B14000            : build this directory (root option)
#   AS2W_B14000_CANDIDATE  : controller library + tape replay for parity
#   AS2W_B14000_FACTORY_STAND: B14000 policy on the 2026-11-23 factorystand
#                             A-rise (measured tape 200/4 -> 5 s -> 55/2),
#                             B = the V66 rise. THE ONLY maintained B14000
#                             publish target (mirrors rise63-factory; no
#                             hold/official-stand variants exist).
option(AS2W_B14000_CANDIDATE "Build the B14000 controller library and replay tool" OFF)
option(AS2W_B14000_FACTORY_STAND "B14000 policy on the factorystand A-rise (measured tape 200/4 -> 5 s -> 55/2), B = b14000" OFF)
if(AS2W_B14000_CANDIDATE)
  add_library(as2w_b14000_controller STATIC b14000_controller.cpp)
  target_compile_definitions(as2w_b14000_controller PRIVATE AS2W_B14000_CANDIDATE=1)
  target_include_directories(as2w_b14000_controller PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_b14000_controller PUBLIC "${ort_library}" yaml-cpp)

  # Replay compiles the controller a SECOND time with
  # AS2W_B14000_REPLAY_TESTING so the seeded parity can inject the tape's
  # recorded previous_action each frame; the field binary links the
  # macro-free library and can never call that hook.
  add_executable(as2w_b14000_replay b14000_replay.cpp b14000_controller.cpp)
  target_compile_definitions(as2w_b14000_replay PRIVATE AS2W_B14000_REPLAY_TESTING=1)
  target_include_directories(as2w_b14000_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_b14000_replay PRIVATE "${ort_library}" yaml-cpp)

  if(AS2W_B14000_FACTORY_STAND)
    # 2026-11-25: the V66 policy on the factorystand A-rise contract (the
    # standard controller-衔接 rise since 2026-11-24). The policy contract
    # (53 obs / 16 act with the front-wheel mask, 40/1 legs, 0.5 s handoff,
    # RiseDescend) is unchanged from the RISE63 deployment shape; A/FixStand
    # is the measured ai_stand_up tape at 200/4 followed by the 5 s blend to
    # the 55/2 stand. Field guard profile: RELAXED for the first outdoor
    # field verification (operator decision 2026-11-25) -- warn levels sit
    # above the delivered-tape transients and are log-only; hard levels only
    # catch runaway. The session CSVs (LOW_SAMPLE 500 Hz incl. tau_est +
    # DEBUG_LOWCMD + DEBUG_POLICY) are the dataset for re-deriving the
    # envelope after the field run.
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_b14000_factory_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_b14000_factory_publish PRIVATE
      AS2W_POLICY_B14000=1 AS2W_B14000_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
    target_link_libraries(as2w_b14000_factory_publish PRIVATE
      as2w_b14000_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME b14000-factory-startup-audit
        COMMAND as2w_b14000_factory_publish
        "${CMAKE_SOURCE_DIR}/models/b14000/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --offline-audit)
    endif()

    # 2026-11-25 HOLD200 field variant (operator decision): A rises and holds on
    # the measured factory 200/4 with NO 5 s blend to 55/2; B switches the legs
    # to the delivered policy 40/1 in the same frame and publishes the policy
    # q targets directly (no handoff blend). Wheels keep the factory 0/0.5
    # velocity servo. This is a SEPARATE executable/build directory -- the
    # validated default factory target above is untouched.
    add_executable(as2w_b14000_hold200_factory_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_b14000_hold200_factory_publish PRIVATE
      AS2W_POLICY_B14000=1 AS2W_B14000_ZERO_B_TRIAL=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1
      AS2W_B14000_HOLD200=1)
    target_link_libraries(as2w_b14000_hold200_factory_publish PRIVATE
      as2w_b14000_controller unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME b14000-hold200-startup-audit
        COMMAND as2w_b14000_hold200_factory_publish
        "${CMAKE_SOURCE_DIR}/models/b14000/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
        --stand t2 --zero-b-trial
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
        --offline-audit)
    endif()
  endif()
endif()
