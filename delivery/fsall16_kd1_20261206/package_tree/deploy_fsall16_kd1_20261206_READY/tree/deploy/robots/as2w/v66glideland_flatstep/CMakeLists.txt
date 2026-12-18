cmake_minimum_required(VERSION 3.16)
project(as2w_v66glideland_flatstep_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for V66GLIDELAND_FLATSTEP")
endif()

find_package(yaml-cpp REQUIRED)
find_package(unitree_sdk2 CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# V66GLIDELAND_FLATSTEP (2026-11-27): ONE binary, ONE operator session, FOUR
# delivered strategies.
#   A     = factorystand measured ai_stand_up rise (200/4 held, no blend)
#   start = FLATSTEP v9 stepping (57 obs / 16 act, legs 55/2, wheels 0/2,
#           3 axes live; start AGAIN = ReturnStand four-foot stand)
#   B     = AS2W V7.5 rear-wheel rise, direct takeover (<= 10 s); the glide
#           is entered AUTOMATICALLY kAutoGlideSeconds (2 s) after the reared
#           stance settles (B still switches immediately)
#   glide = glide-26000 (no time cap, |vx| window 0.30..0.50 m/s, |wz| <= 0.5)
#   Y     = land-19a.10 landing (<= 10 s), only at zero speed and inside the
#           reared band -> LandHold four-wheel hold; Y again = FixSquat
#   X     = emergency passive in any state
#
# The first three stages are byte-identical to build-v66glideland-factory
# (accepted on the robot 2026-11-26): same sources, same gains, same
# protection table, `active_policy` still b14000. AS2W_POLICY_FLATSTEP is
# DELIBERATELY NOT defined -- the four-in-one marker derives
# AS2W_POLICY_FLATSTEP_COEXIST for the FLATSTEP mechanism only, so the
# kFieldSafety cascade keeps selecting the 2026-11-25 B14000 profile.
add_executable(as2w_v66glideland_flatstep_factory_publish
  ../common/as2w_publish.cpp
  ../b14000/b14000_controller.cpp
  ../glide/glide_controller.cpp
  ../land/land_controller.cpp
  ../flatstep/flatstep_controller.cpp)
target_compile_definitions(as2w_v66glideland_flatstep_factory_publish PRIVATE
  AS2W_POLICY_V66GLIDELAND_FLATSTEP=1 AS2W_B14000_ZERO_B_TRIAL=1
  AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
target_include_directories(as2w_v66glideland_flatstep_factory_publish PRIVATE
  ../b14000 ../glide ../land ../flatstep "${ONNXRUNTIME_ROOT}/include"
  ../../../include)
target_link_libraries(as2w_v66glideland_flatstep_factory_publish PRIVATE
  "${ort_library}" yaml-cpp unitree_sdk2 Threads::Threads)

if(BUILD_TESTING)
  add_test(NAME v66glideland-flatstep-factory-startup-audit
    COMMAND as2w_v66glideland_flatstep_factory_publish
    "${CMAKE_SOURCE_DIR}/models/b14000/deploy.yaml"
    "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
    --stand t2 --zero-b-trial
    --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
    --glide-model "${CMAKE_SOURCE_DIR}/models/glide/deploy.yaml"
    --land-model "${CMAKE_SOURCE_DIR}/models/land/deploy.yaml"
    --flatstep-model "${CMAKE_SOURCE_DIR}/models/flatstep/deploy.yaml"
    --offline-audit)
endif()

# ── BANK5900 HIGH-SPEED variant (2026-11-28) ────────────────────────────────
# Same FSM, same rise/glide/land stages and constants; policy 4 carries the
# 2026-11-28 bank5900 weights out of models/flatstep_hs/ on a wider envelope
# (AS2W_FLATSTEP_HS_ENVELOPE: 2.175 / 0.45 / 1.05), with an envelope-scaled
# wheel runaway catch and a training-rate command shaper.
# OFF by default so the accepted four-in-one build stays exactly as it was
# (same binary, same 8 tests).
if(AS2W_FLATSTEP_HS)
  add_executable(as2w_v66glideland_flatstep_hs_publish
    ../common/as2w_publish.cpp
    ../b14000/b14000_controller.cpp
    ../glide/glide_controller.cpp
    ../land/land_controller.cpp
    ../flatstep/flatstep_controller.cpp)
  target_compile_definitions(as2w_v66glideland_flatstep_hs_publish PRIVATE
    AS2W_POLICY_V66GLIDELAND_FLATSTEP=1 AS2W_FLATSTEP_HS_ENVELOPE=1
    AS2W_B14000_ZERO_B_TRIAL=1 AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1
    AS2W_FACTORY_STAND_CONTRACT=1)
  target_include_directories(as2w_v66glideland_flatstep_hs_publish PRIVATE
    ../b14000 ../glide ../land ../flatstep "${ONNXRUNTIME_ROOT}/include"
    ../../../include)
  target_link_libraries(as2w_v66glideland_flatstep_hs_publish PRIVATE
    "${ort_library}" yaml-cpp unitree_sdk2 Threads::Threads)

  if(BUILD_TESTING)
    add_test(NAME v66glideland-flatstep-hs-startup-audit
      COMMAND as2w_v66glideland_flatstep_hs_publish
      "${CMAKE_SOURCE_DIR}/models/b14000/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
      --stand t2 --zero-b-trial
      --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
      --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
      --glide-model "${CMAKE_SOURCE_DIR}/models/glide/deploy.yaml"
      --land-model "${CMAKE_SOURCE_DIR}/models/land/deploy.yaml"
      --flatstep-model "${CMAKE_SOURCE_DIR}/models/flatstep_hs/deploy.yaml"
      --offline-audit)
  endif()
endif()
