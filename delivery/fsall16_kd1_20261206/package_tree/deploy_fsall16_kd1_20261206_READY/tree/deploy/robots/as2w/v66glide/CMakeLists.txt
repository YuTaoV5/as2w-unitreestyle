cmake_minimum_required(VERSION 3.16)
project(as2w_v66glide_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for V66GLIDE")
endif()

find_package(yaml-cpp REQUIRED)
find_package(unitree_sdk2 CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# V66GLIDE (2026-11-26 v2 delivery): ONE binary, ONE operator session, TWO
# policies -- the same two-stage chain as C1GLIDE with the V6.6 B14000 rise as
# stage 1.
#   A   = factorystand measured ai_stand_up rise (200/4 held, no 55/2 blend)
#   B#1 = B14000 rear-wheel rise          (<= 10 s, direct takeover, legs 40/1)
#   B#2 = glide-26000 rear-wheel gliding  (<= 60 s, |vx| window 0.30..0.50 m/s,
#                                          |wz| <= 0.5 rad/s)
#   Y   = FixSquat, X = emergency.
# Both deliveries are byte-identical to the packages already verified
# (B14000: 2026-11-25 S0..S3 + two real-robot sessions; glide: 2026-11-26 S1
# parity PASS), so this target only adds the chain glue.
# Deployment-layer additions, all asserted by --offline-audit:
#   * the rise stage CLAMPS the published rear-wheel target to +-5 rad/s
#     (~0.43 m/s) -- the 2026-11-26 15:28 field run wheelied the robot onto its
#     back at an unclamped 53 rad/s;
#   * the glide stick maps into the 0.30..0.50 m/s window (floor + ceiling);
#   * reared-posture guard exemption is 4.5 s (the rise itself).
add_executable(as2w_v66glide_factory_publish
  ../common/as2w_publish.cpp
  ../b14000/b14000_controller.cpp
  ../glide/glide_controller.cpp)
target_compile_definitions(as2w_v66glide_factory_publish PRIVATE
  AS2W_POLICY_V66GLIDE=1 AS2W_B14000_ZERO_B_TRIAL=1
  AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
target_include_directories(as2w_v66glide_factory_publish PRIVATE
  ../b14000 ../glide "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_v66glide_factory_publish PRIVATE
  "${ort_library}" yaml-cpp unitree_sdk2 Threads::Threads)

if(BUILD_TESTING)
  add_test(NAME v66glide-factory-startup-audit
    COMMAND as2w_v66glide_factory_publish
    "${CMAKE_SOURCE_DIR}/models/b14000/deploy.yaml"
    "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
    --stand t2 --zero-b-trial
    --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
    --offline-audit)
endif()
