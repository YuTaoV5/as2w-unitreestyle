cmake_minimum_required(VERSION 3.16)
project(as2w_c1glide_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for C1GLIDE")
endif()

find_package(yaml-cpp REQUIRED)
find_package(unitree_sdk2 CONFIG REQUIRED)
find_package(Threads REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# C1GLIDE (2026-11-26): ONE binary, ONE operator session, TWO policies.
#   A   = factorystand measured ai_stand_up rise (200/4 held, no 55/2 blend)
#   B#1 = C1-9000 rear-wheel rise        (<= 10 s, direct takeover)
#   B#2 = glide-26000 rear-wheel gliding (<= 60 s, |vx|<=0.5 m/s, |wz|<=0.5 rad/s)
#   Y   = FixSquat, X = emergency.
# Both controllers are linked into the publisher; the FSM owns the handover.
# Each stage keeps its own delivered contract (25/0.8 legs, 0/0.5 wheels) and
# the takeover is same-frame (2026-11-25 standard: no target/gain blend).
add_executable(as2w_c1glide_factory_publish
  ../common/as2w_publish.cpp
  ../c1_9000/c1_9000_controller.cpp
  ../glide/glide_controller.cpp)
target_compile_definitions(as2w_c1glide_factory_publish PRIVATE
  AS2W_POLICY_C1GLIDE=1 AS2W_B14000_ZERO_B_TRIAL=1
  AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1)
target_include_directories(as2w_c1glide_factory_publish PRIVATE
  ../c1_9000 ../glide "${ONNXRUNTIME_ROOT}/include" ../../../include)
target_link_libraries(as2w_c1glide_factory_publish PRIVATE
  "${ort_library}" yaml-cpp unitree_sdk2 Threads::Threads)

if(BUILD_TESTING)
  add_test(NAME c1glide-factory-startup-audit
    COMMAND as2w_c1glide_factory_publish
    "${CMAKE_SOURCE_DIR}/models/c1_9000/deploy.yaml"
    "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
    --stand t2 --zero-b-trial
    --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
    --offline-audit)
endif()
