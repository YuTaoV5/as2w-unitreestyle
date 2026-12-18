cmake_minimum_required(VERSION 3.16)
project(as2w_factorystand_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# AS2-W factorystand: fixed stand-up control (2026-11-23).
#
# The shared publisher (../common/as2w_publish.cpp, built with
# AS2W_POLICY_FACTORYSTAND + AS2W_FACTORY_STAND) implements the FSM:
#   A  : replay the measured factory ai_stand_up rise tape at legs 200/4,
#        wheels 0/0.5, on the factory stand pose
#   B  : smoothstep blend of the leg PD to the configured end gains
#        (models/factorystand/deploy.yaml stand_target_kp/kd, default 55/2;
#        --stand-target-kp/--stand-target-kd override per session)
#   Y  : FixSquat -> Passive
# B is a gain-transition trigger, not a policy handoff: this build has no
# policy and no ONNX dependency.
#
#   AS2W_FACTORYSTAND          : build this directory (root option)
#   AS2W_FACTORYSTAND_PUBLISH  : the gated publisher (needs unitree_sdk2)
option(AS2W_FACTORYSTAND_PUBLISH "Build the gated factorystand publisher" OFF)

add_library(as2w_factorystand factorystand_controller.cpp)
target_include_directories(as2w_factorystand PUBLIC .)
target_link_libraries(as2w_factorystand PUBLIC yaml-cpp)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(as2w_factorystand PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(AS2W_FACTORYSTAND_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_factorystand_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_factorystand_publish PRIVATE
    AS2W_POLICY_FACTORYSTAND=1 AS2W_FACTORY_STAND=1
    AS2W_ENABLE_POLICY_STAND_TRIAL=1)
  target_link_libraries(as2w_factorystand_publish PRIVATE
    as2w_factorystand unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME factorystand-startup-audit
      COMMAND as2w_factorystand_publish
        "${CMAKE_SOURCE_DIR}/models/factorystand/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map"
        --stand t2 --stand-trial --interp-sec 3 --squat-sec 4
        --stand-trajectory "${CMAKE_SOURCE_DIR}/models/factorystand/stand_trajectory_official.csv"
        --offline-audit)
  endif()
endif()
