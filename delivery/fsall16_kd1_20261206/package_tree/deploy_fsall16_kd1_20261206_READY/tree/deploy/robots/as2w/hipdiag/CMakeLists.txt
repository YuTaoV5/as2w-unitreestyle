cmake_minimum_required(VERSION 3.16)
project(as2w_hipdiag_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(yaml-cpp REQUIRED)

# Base library: deterministic T2 55/2 hold target set + the audited
# single-hip sweep plan loader/auditor. No ONNX dependency (hipdiag is a
# diagnostics controller, not a learned policy).
add_library(as2w_hipdiag hipdiag_controller.cpp)
target_include_directories(as2w_hipdiag PUBLIC .)
target_link_libraries(as2w_hipdiag PUBLIC yaml-cpp)
if(NOT MSVC)
  target_compile_options(as2w_hipdiag PRIVATE -Wall -Wextra -Wpedantic)
endif()

# Standalone plan re-audit tool (read-only, no DDS): session preflight that
# runs the exact publisher-side auditor against an actual plan CSV.
add_executable(as2w_hipdiag_plan_audit hipdiag_plan_audit.cpp)
target_link_libraries(as2w_hipdiag_plan_audit PRIVATE as2w_hipdiag)

# Gated publisher: the static P55 cells run --stand-trial (the shared FSM
# FixedStand flow; the controller is never stepped), the hip-sweep cell
# runs one bounded zero-B cycle with an audited sweep plan. A/Y/X
# semantics come from the shared publisher; sticks never command motion.
option(AS2W_HIPDIAG_PUBLISH "Build the gated hipdiag publisher" OFF)
if(AS2W_HIPDIAG_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_hipdiag_publish ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_hipdiag_publish PRIVATE
    AS2W_POLICY_HIPDIAG=1
    AS2W_ENABLE_POLICY_STAND_TRIAL=1
    AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
  target_link_libraries(as2w_hipdiag_publish PRIVATE
    as2w_hipdiag unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME hipdiag-startup-audit COMMAND as2w_hipdiag_publish
      "${CMAKE_SOURCE_DIR}/models/hipdiag/deploy.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()

# P85D variant (MODE_CONTROL_CONTRACT row P85D-S): the same stand-trial flow
# with the 85/3.2 leg PD (getup1199/T15-STIFF precedent; 85/2 never built).
# A SEPARATE library + binary so the gain set is pinned at build time: this
# target cannot load the 55/2 yaml (gain audit) and cannot run the sweep
# cells (no zero-B define + explicit session-shape rejection). Static
# stand-trial only; leg tau/pd warn 45 / hard 50 Nm.
option(AS2W_HIPDIAG_P85D_PUBLISH "Build the gated hipdiag P85D (85/3.2 leg PD) publisher (static stand-trial only)" OFF)
if(AS2W_HIPDIAG_P85D_PUBLISH)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_library(as2w_hipdiag_p85d hipdiag_controller.cpp)
  target_compile_definitions(as2w_hipdiag_p85d PRIVATE AS2W_HIPDIAG_P85D=1)
  target_link_libraries(as2w_hipdiag_p85d PUBLIC yaml-cpp)
  if(NOT MSVC)
    target_compile_options(as2w_hipdiag_p85d PRIVATE -Wall -Wextra -Wpedantic)
  endif()
  add_executable(as2w_hipdiag_publish_p85d ../common/as2w_publish.cpp)
  target_compile_definitions(as2w_hipdiag_publish_p85d PRIVATE
    AS2W_POLICY_HIPDIAG=1
    AS2W_ENABLE_POLICY_STAND_TRIAL=1
    AS2W_HIPDIAG_P85D=1)
  target_link_libraries(as2w_hipdiag_publish_p85d PRIVATE
    as2w_hipdiag_p85d unitree_sdk2 Threads::Threads)
  if(BUILD_TESTING)
    add_test(NAME hipdiag-p85d-startup-audit COMMAND as2w_hipdiag_publish_p85d
      "${CMAKE_SOURCE_DIR}/models/hipdiag/deploy-p85d.yaml"
      "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
  endif()
endif()
