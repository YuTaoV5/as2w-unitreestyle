cmake_minimum_required(VERSION 3.16)
project(as2w_r2000a_deploy LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(ONNXRUNTIME_ROOT "" CACHE PATH "Extracted ONNX Runtime package")
if(NOT ONNXRUNTIME_ROOT)
  message(FATAL_ERROR "Set ONNXRUNTIME_ROOT for R2000A")
endif()

find_package(yaml-cpp REQUIRED)
find_library(ort_library NAMES onnxruntime libonnxruntime.so.1
  PATHS "${ONNXRUNTIME_ROOT}/lib" NO_DEFAULT_PATH REQUIRED)

# The as2w_residual_run2000a delivery (bundle 2026-11-20) ships the complete
# composite actor (base + gate*0.24*residual, final clip) inside the ONNX
# graph; the runtime wrapper (10 Hz leg / 5 Hz wheel one-poles, vx/0.086
# analytic wheel chain, 0.02 deadband, reset(leg_q) entry, gravity_z >
# -0.52 kill switch) lives in r2000a_controller.cpp and every constant is
# hard-validated by load_config() against the delivery contract. The
# library below is the ONLY runtime implementation and is always paired
# with its parity chain: tools/r2000a_parity.py (ONNX-vs-numpy, done) and
# tools/r2000a_cpp_parity.py (this C++ replay vs the delivered
# sensor_tape.json, all 960 frames, 5e-5 tolerance).
option(AS2W_R2000A_JOYSTICK_CANDIDATE "Build bounded R2000A joystick trial candidate" OFF)
option(AS2W_R2000A_PUBLISH "Build the gated R2000A FSM publisher" OFF)
if(AS2W_R2000A_JOYSTICK_CANDIDATE)
  add_library(as2w_r2000a_joystick r2000a_controller.cpp)
  target_compile_definitions(as2w_r2000a_joystick PRIVATE AS2W_R2000A_JOYSTICK_CANDIDATE=1)
  target_include_directories(as2w_r2000a_joystick PUBLIC . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_r2000a_joystick PUBLIC "${ort_library}" yaml-cpp)
  # The tape replay compiles the controller a SECOND time with
  # AS2W_R2000A_REPLAY_TESTING so it can splice the recorded low-pass state
  # at the 16 fixture boundaries (the tape has holes there); the
  # field/publish binary links the macro-free library above and can never
  # call the hook.
  add_executable(as2w_r2000a_replay r2000a_replay.cpp r2000a_controller.cpp)
  target_compile_definitions(as2w_r2000a_replay PRIVATE AS2W_R2000A_REPLAY_TESTING=1)
  target_include_directories(as2w_r2000a_replay PRIVATE . "${ONNXRUNTIME_ROOT}/include" ../../../include)
  target_link_libraries(as2w_r2000a_replay PRIVATE "${ort_library}" yaml-cpp)
  if(AS2W_R2000A_PUBLISH)
    find_package(unitree_sdk2 CONFIG REQUIRED)
    find_package(Threads REQUIRED)
    add_executable(as2w_r2000a_joystick_publish ../common/as2w_publish.cpp)
    target_compile_definitions(as2w_r2000a_joystick_publish PRIVATE
      AS2W_POLICY_R2000A=1 AS2W_R2000A_JOYSTICK_CANDIDATE=1
      AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1)
    target_link_libraries(as2w_r2000a_joystick_publish PRIVATE
      as2w_r2000a_joystick unitree_sdk2 Threads::Threads)
    if(BUILD_TESTING)
      add_test(NAME r2000a-joystick-startup-audit COMMAND as2w_r2000a_joystick_publish
        "${CMAKE_SOURCE_DIR}/models/r2000a/deploy.yaml"
        "${CMAKE_SOURCE_DIR}/config/r152_measured.map" --offline-audit)
    endif()
  endif()
endif()
