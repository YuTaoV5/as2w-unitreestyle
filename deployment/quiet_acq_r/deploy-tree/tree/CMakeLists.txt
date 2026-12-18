cmake_minimum_required(VERSION 3.16)
project(cpp_deploy_as2w LANGUAGES CXX)

add_library(as2w_policy src/policy.cpp)
target_compile_features(as2w_policy PUBLIC cxx_std_17)
target_include_directories(as2w_policy PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}/src")
if(MSVC)
  target_compile_options(as2w_policy PRIVATE /W4)
else()
  target_compile_options(as2w_policy PRIVATE -Wall -Wextra -Wpedantic)
endif()

add_executable(as2w_deploy src/main.cpp)
target_link_libraries(as2w_deploy PRIVATE as2w_policy)

add_executable(as2w_bench src/benchmark.cpp)
target_link_libraries(as2w_bench PRIVATE as2w_policy)

include(CTest)
if(BUILD_TESTING)
  foreach(name recovery-r09 recovery-r12 recovery-r13 stairs-r14 stairs-r17-2000 stairs-r17-3000)
    add_test(NAME ${name} COMMAND as2w_deploy verify
      "${CMAKE_CURRENT_SOURCE_DIR}/models/${name}.bin"
      "${CMAKE_CURRENT_SOURCE_DIR}/models/${name}.fixture")
  endforeach()
  add_executable(as2w_controller_test src/controller_test.cpp)
  target_link_libraries(as2w_controller_test PRIVATE as2w_policy)
  add_test(NAME controller COMMAND as2w_controller_test
    "${CMAKE_CURRENT_SOURCE_DIR}/models/recovery-r12.bin"
    "${CMAKE_CURRENT_SOURCE_DIR}/models/stairs-r17-3000.bin")
endif()

option(AS2W_WITH_SDK2 "Build AS2 SDK2 read-only and high-level diagnostic tool" OFF)
if(AS2W_WITH_SDK2)
  find_package(unitree_sdk2 CONFIG REQUIRED)
  find_package(Threads REQUIRED)
  add_executable(as2w_sdk2 deploy/robots/as2w/src/diagnostics.cpp)
  target_link_libraries(as2w_sdk2 PRIVATE as2w_policy unitree_sdk2 Threads::Threads)
  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(as2w_sport_gamepad deploy/robots/as2w/src/sport_gamepad.cpp)
    target_link_libraries(as2w_sport_gamepad PRIVATE unitree_sdk2 Threads::Threads)
    target_compile_features(as2w_sport_gamepad PRIVATE cxx_std_17)
  endif()
endif()

option(AS2W_R41 "Build the R41 ONNX stairs controller (needs -DONNXRUNTIME_ROOT and yaml-cpp)" OFF)
if(AS2W_R41)
  add_subdirectory(deploy/robots/as2w/r41)
endif()

option(AS2W_R152 "Build the R152 ONNX stairs controller (needs -DONNXRUNTIME_ROOT and yaml-cpp)" OFF)
if(AS2W_R152)
  add_subdirectory(deploy/robots/as2w/r152)
endif()

option(AS2W_R214 "Build the R214 ONNX stairs controller (read-only targets)" OFF)
if(AS2W_R214)
  add_subdirectory(deploy/robots/as2w/r214)
endif()

option(AS2W_R249 "Build the R249 flat low-speed ONNX controller" OFF)
if(AS2W_R249)
  add_subdirectory(deploy/robots/as2w/r249)
endif()

option(AS2W_R270 "Build the R270 history ONNX controller" OFF)
if(AS2W_R270)
  add_subdirectory(deploy/robots/as2w/r270)
endif()

option(AS2W_R284 "Build the R284 zero-wheel-memory ONNX controller" OFF)
if(AS2W_R284)
  add_subdirectory(deploy/robots/as2w/r284)
endif()

option(AS2W_R1199 "Build the R1199 zero-command candidate controller" OFF)
if(AS2W_R1199)
  add_subdirectory(deploy/robots/as2w/r1199)
endif()

option(AS2W_R4000 "Build the R4000 rolling-4000 candidate controller" OFF)
if(AS2W_R4000)
  add_subdirectory(deploy/robots/as2w/r4000)
endif()

# 2026-11-27 himloco-strict model_15600 bounded joystick candidate
# (delivery AS2W_HIMSTRICT_15600_DEPLOY_20261127). A PEER of
# r2000a/r4000: own CMakeLists, library, model dir and publisher branch;
# enabling this option cannot change what an existing build directory
# produces. policy_contract.onnx ONLY (permutation baked; policy_raw.onnx
# must never reach hardware).
option(AS2W_HIMSTRICT "Build the HIMSTRICT 15600 candidate controller" OFF)
if(AS2W_HIMSTRICT)
  add_subdirectory(deploy/robots/as2w/himstrict)
endif()

# 2026-11-30 STAIR20 (delivery AS2W_STAIR_20CM_H20LF_DEPLOY_20261130): the
# 20 cm x 9 straight-stairs wheeled policy (342 = 57x6 wheel-feedback obs /
# 16 act). A PEER of himstrict/r2000a: own CMakeLists, library, model dir and
# publisher branch; enabling this option cannot change what an existing build
# directory produces. policy_20cm.onnx ONLY (estimator mask, leg alpha and
# wheel cap are baked into the graph). Standalone single-policy test: NOT part
# of any multi-policy state machine.
option(AS2W_STAIR20 "Build the STAIR20 20 cm stairs candidate controller" OFF)
if(AS2W_STAIR20)
  add_subdirectory(deploy/robots/as2w/stair20)
endif()

# 2026-11-30 HS6100 (delivery 高速-as2w-bank6100-hsctl-d-20261130): bank_6100
# high-speed start/stop rolling policy (57 obs / 16 act, no history) WITH the
# delivered deterministic control layer ("半锁腿") that was in the training loop.
# A PEER of himstrict/stair20: own CMakeLists, library, model dir and publisher
# branch; enabling this option cannot change what an existing build directory
# produces. policy.onnx ONLY (exported from d1_6100.torchscript, see
# models/hs6100/parity_onnx.json). Standalone single-policy test: NOT part of
# any multi-policy state machine.
option(AS2W_HS6100 "Build the HS6100 bank_6100 high-speed rolling candidate controller" OFF)
if(AS2W_HS6100)
  add_subdirectory(deploy/robots/as2w/hs6100)
endif()

# 2026-11-19 merged from the CPRO deploy tree: the unitree58/himloco
# subdirectories exist on the CPRO side and are not yet checked back into
# this workstation repo; the options stay OFF so a local configure is safe.
# AS2-W unitree-unified 58 obs / 12 action candidate. A PEER directory of
# armd/r1199/r4000/t15: it has its own CMakeLists, library, model dir and
# publisher branch, and it touches none of their build files — enabling this
# option cannot change what an existing armd build directory produces.
option(AS2W_UNITREE58 "Build the AS2-W unitree-unified 58 obs / 12 action candidate controller" OFF)
if(AS2W_UNITREE58)
  add_subdirectory(deploy/robots/as2w/unitree58)
endif()

# A400 / unitree-wheeldiff v4.x (delivery AS2W_A400_DEPLOY_20261123, 2026-11-23).
# Peer directory of r4000/armd: own CMakeLists, library, model dir and publisher
# branch; enabling this option cannot change any existing build directory.
option(AS2W_UNITREE58V4 "Build the A400 unitree-wheeldiff v4.x candidate (58 obs / 12 action)" OFF)
if(AS2W_UNITREE58V4)
  add_subdirectory(deploy/robots/as2w/unitree58v4)
endif()

# AS2-W HIMLoco (stair/arc, HIM estimator + actor) candidate. Peer directory of
# r4000/armd/unitree58: own CMakeLists, library, model dir and publisher branch;
# enabling this touches none of their build files.
option(AS2W_HIMLOCO "Build the AS2-W HIMLoco stair/arc candidate controller" OFF)
if(AS2W_HIMLOCO)
  add_subdirectory(deploy/robots/as2w/himloco)
endif()

option(AS2W_R2000A "Build the R2000A residual rolling candidate controller (delivery 2026-11-20)" OFF)
if(AS2W_R2000A)
  add_subdirectory(deploy/robots/as2w/r2000a)
endif()

option(AS2W_GETUP1199 "Build the getup1199 recovery deep-side candidate controller" OFF)
if(AS2W_GETUP1199)
  add_subdirectory(deploy/robots/as2w/getup1199)
endif()

# 2026-11-30 GETUP1130 (delivery AS2W_FALLRECOVERY_DUAL_DEPLOY_20261130): the
# fall-recovery pair random_getup (model_159) + push_retry (model_119), 42 obs /
# 12 leg act, 50 Hz, legs 85/3.2, with the delivered handover FSM. A PEER of
# getup1199/stair20: own CMakeLists, library, model dir and publisher branch;
# enabling this option cannot change what an existing build directory produces.
# Standalone single-policy test: no walking path, NOT part of any state machine.
option(AS2W_GETUP1130 "Build the GETUP1130 fall-recovery dual-slot candidate controller (delivery 2026-11-30)" OFF)
if(AS2W_GETUP1130)
  add_subdirectory(deploy/robots/as2w/getup1130)
endif()

# 2026-12-01 GETUP1201 (delivery AS2W_FALLRECOVERY_DUAL_DEPLOY_v1.2_20261201):
# same dual-slot fall-recovery pair as GETUP1130 but v1.2 weights/order
# (random_getup model_599, hip015 rise chain, gather-only pre-open, two-level
# joint guard, takeover ramp). SEPARATE build dir/target so the field-tested
# getup1130 binary is never overwritten; a peer, not a replacement.
option(AS2W_GETUP1201 "Build the GETUP1201 fall-recovery dual-slot v1.2 controller (delivery 2026-12-01)" OFF)
if(AS2W_GETUP1201)
  add_subdirectory(deploy/robots/as2w/getup1201)
endif()

# 2026-12-01 GETUP1201V2 (delivery AS2W_FALLRECOVERY_DUAL_DEPLOY_v1.2_20261201
# rev2): same policy as GETUP1201 (same ONNX/controller), pre-open patch v2
# (P0 thigh -> P1/P2 hip -> P3 calf -2.40, explicit 200/4, no takeover ramp).
# Separate build dir/target so neither getup1130 nor getup1201 is touched.
option(AS2W_GETUP1201V2 "Build the GETUP1201V2 fall-recovery rev2 controller (delivery 2026-12-01 rev2)" OFF)
if(AS2W_GETUP1201V2)
  add_subdirectory(deploy/robots/as2w/getup1201v2)
endif()

option(AS2W_ARMD "Build the Rob2Nav armD rolling research zero-B candidate controller" OFF)
if(AS2W_ARMD)
  add_subdirectory(deploy/robots/as2w/armd)
endif()

option(AS2W_T15 "Build the T15 layered rolling candidate controller" OFF)
if(AS2W_T15)
  add_subdirectory(deploy/robots/as2w/t15)
endif()

option(AS2W_HIPDIAG "Build the hipdiag suspended-load diagnostics controller (yaml-cpp only, no ONNX)" OFF)
if(AS2W_HIPDIAG)
  add_subdirectory(deploy/robots/as2w/hipdiag)
endif()

option(AS2W_FACTORYSTAND "Build the fixed factory stand-up controller (measured rise tape, configurable end kp/kd, no ONNX)" OFF)
if(AS2W_FACTORYSTAND)
  add_subdirectory(deploy/robots/as2w/factorystand)
endif()

option(AS2W_RISE63 "Build the RISE63 rear-wheel-stance rise controller (AS2W_V6.3, delivery 2026-11-20)" OFF)
if(AS2W_RISE63)
  add_subdirectory(deploy/robots/as2w/rise63)
endif()

option(AS2W_B14000 "Build the B14000 rear-wheel-stance rise controller (AS2W_V6.6-B14000, delivery 2026-11-25)" OFF)
if(AS2W_B14000)
  add_subdirectory(deploy/robots/as2w/b14000)
endif()

# C1GLIDE (2026-11-26): the two-stage field chain for the 1126 delivery pair --
# C1-9000 rear-wheel rise (stage 1, B#1) then glide-26000 (stage 2, B#2).
# One binary, one operator session: A = factorystand rise, B = stage 1,
# B again = stage 2, Y = squat, X = emergency. AS2W_C1_9000 and AS2W_GLIDE are
# the per-controller library switches (built by c1glide/CMakeLists.txt);
# AS2W_C1GLIDE builds the field publisher and the offline audit.
option(AS2W_C1_9000 "Build the C1-9000 rear-wheel rise controller (AS2W_V6.6-C1-9000, delivery 2026-11-26)" OFF)
if(AS2W_C1_9000)
  add_subdirectory(deploy/robots/as2w/c1_9000)
endif()

option(AS2W_GLIDE "Build the glide-26000 two-leg rear-wheel gliding controller (delivery 2026-11-26)" OFF)
if(AS2W_GLIDE)
  add_subdirectory(deploy/robots/as2w/glide)
endif()

option(AS2W_C1GLIDE "Build the two-stage C1-9000 + glide-26000 field publisher" OFF)
if(AS2W_C1GLIDE)
  add_subdirectory(deploy/robots/as2w/c1glide)
endif()

# FLATSTEP v9 (2026-11-26): 57 obs / 16 act walking+stepping policy on the
# factorystand A-rise.
option(AS2W_FLATSTEP "Build the flatstep field publisher (57 obs / 16 act)" OFF)
if(AS2W_FLATSTEP)
  add_subdirectory(deploy/robots/as2w/flatstep)
endif()

# V66GLIDE (2026-11-26 v2 delivery): the same two-stage field chain with the
# V6.6 B14000 rise as stage 1 (glide-26000 stays stage 2).
option(AS2W_V66GLIDE "Build the two-stage AS2W V7.5 + glide-26000 field publisher" OFF)
if(AS2W_V66GLIDE)
  add_subdirectory(deploy/robots/as2w/v66glide)
endif()

# LAND (2026-11-26): AS2W-landing-19a.10-31800, the two-leg -> four-wheel landing
# that ends a rear-wheel glide. Controller library (+ replay tool), linked by
# ../v66glideland/CMakeLists.txt.
option(AS2W_LAND "Build the AS2W-18b9 landing controller (land-19a.10, delivery 2026-11-26)" OFF)
if(AS2W_LAND)
  add_subdirectory(deploy/robots/as2w/land)
endif()

# V66GLIDELAND (2026-11-26 v3 delivery): the three-stage chain -- B14000 rise
# (B#1) -> glide-26000 (B#2, no time cap) -> land-19a.10 (Y) -> four-wheel hold
# (Y again = FixSquat). One binary, one operator session.
option(AS2W_V66GLIDELAND "Build the three-stage AS2W V7.5 + glide-26000 + land-19a.10 field publisher" OFF)
if(AS2W_V66GLIDELAND)
  add_subdirectory(deploy/robots/as2w/v66glideland)
endif()

# V66GLIDELAND_FLATSTEP (2026-11-27): ONE binary / ONE session for the FOUR
# delivered strategies -- A = factory 200/4 stand (tape), start = FLATSTEP v9
# stepping, B = B14000 rise then AUTOMATIC 2 s -> glide-26000, Y = land-19a.10 ->
# four-wheel hold (Y again = FixSquat). The rise/glide/land stages, their
# gains, their protection table (2026-11-25 B14000) and `active_policy` are
# inherited verbatim from the three-stage build; FLATSTEP is a fourth
# controller object used only by its own state (no global AS2W_POLICY_FLATSTEP,
# which would shadow the protection table).
option(AS2W_V66GLIDELAND_FLATSTEP "Build the four-in-one B14000 + glide + land + FLATSTEP field publisher" OFF)
# 2026-11-28: BANK5900 HIGH-SPEED variant of the same four-in-one. Adds a
# SECOND executable (policy 4 = the bank5900 weights out of models/flatstep_hs,
# envelope 2.175 / 0.45 / 1.05, envelope-scaled wheel catch, training-rate
# command shaper). OFF by default: the accepted four-in-one binary and its 8
# tests are unchanged unless this is explicitly enabled.
option(AS2W_FLATSTEP_HS "Add the BANK5900 high-speed four-in-one publisher (needs AS2W_V66GLIDELAND_FLATSTEP)" OFF)
if(AS2W_V66GLIDELAND_FLATSTEP)
  add_subdirectory(deploy/robots/as2w/v66glideland_flatstep)
endif()

# ============================================================================
# FLATSTEP SPEED-UP delivery 2026-12-04 (package as2w-flatstep-speedup-20261204).
# Three PEER entries of the flatstep v9 delivery: identical 57-obs / 16-act
# contract, gains, joint order and action decode; different ONNX weights,
# compile-time envelope caps + model_version, and a deployment-layer command
# shaper. Enabling one cannot change what any other build produces.
#   fsvx16 : |vx| <= 1.6 m/s   (brakelift model_6200)
#   fswz16 : |wz| <= 1.6 rad/s (flatstep v9 model_5500)
#   fsvy06 : |vy| <= 0.6 m/s   (fresh vy06 run)
# ============================================================================
option(AS2W_FSVX16 "Build the flatstep speed-up vx16 field publisher (|vx|<=1.6)" OFF)
if(AS2W_FSVX16)
  add_subdirectory(deploy/robots/as2w/fsvx16)
endif()

option(AS2W_FSWZ16 "Build the flatstep speed-up wz16 field publisher (|wz|<=1.6)" OFF)
if(AS2W_FSWZ16)
  add_subdirectory(deploy/robots/as2w/fswz16)
endif()

option(AS2W_FSVY06 "Build the flatstep speed-up vy06 field publisher (|vy|<=0.6)" OFF)
if(AS2W_FSVY06)
  add_subdirectory(deploy/robots/as2w/fsvy06)
endif()

# ONE-POLICY delivery 2026-12-04: a SINGLE weight contracted for the full
# vx 1.6 / vy 0.6 / wz 1.6 flatstep speed envelope. Peer of the flatstep v9
# contract; supersedes the three per-axis entries above in the merged delivery.
option(AS2W_FSALL16_KD1 "Build the ONE-policy full-envelope flatstep field publisher (1.6/0.6/1.6)" OFF)
if(AS2W_FSALL16_KD1)
  add_subdirectory(deploy/robots/as2w/fsall16_kd1)
endif()

# 2026-12-12 QUIET ACOUSTIC B (delivery deploy_quiet_acq_b_20261212, DRY_RUN_ONLY):
# reward-continued quiet weight of the fsall16_kd1 family. Contract is identical
# (57 obs / 16 act, by-type order, official stance, legs 55/2, wheels 0/1,
# same action scales / shaper / fall detector / remote timeout); ONLY the weight
# and the validated envelope changed: 0.8 / 0.45 / 0.8. Peer of fsall16_kd1:
# own CMake dir, library, model dir and publisher branch; enabling this option
# cannot change what any existing build directory produces.
option(AS2W_QUIET_ACQ_B "Build the quiet acoustic B flat policy (0.8/0.45/0.8, DRY_RUN_ONLY)" OFF)
if(AS2W_QUIET_ACQ_B)
  add_subdirectory(deploy/robots/as2w/quiet_acq_b)
endif()

# 2026-12-14 QUIET ACOUSTIC R (delivery deploy_quiet_acq_r_20261212, DRY_RUN_ONLY):
# new policy revision of the quiet_acq_b weight (e2 + ripple-weighted R). Contract
# identical (57/16, by-type order, official stance, legs 55/2, wheels 0/1, action
# scales/shaper/fall detector/remote timeout, envelope 0.8/0.45/0.8). Peer of
# quiet_acq_b / fsall16_kd1: own CMake dir, library, model dir and publisher
# branch; enabling this option cannot change any existing build directory.
option(AS2W_QUIET_ACQ_R "Build the quiet acoustic R flat policy (0.8/0.45/0.8, DRY_RUN_ONLY)" OFF)
if(AS2W_QUIET_ACQ_R)
  add_subdirectory(deploy/robots/as2w/quiet_acq_r)
endif()
