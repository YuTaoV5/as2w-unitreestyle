#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."
if ! command -v cmake >/dev/null || ! command -v g++ >/dev/null; then
    echo 'Need cmake and g++ inside the CPRO Ubuntu rootfs.' >&2
    exit 1
fi
python3 tools/check_models.py

cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DAS2W_WITH_SDK2=OFF
cmake --build build --parallel "$(nproc)"
ctest --test-dir build --output-on-failure

if [[ "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    bash tools/fix_sdk2_links.sh "$AS2W_SDK2_PREFIX/lib"
    cmake -S . -B build-sdk2 -DCMAKE_BUILD_TYPE=Release -DAS2W_WITH_SDK2=ON \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-sdk2 --parallel "$(nproc)"
fi

if [[ "${AS2W_R152_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r152 -DCMAKE_BUILD_TYPE=Release -DAS2W_R152=ON \
        -DAS2W_SDK2_SHADOW=ON -DONNXRUNTIME_ROOT="$AS2W_R152_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r152 --parallel "$(nproc)"
fi

if [[ "${AS2W_R214_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r214 -DCMAKE_BUILD_TYPE=Release -DAS2W_R214=ON \
        -DAS2W_SDK2_SHADOW=ON -DONNXRUNTIME_ROOT="$AS2W_R214_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r214 --parallel "$(nproc)"
fi

# R214 direction test (gated)
if [[ "${AS2W_R214_DIRTEST:-}" == "ON" && "${AS2W_R214_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r214-dirtest -DCMAKE_BUILD_TYPE=Release -DAS2W_R214=ON \
        -DAS2W_R214_DIRECTION_TEST=ON -DONNXRUNTIME_ROOT="$AS2W_R214_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r214-dirtest --parallel "$(nproc)"
fi

# R214 FSM publisher (gated, default OFF in normal builds)
if [[ "${AS2W_R214_PUBLISH:-}" == "ON" && "${AS2W_R214_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r214-publish -DCMAKE_BUILD_TYPE=Release -DAS2W_R214=ON \
        -DAS2W_R214_PUBLISH=ON -DONNXRUNTIME_ROOT="$AS2W_R214_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r214-publish --parallel "$(nproc)"
fi

# Debug-only isolated binaries keep all accepted R214 builds untouched.
if [[ "${AS2W_R214_DEBUG_BUILD:-}" == "ON" && "${AS2W_R214_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    for variant in stand zero-b full; do
        opts=()
        case "$variant" in
            stand) opts+=(-DAS2W_R214_STAND_TRIAL=ON) ;;
            zero-b) opts+=(-DAS2W_R214_ZERO_B_TRIAL=ON) ;;
            full) opts+=(-DAS2W_R214_FULL_MOTION=ON) ;;
        esac
        cmake -S . -B "build-r214-debug-$variant" -DCMAKE_BUILD_TYPE=Release \
            -DAS2W_R214=ON -DAS2W_R214_PUBLISH=ON "${opts[@]}" \
            -DONNXRUNTIME_ROOT="$AS2W_R214_ROOT" \
            -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
        cmake --build "build-r214-debug-$variant" --parallel "$(nproc)"
        ctest --test-dir "build-r214-debug-$variant" --output-on-failure
    done
fi

# R1199 training-contract candidate (isolated; matches model_1199 training
# runtime_flags: continuous/straight stand bias on, parking odometry/settle off,
# per-wheel -6*error hold, no common wheel feedback). Never rebuilds the old
# zero-b/forward/joystick binaries.
if [[ "${AS2W_R1199_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r1199-training-contract -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R1199=ON -DAS2W_R1199_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R1199_TRAINING_CONTRACT=ON -DAS2W_R1199_PUBLISH=ON \
        -DONNXRUNTIME_ROOT="$AS2W_R1199_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r1199-training-contract --parallel "$(nproc)"
fi

# Separate filtered trial binary. OFF unless explicitly requested; never
# replaces the accepted unfiltered R1199 training-contract build.
if [[ "${AS2W_R1199_DEBUG_BUILD:-}" == "ON" && "${AS2W_R1199_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r1199-training-contract-debug -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R1199=ON -DAS2W_R1199_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R1199_TRAINING_CONTRACT=ON -DAS2W_R1199_PUBLISH=ON \
        -DONNXRUNTIME_ROOT="$AS2W_R1199_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r1199-training-contract-debug --parallel "$(nproc)"
fi
if [[ "${AS2W_R1199_FILTER_BUILD:-}" == "ON" && "${AS2W_R1199_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r1199-training-contract-filter -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R1199=ON -DAS2W_R1199_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R1199_TRAINING_CONTRACT=ON -DAS2W_R1199_LOWPASS_CANDIDATE=ON \
        -DAS2W_R1199_PUBLISH=ON -DONNXRUNTIME_ROOT="$AS2W_R1199_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r1199-training-contract-filter --parallel "$(nproc)"
fi

# R4000 joystick candidate (rolling-4000-stage020-research weights, training
# runtime: 5 Hz leg-residual filter + 0.9 rad/s leg-target slew +
# pure_turn_common_scale=0 wheel mapping; command domain up to 0.20 m/s).
# Isolated build; never touches any R1199 binary.
if [[ "${AS2W_R4000_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r4000-joystick -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R4000=ON -DAS2W_R4000_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R4000_PUBLISH=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r4000-joystick --parallel "$(nproc)"
    ctest --test-dir build-r4000-joystick --output-on-failure
fi

# R4000 on the factorystand A-rise contract (2026-11-23): the A/FixStand rise
# is the measured factory ai_stand_up tape at legs 200/4 / wheels 0/0.5, an
# automatic 5 s blend settles to the 55/2 stand, and B runs the bounded r4000
# zero-command handoff + joystick walk. Separate build dir: the plain
# build-r4000-joystick binary and every other policy binary stay untouched.
if [[ "${AS2W_R4000_FACTORY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r4000-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R4000=ON -DAS2W_R4000_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R4000_PUBLISH=ON -DAS2W_R4000_FACTORY_STAND=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r4000-factory --parallel "$(nproc)"
    ctest --test-dir build-r4000-factory --output-on-failure
fi

# Bounded standing single-hip identification candidate (2026-11-23). Stand
# only: A factory rise -> one hip smoothstep offset -> Y squat. B is inert.
if [[ "${AS2W_R4000_HIP_PROBE_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-r4000-hip-probe -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_R4000=ON -DAS2W_R4000_JOYSTICK_CANDIDATE=ON \
        -DAS2W_R4000_PUBLISH=ON -DAS2W_R4000_HIP_PROBE=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-r4000-hip-probe --parallel "$(nproc)"
    ctest --test-dir build-r4000-hip-probe --output-on-failure
fi

# A400 / unitree-wheeldiff v4.x (delivery 2026-11-23) on the factorystand A-rise
# contract. The factory target is the deployable one: measured ai_stand_up tape
# at 200/4 -> automatic 5 s blend to 55/2 -> B zero-command handoff.
if [[ "${AS2W_UNITREE58V4_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-unitree58v4 -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_UNITREE58V4=ON -DAS2W_UNITREE58V4_PUBLISH=ON \
        -DAS2W_UNITREE58V4_ZERO_B_TRIAL=ON -DAS2W_UNITREE58V4_FACTORY_STAND=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-unitree58v4 --parallel "$(nproc)"
    ctest --test-dir build-unitree58v4 --output-on-failure
fi
if [[ "${AS2W_UNITREE58V4_JOY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-unitree58v4-joy -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_UNITREE58V4=ON -DAS2W_UNITREE58V4_PUBLISH=ON \
        -DAS2W_UNITREE58V4_ZERO_B_TRIAL=ON -DAS2W_UNITREE58V4_FACTORY_STAND=ON \
        -DAS2W_UNITREE58V4_JOY=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-unitree58v4-joy --parallel "$(nproc)"
    ctest --test-dir build-unitree58v4-joy --output-on-failure
fi
if [[ "${AS2W_UNITREE58V4_LP_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-unitree58v4-lp -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_UNITREE58V4=ON -DAS2W_UNITREE58V4_PUBLISH=ON \
        -DAS2W_UNITREE58V4_ZERO_B_TRIAL=ON -DAS2W_UNITREE58V4_FACTORY_STAND=ON \
        -DAS2W_UNITREE58V4_LP=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-unitree58v4-lp --parallel "$(nproc)"
    ctest --test-dir build-unitree58v4-lp --output-on-failure
fi
if [[ "${AS2W_UNITREE58V4_JOY_LP_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-unitree58v4-joy-lp -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_UNITREE58V4=ON -DAS2W_UNITREE58V4_PUBLISH=ON \
        -DAS2W_UNITREE58V4_ZERO_B_TRIAL=ON -DAS2W_UNITREE58V4_FACTORY_STAND=ON \
        -DAS2W_UNITREE58V4_JOY_LP=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-unitree58v4-joy-lp --parallel "$(nproc)"
    ctest --test-dir build-unitree58v4-joy-lp --output-on-failure
fi
if [[ "${AS2W_RISE63_FACTORY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-rise63-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_RISE63=ON -DAS2W_RISE63_CANDIDATE=ON -DAS2W_RISE63_PUBLISH=ON \
        -DAS2W_RISE63_FACTORY_STAND=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-rise63-factory --parallel "$(nproc)"
    ctest --test-dir build-rise63-factory --output-on-failure
fi
if [[ "${AS2W_B14000_FACTORY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # AS2W_V6.6_B14000 (delivery 2026-11-25) on the factorystand A-rise
    # contract: measured tape 200/4 -> 5 s -> 55/2, B = the V6.6 rear-wheel
    # rise (front wheels masked). Relaxed first-field guard profile.
    cmake -S . -B build-b14000-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_B14000=ON -DAS2W_B14000_CANDIDATE=ON \
        -DAS2W_B14000_FACTORY_STAND=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-b14000-factory --parallel "$(nproc)"
    ctest --test-dir build-b14000-factory --output-on-failure
fi
if [[ "${AS2W_B14000_HOLD200_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # 2026-11-25 HOLD200 field variant: A holds the measured factory 200/4
    # (NO 5 s 55/2 blend); B direct takeover at legs 40/1 / wheels 0/0.5 with
    # the policy q targets (no handoff blend). Separate build directory; the
    # validated build-b14000-factory target is untouched.
    cmake -S . -B build-b14000-hold200 -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_B14000=ON -DAS2W_B14000_CANDIDATE=ON \
        -DAS2W_B14000_FACTORY_STAND=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-b14000-hold200 --parallel "$(nproc)"
    ctest --test-dir build-b14000-hold200 --output-on-failure
fi
if [[ "${AS2W_V66GLIDELAND_FACTORY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # 2026-11-26 THREE-stage field chain (operator decision):
    # A   = factorystand measured tape 200/4 held (no 55/2 blend),
    # B#1 = AS2W V7.5 rear-wheel rise (direct takeover, legs 40/1, <=10 s),
    # B#2 = glide-26000 (direct takeover, legs 25/0.8 / wheels 0/0.5, NO time
    #       cap, |vx| window 0.30..0.50 m/s, |wz|<=0.5 rad/s),
    # Y   = land-19a.10 two-leg -> four-wheel landing (direct takeover, legs
    #       40/1 / wheels 0/1, <=10 s, front raw clip 0.4 until the IMU landed
    #       proxy) -> LandHold (four wheels); Y again = FixSquat; X = emergency.
    # Protection table: the 2026-11-25 B14000 one, inherited verbatim.
    # Separate build directory; every earlier build-* target is untouched.
    cmake -S . -B build-v66glideland-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_V66GLIDELAND=ON -DAS2W_LAND=ON -DAS2W_LAND_CANDIDATE=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-v66glideland-factory --parallel "$(nproc)"
    ctest --test-dir build-v66glideland-factory --output-on-failure
fi
if [[ "${AS2W_V66GLIDELAND_FLATSTEP_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # 2026-11-27 FOUR-in-one field chain (operator decision):
    # A     = factorystand measured tape 200/4 held (no 55/2 blend),
    # start = FLATSTEP v9 stepping (57/16, legs 55/2, wheels 0/2, 3 axes live,
    #         start again = ReturnStand four-foot stand, zero-speed gate),
    # B     = AS2W V7.5 rear-wheel rise, then AUTOMATIC kAutoGlideSeconds
    #         (2 s) after the reared stance settles -> glide-26000,
    # Y     = land-19a.10 at zero speed -> LandHold; Y again = FixSquat;
    # X     = emergency. Protection table: the 2026-11-25 B14000 one
    #         (AS2W_POLICY_FLATSTEP is deliberately NOT defined -- it would
    #         shadow that table with the FLATSTEP profile).
    # Separate build directory; every earlier build-* target is untouched.
    cmake -S . -B build-v66glideland-flatstep-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_V66GLIDELAND_FLATSTEP=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-v66glideland-flatstep-factory --parallel "$(nproc)"
    ctest --test-dir build-v66glideland-flatstep-factory --output-on-failure
fi
if [[ "${AS2W_V66GLIDELAND_FLATSTEP_HS_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # 2026-11-28 BANK5900 HIGH-SPEED variant of the same four-in-one:
    # policy 4 = bank5900 weights out of models/flatstep_hs, envelope
    # 2.175/0.45/1.05, wheel runaway catch scaled from the EFFECTIVE vx,
    # training-rate command shaper, cap decel window. A, B, glide, land,
    # LandHold, FixSquat and the rise/glide/land protection table are
    # unchanged; the accepted factory binary is NOT rebuilt or replaced.
    # Extra executable inside the same build directory (AS2W_FLATSTEP_HS=ON),
    # so build-v66glideland-flatstep-factory stays exactly as accepted.
    cmake -S . -B build-v66glideland-flatstep-hs -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_V66GLIDELAND_FLATSTEP=ON -DAS2W_FLATSTEP_HS=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-v66glideland-flatstep-hs --parallel "$(nproc)"
    ctest --test-dir build-v66glideland-flatstep-hs --output-on-failure
fi
if [[ "${AS2W_C1GLIDE_FACTORY_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    # 2026-11-26 two-stage field chain for the 1126 delivery pair:
    # A = factorystand measured tape 200/4 held (no 55/2 blend),
    # B#1 = C1-9000 rear-wheel rise (direct takeover, legs 25/0.8, <=10 s),
    # B#2 = glide-26000 (direct takeover, legs 25/0.8 / wheels 0/0.5, <=60 s,
    # |vx|<=0.5 m/s |wz|<=0.5 rad/s), Y = squat, X = emergency.
    # Separate build directory; every earlier build-* target is untouched.
    cmake -S . -B build-c1glide-factory -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_C1_9000=ON -DAS2W_C1_9000_CANDIDATE=ON \
        -DAS2W_GLIDE=ON -DAS2W_GLIDE_CANDIDATE=ON \
        -DAS2W_C1GLIDE=ON -DAS2W_B14000=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-c1glide-factory --parallel "$(nproc)"
    ctest --test-dir build-c1glide-factory --output-on-failure
fi
if [[ "${AS2W_UNITREE58V4_WIDE_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-unitree58v4-wide -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_UNITREE58V4=ON -DAS2W_UNITREE58V4_PUBLISH=ON \
        -DAS2W_UNITREE58V4_ZERO_B_TRIAL=ON -DAS2W_UNITREE58V4_FACTORY_STAND=ON \
        -DAS2W_UNITREE58V4_WIDE=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-unitree58v4-wide --parallel "$(nproc)"
    ctest --test-dir build-unitree58v4-wide --output-on-failure
fi
if [[ "${AS2W_T15_BUILD:-}" == "ON" && "${AS2W_ORT_ROOT:-}" != "" && "${AS2W_SDK2_PREFIX:-}" != "" ]]; then
    cmake -S . -B build-t15-zerob -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_T15=ON -DAS2W_T15_PUBLISH=ON -DAS2W_T15_ZERO_B_TRIAL=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-t15-zerob --parallel "$(nproc)"
    ctest --test-dir build-t15-zerob --output-on-failure
    cmake -S . -B build-t15-joystick -DCMAKE_BUILD_TYPE=Release \
        -DAS2W_T15=ON -DAS2W_T15_PUBLISH=ON -DAS2W_T15_JOYSTICK_CANDIDATE=ON \
        -DONNXRUNTIME_ROOT="$AS2W_ORT_ROOT" \
        -DCMAKE_PREFIX_PATH="$AS2W_SDK2_PREFIX"
    cmake --build build-t15-joystick --parallel "$(nproc)"
    ctest --test-dir build-t15-joystick --output-on-failure
fi
