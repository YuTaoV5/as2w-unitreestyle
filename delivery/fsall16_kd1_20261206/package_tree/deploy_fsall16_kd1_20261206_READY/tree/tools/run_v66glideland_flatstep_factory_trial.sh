#!/usr/bin/env bash
# One bounded FOUR-STAGE chain on the 1126/1127 delivery quartet
# (V66GLIDELAND_FLATSTEP, 2026-11-27):
#   AS2W V7.5  rise onto the two rear wheels          [B]
#   glide-26000   two-leg rear-wheel glide               [AUTO 2 s, or B]
#   land-19a.10    two wheels -> four                     [Y]
#   FLATSTEP v9   four-foot flat-ground stepping         [start]
#
#   A     = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5,
#           factory pose (unchanged standard; no 55/2 blend).
#   start = FLATSTEP v9 direct takeover from the four-foot stand (57 obs /
#           16 act, legs 55/2, wheels 0/2, LY/LX/RX live inside the deploy.yaml
#           envelope). start again = ReturnStand (four-foot stand, 2.5 s blend);
#           the exit is only accepted at zero speed (|wheel dq| <= 0.15 rad/s
#           for 0.30 s -- PLACEHOLDER, see the session header).
#   B     = gate-checked B14000 rear-wheel rise, zero command, <= 10 s.
#           B is also the exit of the stepping state (zero speed + stand pose):
#           rise -> AUTOMATIC glide after the reared stance has been settled
#           for 2 s. B during the rise still switches to the glide at once.
#   Y     = land-19a.10, direct takeover, <= 10 s -> LandHold (four-wheel stance,
#           wheels ramped to zero). Y AGAIN in the hold = FixSquat.
#           Y is only accepted when the reared stance is settled AND the wheels
#           are at zero speed; A/B are ignored in the hold;
#           X = emergency passive in any state.
#   If the glide is never entered, the rise cap freezes the reared stance for
#   5 s and then dismounts on its own (unchanged two-stage behaviour).
#
# Every stage publishes its OWN delivered kp/kd/qtarget (rise 40/1, glide
# 25/0.8 + wheels 0/0.5, landing 40/1 + wheels 0/1, flatstep 55/2 + wheels 0/2)
# in the same frame as the handover: no target/gain blend anywhere except the
# deliberate ReturnStand exit of the stepping state.
set -u
DEBUG=1
RISE_EXIT=descend
# STEPPING ENVELOPE (2026-11-27 field revision): **NO CLI NARROWING BY DEFAULT**
# (operator: "不要加限制"). The stepping state runs on the yaml envelope
# 0.8 / 0.45 / 0.8 so that lateral (LX -> vy) and yaw (RX -> wz) actually work --
# the 0.10/0/0 first-flight default silently locked both axes off.
# --flatstep-vx / --flatstep-vy / --flatstep-wz still exist for an explicit
# bounded flight (e.g. 0.10 / 0 / 0); `full` restores the yaml envelope.
STEP_VX=""
STEP_VY=""
STEP_WZ=""
FLATSTEP_CAP=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --flatstep-vx)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vx needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VX=0.8; else STEP_VX=$2; fi; shift 2 ;;
        --flatstep-vy)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vy needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VY=0.45; else STEP_VY=$2; fi; shift 2 ;;
        --flatstep-wz)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-wz needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_WZ=0.8; else STEP_WZ=$2; fi; shift 2 ;;
        --flatstep-cap-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-cap-seconds needs a value' >&2; exit 2; }
            FLATSTEP_CAP=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-v66glideland-flatstep-factory
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
STEP_FLAGS=()
[[ -n "$STEP_VX" ]] && STEP_FLAGS+=(--vx-limit "$STEP_VX")
[[ -n "$STEP_VY" ]] && STEP_FLAGS+=(--vy-limit "$STEP_VY")
[[ -n "$STEP_WZ" ]] && STEP_FLAGS+=(--wz-limit "$STEP_WZ")
[[ -n "$FLATSTEP_CAP" ]] && STEP_FLAGS+=(--flatstep-cap-seconds "$FLATSTEP_CAP")
if [[ ${#STEP_FLAGS[@]} -eq 0 ]]; then
    echo "STEPPING ENVELOPE: yaml default 0.8/0.45/0.8 (no CLI narrowing; lateral + yaw live)"
else
    echo "STEPPING ENVELOPE: ${STEP_FLAGS[*]}"
fi
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/v66glideland_flatstep/as2w_v66glideland_flatstep_factory_publish" \
    models/b14000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 300 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --glide-model models/glide/deploy.yaml \
    --land-model models/land/deploy.yaml \
    --flatstep-model models/flatstep/deploy.yaml \
    ${STEP_FLAGS[@]+"${STEP_FLAGS[@]}"} \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'V66GLIDELAND_FLATSTEP_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
