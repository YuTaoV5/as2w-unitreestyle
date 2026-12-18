#!/usr/bin/env bash
# One bounded FOUR-STAGE chain, BANK5900 HIGH-SPEED variant (2026-11-28):
#   AS2W V7.5  rise onto the two rear wheels          [B]
#   glide-26000   two-leg rear-wheel glide               [AUTO 2 s, or B]
#   land-19a.10    two wheels -> four                     [Y]
#   BANK5900 HS   four-foot high-speed stepping          [start]
#
# Differences from run_v66glideland_flatstep_factory_trial.sh (the accepted
# 2026-11-27/28 chain) - ONLY the stepping stage:
#   * binary   = build-v66glideland-flatstep-hs/.../as2w_v66glideland_flatstep_hs_publish
#   * model    = models/flatstep_hs/deploy.yaml (+ policy.onnx = bank5900)
#   * envelope = 2.175 / 0.45 / 1.05 (yaml), narrowable with --flatstep-vx/vy/wz
#   * guard    = the wheel runaway catch is derived from the EFFECTIVE vx
#                (20 rad/s at a 1.0 m/s trial, ~37 at 2.175)
#   * command shaper 4.0 m/s^2 up / 5.0 m/s^2 down / 6.0 rad/s^2 yaw
#   * the run-time cap decelerates for up to 1.5 s before ReturnStand
# Everything else - A rise tape, B rise, autoglide, Y landing, LandHold,
# FixSquat, X emergency, the rise/glide/land protection table - is unchanged.
#
# FIRST FIELD TRIAL (recommended): --flatstep-vx 1.0 --flatstep-wz 1.0
#   --flatstep-cap-seconds 60  (the catch then runs at the v9-class 15/20 rad/s)
set -u
DEBUG=1
RISE_EXIT=descend
# Stepping envelope: default = the yaml HS envelope (2.175 / 0.45 / 1.05).
# --flatstep-vx / --flatstep-vy / --flatstep-wz narrow it for a bounded trial;
# `full` restores the yaml values. The wheel catch follows the EFFECTIVE value.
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
            if [[ $2 == full ]]; then STEP_VX=2.175; else STEP_VX=$2; fi; shift 2 ;;
        --flatstep-vy)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vy needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VY=0.45; else STEP_VY=$2; fi; shift 2 ;;
        --flatstep-wz)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-wz needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_WZ=1.05; else STEP_WZ=$2; fi; shift 2 ;;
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
BUILD=build-v66glideland-flatstep-hs
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
STEP_FLAGS=()
[[ -n "$STEP_VX" ]] && STEP_FLAGS+=(--vx-limit "$STEP_VX")
[[ -n "$STEP_VY" ]] && STEP_FLAGS+=(--vy-limit "$STEP_VY")
[[ -n "$STEP_WZ" ]] && STEP_FLAGS+=(--wz-limit "$STEP_WZ")
[[ -n "$FLATSTEP_CAP" ]] && STEP_FLAGS+=(--flatstep-cap-seconds "$FLATSTEP_CAP")
if [[ ${#STEP_FLAGS[@]} -eq 0 ]]; then
    echo "STEPPING ENVELOPE: yaml HS default 2.175/0.45/1.05 (no CLI narrowing)"
else
    echo "STEPPING ENVELOPE: ${STEP_FLAGS[*]}"
fi
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/v66glideland_flatstep/as2w_v66glideland_flatstep_hs_publish" \
    models/b14000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 300 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --glide-model models/glide/deploy.yaml \
    --land-model models/land/deploy.yaml \
    --flatstep-model models/flatstep_hs/deploy.yaml \
    ${STEP_FLAGS[@]+"${STEP_FLAGS[@]}"} \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'V66GLIDELAND_FLATSTEP_HS_REMOTE_RC=%d\n' "$rc"
exit "$rc"
