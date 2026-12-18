#!/usr/bin/env bash
# One bounded B cycle on the RISE63 candidate (AS2W_V6.3_from0_model_2000,
# delivery 2026-11-20): A = 85/3.2 fixed stand at the delivery reset pose,
# B (gate-checked) = 0.5 s handoff, then the rear-wheel rise and a 10 s
# zero-command hold. The cycle then ends by --rise-exit:
#   descend (default) : front legs first + wheels -2.5 rad/s + rear legs to
#                       stand -> FixedStand -> Y/timeout squat. MuJoCo FSM
#                       harness 2026-11-20: zero body contact, ends on four
#                       wheels, <=0.32 m travel, front-wheel landing ~2.2 kN.
#                       NEEDS >=1.5 m of clear floor around the robot.
#   x                 : EmergencyDamping (passive). For a harnessed/slung
#                       first test where the operator only checks the rise and
#                       lets the sling catch the body.
#   squat             : direct FixSquat from the reared posture (belly landing
#                       2.1-2.7 kN body contact). Fallback only.
# No command channel exists: the sticks are never mapped (a nonzero command
# would disarm the controller) and no --vx/--vy/--wz-limit is accepted.
# X = emergency passive in every state. Debug recording is mandatory.
set -u
DEBUG=1
RISE_EXIT=descend
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit)
            [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-rise63
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/rise63/as2w_rise63_publish" \
    models/rise63/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 20 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'RISE63_REMOTE_RC=%d\n' "$rc"
exit "$rc"
