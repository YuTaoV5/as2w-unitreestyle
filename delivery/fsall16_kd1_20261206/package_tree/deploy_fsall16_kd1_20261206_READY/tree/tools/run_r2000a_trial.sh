#!/usr/bin/env bash
# One bounded B cycle on the R2000A joystick candidate (as2w_residual_run2000a,
# bundle as2w-rolling-full-bundle-20261120): A fixed stand, B 2 s zero handoff,
# then up to 30 s of remote LY vx / LX lateral within the deploy.yaml speed
# envelope (vx_limit/vy_limit = 0.30/0.20, the delivery README's real-robot
# R1 order; the wider training envelope |vx|<=0.8/|vy|<=0.45 stays locked out).
# Yaw is CONTRACT-LOCKED OFF: pure-yaw and mixed commands diverge in the
# delivered MuJoCo evidence (YAWL/YAWR fall 5.2-7.3 s; MIX fell at 6.10 s on
# the evidence's MuJoCo 3.2.3 and is version-marginal), so the RX axis is
# ignored and the controller disarms on any nonzero wz.
# Lateral defaults to LOCKED (--vy-limit 0): run the stand -> fwd/rev tier
# first; raise --vy-limit explicitly (max 0.20) only for the lateral tier.
# Centering sticks zeroes the command, A brakes early, Y squats, X requests
# emergency damping. Debug recording is mandatory for this new policy until
# real-robot behavior is characterized. Requires per-action operator consent.
set -u
DEBUG=1
VX_LIMIT=0.30
VY_LIMIT=0.0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit)
            [[ $# -ge 2 ]] && VX_LIMIT=$2; shift 2 ;;
        --vy-limit)
            [[ $# -ge 2 ]] && VY_LIMIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-r2000a-joystick
EXTRA=(--debug --vx-limit "$VX_LIMIT" --vy-limit "$VY_LIMIT")
[[ $DEBUG == 0 ]] && EXTRA=(--vx-limit "$VX_LIMIT" --vy-limit "$VY_LIMIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/r2000a/as2w_r2000a_joystick_publish" \
    models/r2000a/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'R2000A_REMOTE_RC=%d\n' "$rc"
exit "$rc"
