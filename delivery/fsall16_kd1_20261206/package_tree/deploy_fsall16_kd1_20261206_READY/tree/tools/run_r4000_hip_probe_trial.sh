#!/usr/bin/env bash
# Bounded standing single-hip identification trial (2026-11-23).
#
# A  : measured factory ai_stand_up rise tape, legs 200/4, wheels 0/0.5
# A-end: automatic 5 s gain blend to 55/2
# then: ONE hip follows a smoothstep profile 0 -> +amp (0.5 s) -> hold
#       (1 s) -> 0 (0.5 s), starting 6 s after FixedStand entry (after the
#       gain blend). B is inert in this build; Y squats; the stand-hold
#       timeout (20 s) squats automatically; X = emergency damping.
#
# Default probe: FL_hip (config index 0), +0.05 rad in the MODEL frame.
# With the current map (hip sign +1) that is DDS raw +0.05 on slot 3.
# The operator must report the physical world-frame direction of the FL leg
# (toward the robot's left or right), not "inward/outward".
# Requires per-action field consent per AGENTS.md.
set -u
DEBUG=1
INDEX=0
AMPLITUDE=0.05
DELAY=6
RAMP=0.5
HOLD=1
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --index) [[ $# -ge 2 ]] && INDEX=$2; shift 2 ;;
        --amplitude) [[ $# -ge 2 ]] && AMPLITUDE=$2; shift 2 ;;
        --delay) [[ $# -ge 2 ]] && DELAY=$2; shift 2 ;;
        --ramp) [[ $# -ge 2 ]] && RAMP=$2; shift 2 ;;
        --hold) [[ $# -ge 2 ]] && HOLD=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-r4000-hip-probe
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/r4000/as2w_r4000_hip_probe_publish" \
    models/r4000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --stand-trial --stand t2 --interp-sec 3 --squat-sec 4 \
    --stand-hold-seconds 20 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --hip-probe-index "$INDEX" --hip-probe-amplitude "$AMPLITUDE" \
    --hip-probe-delay "$DELAY" --hip-probe-ramp "$RAMP" --hip-probe-hold "$HOLD" \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'R4000_HIP_PROBE_REMOTE_RC=%d\n' "$rc"
exit "$rc"
