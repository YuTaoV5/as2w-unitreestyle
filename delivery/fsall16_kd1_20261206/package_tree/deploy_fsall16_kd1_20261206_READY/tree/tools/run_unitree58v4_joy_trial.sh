#!/usr/bin/env bash
# Bounded A400 joystick trial: forward/back (LY -> vx) and left/right
# (LX -> vy). YAW IS NOT MAPPED in this candidate (RX ignored, 2026-11-23).
#
# A  : measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5
# A-end: automatic 5 s gain blend to 55/2
# B  : gate-checked 2 s zero-command handoff, then sticks live for at most 60 s
# A/Y: early brake (A) / squat (Y); X = emergency damping.
# Envelope (defaults, can only be tightened): vx +-0.10, vy +-0.05, wz 0.
set -u
DEBUG=1
VX=0.10
VY=0.05
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit) [[ $# -ge 2 ]] && VX=$2; shift 2 ;;
        --vy-limit) [[ $# -ge 2 ]] && VY=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-unitree58v4-joy
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/unitree58v4/as2w_unitree58v4_joy_publish" \
    models/unitree58-v4x/deploy.yaml config/unitree58_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --vx-limit "$VX" --vy-limit "$VY" --wz-limit 0.10 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'A400_JOY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
