#!/usr/bin/env bash
# C1 (unitree-wheeldiff v4.x retrain-dr3c c1_s42 model_199) wide-envelope
# joystick + 40 ms leg lowpass candidate (2026-11-24): LY vx +-0.60,
# LX vy +-0.45, RX yaw +-0.30 (all three axes mapped), legs lowpassed 40 ms.
# Wide envelope = stepped/supervised, not a training guarantee. The A400-wide
# lateral-reversal flip (2026-11-23) is the standing caution for this family;
# C1 inherits none of that acceptance.
set -u
DEBUG=1
VX=0.60
VY=0.45
WZ=0.30
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit) [[ $# -ge 2 ]] && VX=$2; shift 2 ;;
        --vy-limit) [[ $# -ge 2 ]] && VY=$2; shift 2 ;;
        --wz-limit) [[ $# -ge 2 ]] && WZ=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-unitree58v4-c1-wide
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/unitree58v4/as2w_unitree58v4_wide_publish" \
    models/unitree58-v4x-c1/deploy-wide.yaml config/unitree58_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --vx-limit "$VX" --vy-limit "$VY" --wz-limit "$WZ" \
    --policy-lowpass-ms 40 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'C1_WIDE_REMOTE_RC=%d\n' "$rc"
exit "$rc"
