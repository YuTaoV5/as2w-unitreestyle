#!/usr/bin/env bash
# One bounded r4000 cycle on the FACTORYSTAND A-rise contract (2026-11-23).
#
# A  : measured factory ai_stand_up rise tape, legs kp=200/kd=4, wheels 0/0.5
#      on the factory stand pose (hip +-0.15 raw DDS, thigh +0.60, calf -1.20)
# A-end: automatic smoothstep gain blend 200/4 -> 55/2 over 5 s
# B  : r4000 zero-command handoff (2 s) then LY vx / RX yaw within the
#      deploy.yaml envelope for at most 30 s
# A/Y: early brake (A) / squat (Y); X = emergency damping.
#
# The hip frame comes from config/r152_measured.map (hip sign +1 since
# 2026-11-23). The publisher prints "HIP FRAME: map hip sign=1" and the
# session script refuses to run without it. Debug recording is mandatory.
# Requires per-action operator consent.
set -u
DEBUG=1
VX_LIMIT=0.4
WZ_LIMIT=0.1
GAIN_SECONDS=0
GAIN_DELAY=0
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit) [[ $# -ge 2 ]] && VX_LIMIT=$2; shift 2 ;;
        --wz-limit) [[ $# -ge 2 ]] && WZ_LIMIT=$2; shift 2 ;;
        --gain-transition-seconds) [[ $# -ge 2 ]] && GAIN_SECONDS=$2; shift 2 ;;
        --gain-transition-delay) [[ $# -ge 2 ]] && GAIN_DELAY=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-r4000-factory
EXTRA=(--debug --vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
[[ $DEBUG == 0 ]] && EXTRA=(--vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/r4000/as2w_r4000_factory_publish" \
    models/r4000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds "$GAIN_SECONDS" \
    --stand-gain-transition-delay "$GAIN_DELAY" "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'R4000_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
