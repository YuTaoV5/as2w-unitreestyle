#!/usr/bin/env bash
# One bounded B cycle on the T15 STIFF candidate (as2w-layered-t15-20261117
# policy chain with the isolated 85/3.2 leg-PD actuation revision; the
# training contract is 55/2, so this is a NEW revision -- field root cause
# and the MuJoCo field-equivalent validation are in
# 部署测试/04_调试记录/logs/20261117_t15_stiff_candidate.md): A fixed stand
# (55/2 unchanged -- the A/stand segment is not part of the candidate), B
# 2s zero handoff (kp blends 55->85 through the handoff interpolation),
# then up to 30s of remote LY vx and RX yaw within the deploy.yaml speed
# envelope (0.2/0.12). Centering sticks zeroes the command, A brakes
# early, Y squats, X requests emergency damping. Debug recording is
# mandatory. Requires per-action operator consent.
set -u
DEBUG=1
VX_LIMIT=0.2
WZ_LIMIT=0.12
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit)
            [[ $# -ge 2 ]] && VX_LIMIT=$2; shift 2 ;;
        --wz-limit)
            [[ $# -ge 2 ]] && WZ_LIMIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-t15-stiff
EXTRA=(--debug --vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
[[ $DEBUG == 0 ]] && EXTRA=(--vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/t15/as2w_t15_stiff_publish" \
    models/t15/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'T15_STIFF_REMOTE_RC=%d\n' "$rc"
exit "$rc"
