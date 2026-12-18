#!/usr/bin/env bash
# One bounded STAIR20 cycle on the factorystand A-rise contract (2026-11-30).
#
# A   : measured factory ai_stand_up rise tape, legs kp=200/kd=4, wheels 0/0.5
#       on the factory stand pose, HELD at 200/4 (2026-11-25 standard: no
#       55/2 blend; --stand-gain-transition-seconds 0).
# B   : gate-checked SAME-FRAME direct takeover of the 20 cm stairs policy.
#       Inside the policy the publisher holds cmd 0 (the delivered tape's
#       delivered tape's settle segment: the policy stands on its default
#       settle segment) until the operator pushes the stick FORWARD once; that
#       LATCHES a FIXED 0.50 m/s forward command (releasing does NOT stop it).
# Y   : FixSquat (the normal end once the robot is on the top platform).
# A in the walk: brake -> FixedStand (untested on stairs: prefer Y).
# X   : emergency passive.
# 40 s policy-walk cap -> automatic Brake -> FixedStand (backstop only).
#
# The hip frame comes from config/r152_measured.map (hip sign +1 since
# 2026-11-23). The publisher prints "HIP FRAME: map hip sign=1" and the
# session script refuses to run without it. Debug recording is mandatory.
# Requires per-action operator consent.
set -u
DEBUG=1
RISE_EXIT=squat
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected stair20 trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;  # accepted for launcher compatibility; Y = squat here
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-stair20
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/stair20/as2w_stair20_publish" \
    models/stair20/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'STAIR20_REMOTE_RC=%d\n' "$rc"
exit "$rc"
