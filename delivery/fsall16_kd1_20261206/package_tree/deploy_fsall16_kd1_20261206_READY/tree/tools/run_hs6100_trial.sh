#!/usr/bin/env bash
# One bounded HS6100 cycle on the factorystand A-rise contract (2026-11-30).
#
# A   : measured factory ai_stand_up rise tape, legs kp=200/kd=4, wheels 0/0.5 on
#       the factory stand pose, HELD at 200/4 (2026-11-25 standard: no 55/2 blend;
#       --stand-gain-transition-seconds 0).
# B   : gate-checked SAME-FRAME direct takeover of the bank_6100 HS policy. The
#       delivered control layer starts in HOLD: the leg targets ramp from the
#       measured pose to the calibrated stance in 0.2 s and the wheel dq_target
#       is exactly 0 until the operator deflects a stick. Both sticks are live:
#       LY = vx (+-), RX = wz (+-), inside models/hs6100/deploy.yaml narrowed by
#       --vx-limit/--wz-limit. vy is contract-locked at 0.
# Y   : FixSquat (the normal end).
# A in the walk: brake -> FixedStand.
# X   : emergency passive.
# 90 s policy-walk cap -> automatic Brake -> FixedStand (backstop only).
#
# The hip frame comes from config/r152_measured.map (hip sign +1 since
# 2026-11-23). The publisher prints "HIP FRAME: map hip sign=1" and the session
# script refuses to run without it. Debug recording is mandatory.
# Requires per-action operator consent.
set -u
DEBUG=1
RISE_EXIT=squat
EXTRA_LIMITS=()
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --vx-limit) [[ $# -ge 2 ]] && EXTRA_LIMITS+=(--vx-limit "$2") && shift 2 ;;
        --wz-limit) [[ $# -ge 2 ]] && EXTRA_LIMITS+=(--wz-limit "$2") && shift 2 ;;
        --time-limit|--flatstep-vx|--flatstep-vy|--flatstep-wz|--flatstep-cap-seconds|\
        --flatstep-exit-wheel-dq|--flatstep-rise-exit-wheel-dq)
            # generic laptop entry may append these; they do not apply here
            [[ $# -ge 2 ]] && shift 2 || shift ;;
        *) echo "FATAL: unexpected hs6100 trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;  # accepted for launcher compatibility; Y = squat here
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-hs6100
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/hs6100/as2w_hs6100_publish" \
    models/hs6100/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA_LIMITS[@]+"${EXTRA_LIMITS[@]}"}" "${EXTRA[@]+"${EXTRA[@]}"}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'HS6100_REMOTE_RC=%d\n' "$rc"
exit "$rc"
