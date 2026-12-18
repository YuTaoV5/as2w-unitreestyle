#!/usr/bin/env bash
# One bounded C1 (unitree-wheeldiff v4.x, retrain-dr3c c1_s42 model_199) cycle
# on the factorystand A-rise contract (2026-11-24).
#
# A  : measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5
# A-end: automatic 5 s gain blend to the 55/2 standing contract
# B  : gate-checked 2 s zero-command handoff, then the C1 policy with a zero
#      command for at most 20 s, then automatic Brake/ReturnStand/squat
# A/Y: early brake (A) / squat (Y); X = emergency damping.
# The policy never sees a nonzero command in this build (zero-B only).
set -u
DEBUG=1
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-unitree58v4-c1
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/unitree58v4/as2w_unitree58v4_factory_publish" \
    models/unitree58-v4x-c1/deploy.yaml config/unitree58_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'C1_REMOTE_RC=%d\n' "$rc"
exit "$rc"
