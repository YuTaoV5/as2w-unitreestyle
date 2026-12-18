#!/usr/bin/env bash
# A400 + 40 ms leg-target lowpass candidate (2026-11-23, new execution contract).
# Same A-rise/B chain as the factory candidate; the only difference is the
# publisher-side 40 ms one-pole filter on the leg position targets.
set -u
DEBUG=1
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-unitree58v4-lp
EXTRA=(--debug)
[[ $DEBUG == 0 ]] && EXTRA=()
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/unitree58v4/as2w_unitree58v4_lp_publish" \
    models/unitree58-v4x/deploy.yaml config/unitree58_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --policy-lowpass-ms 40 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'A400_LP_REMOTE_RC=%d\n' "$rc"
exit "$rc"
