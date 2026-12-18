#!/usr/bin/env bash
# One bounded B cycle on the RISE63 policy with the 2026-11-23 factorystand
# A-rise contract:
#   A = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5, factory
#       pose; A ends with the automatic 5 s gain blend to the 55/2 stand.
#   B = gate-checked 0.5 s handoff, then the rise-onto-the-rear-wheels policy
#       with a zero command (binary caps the hold at 10 s).
#   --rise-exit descend|x|squat unchanged from the validated rise63 cycle.
set -u
DEBUG=1
RISE_EXIT=descend
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
BUILD=build-rise63-factory
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/rise63/as2w_rise63_factory_publish" \
    models/rise63/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 20 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'RISE63_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
