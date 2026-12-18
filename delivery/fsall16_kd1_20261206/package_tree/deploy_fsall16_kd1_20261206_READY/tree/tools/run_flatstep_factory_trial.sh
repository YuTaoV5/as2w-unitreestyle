#!/usr/bin/env bash
# One bounded B cycle on the FLATSTEP v9 policy with the factorystand
# A-rise contract (the standard controller-衔接 rise since 2026-11-24):
#   A = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5, factory
#       pose; A ends with the automatic 5 s gain blend to the 55/2 stand.
#   B = gate-checked 0.5 s handoff, then the rise-onto-the-rear-wheels policy
#       with a zero command (binary caps the hold at 10 s; V6.6 front-wheel
#       actions are masked to 0 inside the controller wrapper).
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
BUILD=build-flatstep-factory
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/flatstep/as2w_flatstep_factory_publish" \
    models/flatstep/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 60 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'FLATSTEP_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
