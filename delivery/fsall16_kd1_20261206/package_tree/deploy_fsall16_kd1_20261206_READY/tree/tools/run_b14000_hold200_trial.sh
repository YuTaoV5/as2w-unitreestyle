#!/usr/bin/env bash
# One bounded B cycle on the B14000 (V6.6) HOLD200 field variant (2026-11-25):
#   A = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5; the stand
#       hold STAYS at 200/4 (no 5 s blend to 55/2, --stand-gain-transition-seconds 0).
#   B = gate-checked DIRECT takeover: the same frame publishes the delivered
#       policy q targets under legs 40/1 (no handoff blend); wheels keep the
#       factory velocity-servo 0/0.5; V6.6 front-wheel actions masked to 0.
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
BUILD=build-b14000-hold200
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/b14000/as2w_b14000_hold200_factory_publish" \
    models/b14000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 20 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'B14000_HOLD200_REMOTE_RC=%d\n' "$rc"
exit "$rc"
