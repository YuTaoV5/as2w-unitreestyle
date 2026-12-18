#!/usr/bin/env bash
# One bounded TWO-STAGE cycle on the 1126 delivery pair (V66GLIDE):
#   AS2W V7.5 (AS2W-V6.6-AS2W V7.5, rise onto the two rear wheels)
#   glide-26000 (as2w-biped-glide-26000, two-leg rear-wheel gliding)
#
#   A  = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5, factory
#        pose (unchanged standard; no 55/2 blend).
#   B#1= gate-checked direct takeover -> B14000 rear-wheel rise, zero command,
#        <= 10 s. B during the rise is deferred until the reared stance is
#        settled (gx <= -0.90, |gy| <= 0.30 for 0.30 s).
#   B#2= direct takeover -> glide-26000, stick live: LY -> vx (|vx| <= 0.5 m/s,
#        reverse allowed, linear in travel), RX -> wz (|wz| <= 0.5 rad/s),
#        <= 60 s.
#   Y  = FixSquat; X = emergency passive. If B#2 never comes, the rise cap
#        freezes the reared stance for 5 s and then dismounts on its own.
#
# Both stages publish their OWN delivered kp/kd/qtarget (legs 25/0.8, wheels
# 0/0.5) in the same frame as the handover: no target/gain blend anywhere.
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
BUILD=build-v66glide-factory
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/v66glide/as2w_v66glide_factory_publish" \
    models/b14000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 20 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'V66GLIDE_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
