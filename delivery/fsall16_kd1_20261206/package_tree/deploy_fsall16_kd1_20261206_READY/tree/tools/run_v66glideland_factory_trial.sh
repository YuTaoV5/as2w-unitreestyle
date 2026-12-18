#!/usr/bin/env bash
# One bounded THREE-STAGE chain on the 1126 delivery trio (V66GLIDELAND):
#   AS2W V7.5 (AS2W-V6.6-B14000, rise onto the two rear wheels)   [B#1]
#   glide-26000  (as2w-biped-glide-26000, two-leg rear-wheel glide)  [B#2]
#   land-19a.10   (AS2W-landing-19a.10-31800, two wheels -> four)       [Y]
#
#   A  = measured factory ai_stand_up tape, legs 200/4, wheels 0/0.5, factory
#        pose (unchanged standard; no 55/2 blend).
#   B#1= gate-checked direct takeover -> B14000 rear-wheel rise, zero command,
#        <= 10 s. B during the rise is deferred until the reared stance is
#        settled (gx <= -0.90, |gy| <= 0.30 for 0.30 s).
#   B#2= direct takeover -> glide-26000, stick live: LY -> vx (|vx| window
#        0.30..0.50 m/s, reverse allowed, linear in travel), RX -> wz
#        (|wz| <= 0.5 rad/s). NO time cap in this build (operator 2026-11-26):
#        the glide runs until Y (or the 900 s session backstop).
#   Y  = land-19a.10, direct takeover, <= 10 s -> LandHold (four-wheel stance,
#        wheels ramped to zero). Y AGAIN in the hold = FixSquat.
#        Y is only accepted when the reared stance is settled; A/B are ignored
#        in the hold; X = emergency passive in any state.
#   If B#2 never comes, the rise cap freezes the reared stance for 5 s and then
#   dismounts on its own (unchanged two-stage behaviour).
#
# Every stage publishes its OWN delivered kp/kd/qtarget (rise 40/1, glide
# 25/0.8 + wheels 0/0.5, landing 40/1 + wheels 0/1) in the same frame as the
# handover: no target/gain blend anywhere.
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
BUILD=build-v66glideland-factory
EXTRA=(--debug --rise-exit "$RISE_EXIT")
[[ $DEBUG == 0 ]] && EXTRA=(--rise-exit "$RISE_EXIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/v66glideland/as2w_v66glideland_factory_publish" \
    models/b14000/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 20 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --glide-model models/glide/deploy.yaml \
    --land-model models/land/deploy.yaml \
    "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'V66GLIDELAND_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
