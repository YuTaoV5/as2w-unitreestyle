#!/usr/bin/env bash
# One bounded HIMSTRICT cycle on the FACTORYSTAND A-rise contract
# (2026-11-25 revised standard).
#
# A  : measured factory ai_stand_up rise tape, legs kp=200/kd=4 HELD (no
#      end-gain transition), wheels 0/0.5, ending on the pigeon-toe stand
#      (map frame hip FL/RL -0.15, FR/RR +0.15, thigh +0.60, calf -1.20) —
#      EXACTLY the HIMSTRICT default_joint_pos entry pose (entry_exit.md §1).
# B  : gate passes -> SAME-FRAME direct switch into the policy (no handoff
#      blend); the policy then runs with its own kp/kd/q targets.
#    Command envelope (walking field trial, operator request 2026-11-28;
#    supersedes the 2026-11-27 first-flight vx 0.10 / wz 0.10):
#    LY vx <= 0.50 m/s — INSIDE the delivered closed-loop eval domain (tape
#    fwd +0.72 / rev -0.64). The training deadzone (|vx,vy| <= 0.2 ->
#    zeroed) is PRESERVED: small stick = stand, pushing past ~17%
#    deflection crosses it and drives. RX wz <= 0.30 rad/s turns. LX
#    ignored (vy locked 0: lateral unverified, known_failures F6).
# A/Y: early brake (A) / squat (Y); X = emergency damping.
#
# Field-only outer guards inside the controller: wheel dq_target capped at
# +/-40 rad/s (2026-11-28 walking envelope — the delivered tape commands
# up to ~35 rad/s at vx 0.72, so the old +/-6 first-flight cap would clip
# mid-walk), tilt stop at projected_gravity_z > -0.5 (60 deg,
# entry_exit.md §2).
#
# The hip frame comes from config/r152_measured.map (hip sign +1 since
# 2026-11-23). The publisher prints "HIP FRAME: map hip sign=1" and the
# session script refuses to run without it. Debug recording is mandatory.
# Requires per-action operator consent.
set -u
DEBUG=1
VX_LIMIT=0.50
WZ_LIMIT=0.30
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --vx-limit) [[ $# -ge 2 ]] && VX_LIMIT=$2; shift 2 ;;
        --wz-limit) [[ $# -ge 2 ]] && WZ_LIMIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-himstrict-factory
EXTRA=(--debug --vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
[[ $DEBUG == 0 ]] && EXTRA=(--vx-limit "$VX_LIMIT" --wz-limit "$WZ_LIMIT")
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/himstrict/as2w_himstrict_factory_publish" \
    models/himstrict/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t2 \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    --stand-gain-transition-seconds 0 \
    --stand-gain-transition-delay 0 "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'HIMSTRICT_FACTORY_REMOTE_RC=%d\n' "$rc"
exit "$rc"
