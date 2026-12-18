#!/usr/bin/env bash
# One armD B cycle only: A fixed stand, B 2s zero-command handoff + capped
# 10s forced-zero PolicyWalk, automatic Brake/ReturnStand, Y (or 15s timeout)
# controlled squat. No joystick motion in this build (armD zero-B library
# accepts only the exact zero command; sticks never command motion).
# Requires explicit consent for this individual robot experiment.
set -u
if [[ $# -ne 0 ]]; then
    echo 'Usage: run_armd_zero_b_trial.sh' >&2
    exit 2
fi
cd /root/as2w_deploy || exit 4
printf 'GO\n' | ./build-armd-zero-b/deploy/robots/as2w/armd/as2w_armd_publish \
    models/armd/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t1-stiff \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'ARMD_ZERO_B_REMOTE_RC=%d\n' "$rc"
exit "$rc"
