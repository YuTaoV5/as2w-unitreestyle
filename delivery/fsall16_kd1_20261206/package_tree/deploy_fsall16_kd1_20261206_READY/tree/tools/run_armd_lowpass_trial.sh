#!/usr/bin/env bash
# One armD-LP40 B cycle only: A fixed stand, B 2s zero-command handoff +
# capped 10s forced-zero PolicyWalk with a 40 ms first-order low-pass on LEG
# position targets only (wheels bypass; matches the R1199 field-proven LP40
# recipe). Auto Brake/ReturnStand, Y (or 15s timeout) controlled squat.
# This is a NEW armD revision (training contract has filter:none; MuJoCo
# envelope re-verified on this revision). --policy-lowpass-ms is PINNED to
# 40; other values have no offline verification. Requires explicit consent
# for this individual robot experiment.
set -u
if [[ $# -ne 0 ]]; then
    echo 'Usage: run_armd_lowpass_trial.sh' >&2
    exit 2
fi
cd /root/as2w_deploy || exit 4
printf 'GO\n' | ./build-armd-lowpass/deploy/robots/as2w/armd/as2w_armd_lowpass_publish \
    models/armd/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t1-stiff \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --policy-lowpass-ms 40
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'ARMD_LP_ZERO_B_REMOTE_RC=%d\n' "$rc"
exit "$rc"
