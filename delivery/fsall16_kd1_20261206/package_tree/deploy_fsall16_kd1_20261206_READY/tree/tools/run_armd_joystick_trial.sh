#!/usr/bin/env bash
# One armD bounded joystick cycle: A fixed stand (droop-calibrated t2-cal),
# B 2s zero handoff then LY vx within +-0.25 m/s and RX right-yaw -0.05
# (only while vx >= 0.10) for max 60 s, 40 ms leg-only low-pass active
# (wheels bypass), A brakes, Y squats, X emergency. LX/left yaw ignored;
# pure turns and left arcs are dual-simulator failures and stay banned.
# The --policy-lowpass-ms value is PINNED to 40 (field-proven recipe);
# other values have no offline verification. Requires explicit consent
# for this individual robot experiment.
set -u
if [[ $# -ne 0 ]]; then
    echo 'Usage: run_armd_joystick_trial.sh' >&2
    exit 2
fi
cd /root/as2w_deploy || exit 4
printf 'GO\n' | ./build-armd-joystick/deploy/robots/as2w/armd/as2w_armd_joystick_publish \
    models/armd/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --zero-b-trial --stand t1-stiff \
    --interp-sec 3 --squat-sec 4 --stand-hold-seconds 30 \
    --policy-lowpass-ms 40
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'ARMD_JOYSTICK_REMOTE_RC=%d\n' "$rc"
exit "$rc"
