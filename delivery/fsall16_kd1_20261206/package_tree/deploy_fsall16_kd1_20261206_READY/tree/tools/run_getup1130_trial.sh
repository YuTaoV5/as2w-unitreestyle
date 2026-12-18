#!/usr/bin/env bash
# One bounded B get-up chain on the GETUP1130 build
# (delivery AS2W_FALLRECOVERY_DUAL_DEPLOY_20261130: random_getup model_159 +
# push_retry model_119, 42 obs / 12 leg act, legs 85/3.2, delivered handover FSM).
#
# From the standard prone pose, B once =
#   knee pre-open (~2.5 s, body lifts ~3 cm; SKIPPED when the measured legs are
#   already inside the contract envelope)
#   -> PolicyGetup (random_getup; push_retry takes over on the same timeline if
#      the robot is disturbed mid-rise; 12 s cap)
#   -> GetupHold (policy's own last target held at 85/3.2; Y or
#      --stand-hold-seconds squats)
#   -> FixSquat.
# A is disabled in this build. One B chain per session. X requests emergency
# damping. Debug recording is mandatory until the real-robot get-up behaviour is
# characterized. Requires per-action operator consent (AGENTS.md).
set -u
DEBUG=1
HOLD_SECONDS=30
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) DEBUG=1; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --stand-hold-seconds)
            [[ $# -ge 2 ]] && HOLD_SECONDS=$2; shift 2 ;;
        *) echo "FATAL: unexpected trial option: $1" >&2; exit 2 ;;
    esac
done
BUILD=build-getup1130
EXTRA=()
[[ $DEBUG == 1 ]] && EXTRA=(--debug)
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/getup1130/as2w_getup1130_publish" \
    models/getup1130/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --getup-trial \
    --stand-hold-seconds "$HOLD_SECONDS" "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'GETUP1130_REMOTE_RC=%d\n' "$rc"
exit "$rc"
