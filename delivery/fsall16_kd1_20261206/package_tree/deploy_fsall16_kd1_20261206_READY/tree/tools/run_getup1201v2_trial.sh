#!/usr/bin/env bash
# One bounded B get-up chain on the GETUP1201V2 build (delivery
# AS2W_FALLRECOVERY_DUAL_DEPLOY_v1.2_20261201 rev2: same policy as GETUP1201,
# pre-open patch v2 = prone joint tidy P0 thigh -> P1/P2 hip -> P3 calf -2.40 at
# 200/4, no takeover ramp; policy phase still 85/3.2).
#
# From the standard prone pose, B once =
#   prone joint tidy (~2.5 s at 200/4: P0 thigh -> 1.53, P1/P2 hip -> +-0.15,
#   P3 calf -> -2.40; skipped when the measured legs are already inside the
#   contract envelope) + settle gate (hip<0.12 rad, others<0.05 rad,
#   max|dq|<0.15 rad/s for 0.2 s; not settled -> no rise attempt)
#   -> PolicyGetup (random_getup model_599; push_retry on disturbance; 12 s cap;
#      policy gains 85/3.2)
#   -> GetupHold (frozen last target, policy 85/3.2; Y or --stand-hold-seconds)
#   -> FixSquat.
# A is disabled in this build. One B chain per session. X = emergency damping.
# Requires per-action operator consent (AGENTS.md).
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
BUILD=build-getup1201v2
EXTRA=()
[[ $DEBUG == 1 ]] && EXTRA=(--debug)
cd /root/as2w_deploy || exit 4
printf 'GO\n' | "./$BUILD/deploy/robots/as2w/getup1201v2/as2w_getup1201v2_publish" \
    models/getup1201v2/deploy.yaml config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --getup-trial \
    --stand-hold-seconds "$HOLD_SECONDS" "${EXTRA[@]}"
statuses=("${PIPESTATUS[@]}")
rc=${statuses[1]}
printf 'GETUP1201V2_REMOTE_RC=%d\n' "$rc"
exit "$rc"
