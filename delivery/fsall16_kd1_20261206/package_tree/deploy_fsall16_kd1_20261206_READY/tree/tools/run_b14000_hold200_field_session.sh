#!/usr/bin/env bash
# Outdoor deploy-name wrapper for the B14000 HOLD200 variant.
#
# The outdoor standard entry builds the script path from the deploy name
# (tools/run_<name>_field_session.sh) and passes "<name>-dry-run" / "<name>"
# as the first argument. The HOLD200 variant shares the single maintained
# B14000 session body (no duplicated 290-line script), so this wrapper only
# translates the underscore deploy name into the hyphen mode token.
#
# Usage (outdoor launcher): run_b14000_hold200_field_session.sh b14000_hold200[-dry-run] ...
# Usage (manual):           run_b14000_hold200_field_session.sh b14000-hold200[-dry-run] ...
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
RAW=${1:-b14000-hold200}
NORM=${RAW//_/-}
case "$NORM" in
    b14000-hold200|b14000-hold200-dry-run) MODE=$NORM ;;
    *) echo "FATAL: hold200 wrapper expects b14000_hold200[-dry-run] or b14000-hold200[-dry-run], got: $RAW" >&2; exit 2 ;;
esac
exec bash "$HERE/run_b14000_factory_field_session.sh" "$MODE" "${@:2}"
