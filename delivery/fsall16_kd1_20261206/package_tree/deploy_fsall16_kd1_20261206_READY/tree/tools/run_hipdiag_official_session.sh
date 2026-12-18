#!/usr/bin/env bash
# hipdiag OFFICIAL-mode read-only session (O-G / O-S cells).
#
# Read-only capture of the factory stand (task ...20261119_v2.md §2.1):
# NO publisher, NO ReleaseMode, NO control-rights change of any kind. The
# dog must be under the factory ai service the whole time; the operator
# stands/prones it with the FACTORY remote. Captures (all concurrent during
# the main window, since the 2026-11-19 pair probe proved paired read-only
# capture works and cmd-vs-state needs one shared time axis):
#   1. lowcmd-capture probe (whole window): pure rt/lowcmd subscription
#      with a parallel rt/lowstate liveness latch -- decides the LowCmd
#      visibility question (00 audit §1.2) AND pairs cmd with state via
#      low_tick. Zero packets with a live lowstate stream is a valid
#      measurement, not a failure.
#   2. low-capture 2 ms (500 Hz read-only) for the session duration
#   3. low-protection (warning stream)
#
# Usage: run_hipdiag_official_session.sh og [seconds]      # ground, default 120
#        run_hipdiag_official_session.sh os [seconds]      # suspended (only if vendor/field-approved)
#        run_hipdiag_official_session.sh og-dry-run [seconds]
# Requires per-session field consent per AGENTS.md.
set -u

MODE=${1:-}
case "$MODE" in
    og|os) : ;;
    og-dry-run|os-dry-run) : ;;
    *) echo "usage: $0 [og|os|og-dry-run|os-dry-run] [seconds]" >&2; exit 2 ;;
esac
DURATION=120
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && DURATION=$2
if (( DURATION < 30 || DURATION > 300 )); then
    echo 'FATAL: seconds must be 30..300 (stable-window capture length)' >&2
    exit 2
fi
DRY_RUN=0
[[ $MODE == *dry-run* ]] && DRY_RUN=1
if [[ $MODE == os* ]]; then
    echo "[field-session] O-S: suspended official stand -- only run if the vendor/field explicitly approved airborne factory mode (00 audit §4)."
fi

cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESS=/root/field_sessions/${STAMP}_official-${MODE}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE duration=${DURATION}s dry_run=$DRY_RUN dir=$SESS"
[[ -x build-sdk2/as2w_sdk2 ]] || { log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"; exit 4; }
sha256sum tools/run_hipdiag_official_session.sh | tee -a "$LOG"

# ── 1. DDS probe: LowState alive (read-only) ───────────────────────────────
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step1 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
MACHINE=$(echo "$PROBE" | grep -oP 'mode_machine=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { log "FATAL: LowState not flowing (got $PACKETS pkts/s). Robot/link down?"; exit 5; }
[[ "$MACHINE" == 2 ]] || { log "FATAL: mode_machine=$MACHINE (expected 2). Unexpected firmware state."; exit 5; }

# ── 2. factory control MUST be active (this is the official-mode premise) ──
MM=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
log "step2 motion-mode: $MM"
RC_PARSE=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC_PARSE" == 0 ]] || { log "FATAL: CheckMode rc=$RC_PARSE (main controller unreachable?)"; exit 5; }
NAME=$(echo "$MM" | grep -oP 'name=\K\S*' || true)
if [[ -z "$NAME" ]]; then
    log "FATAL: motion service name is EMPTY (control already released)."
    log "       Official-mode capture requires the factory ai service to OWN the dog."
    log "       Restore via SelectMode('ai') with field consent, or run a custom P55 session instead."
    exit 5
fi
log "step2 factory service active: $NAME (premise holds; this script never releases)"
FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
log "step2 fsm: ${FSM:-<unreachable>}"

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-2 PASS; would now (a) operator stands the dog via factory remote, (b) run the ${DURATION}s capture chain"
    exit 0
fi

# ── 3. operator stands the dog (factory remote) ────────────────────────────
log "step3 stand the dog with the FACTORY remote now; this script only watches."
log "step3 waiting for an official stand FSM (ai_stand_up or standing ai_free_walk; 2026-11-09/19 field records: standing = ai_free_walk), up to 120 s..."
FSM=""
for i in $(seq 1 60); do
    sleep 2
    FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
    echo "$FSM" | grep -qE 'ai_stand_up|ai_free_walk' && break
done
echo "$FSM" | grep -qE 'ai_stand_up|ai_free_walk' || { log "FATAL: never reached an official stand FSM (last: ${FSM:-<unreachable>}); aborting read-only capture"; exit 5; }
log "step3 official stand confirmed: $FSM"

# ── 4. main capture window (500 Hz read-only + protection stream) ─────────
# The LowCmd probe runs CONCURRENTLY with the whole window (not before it):
# the pair probe of 2026-11-19 proved concurrent read-only capture works, and
# a full-window probe puts cmd and state on one time axis (low_tick pairing),
# which the official-vs-P55 e_q static-sag comparison needs.
log "step3b LowCmd probe launches with the main window below (concurrent, ${DURATION}s, read-only, zero packets is a valid result)"
# NOTE: binary arg order is NIC TOPIC SECONDS PERIOD_MS (field.sh reorders for
# its own users; here we call the binary directly -- topic comes second).
nice -n 10 $SDK lowcmd-capture $NIC rt/lowcmd $DURATION 10 >"$SESS/lowcmd_capture.log" 2>&1 &
MON0=$!
log "step4 ${DURATION}s capture window starting -- keep the dog still (lowcmd probe + low-capture 2ms + low-protection, all read-only)"
nice -n 10 $SDK low-capture $NIC rt/lowstate $DURATION 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC $DURATION >"$SESS/low_protection.log" 2>&1 &
MON2=$!
wait $MON0 2>/dev/null
PROBE_RC=$?
wait $MON1 2>/dev/null
wait $MON2 2>/dev/null
log "step4b probe rc=$PROBE_RC (nonzero only if the lowstate liveness latch also failed)"
grep -a 'LOWCMD_CAPTURE_RESULT' "$SESS/lowcmd_capture.log" | tail -1 | tee -a "$LOG"

# ── 5. archive ─────────────────────────────────────────────────────────────
log "step5 capture done; prone the dog with the FACTORY remote now (ai_damping)."
log "monitoring artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "session complete (mode=$MODE). Copy $SESS back to the workstation logs dir, fill experiment_manifest.csv (support/consent/probe result) and append INDEX."
exit 0
