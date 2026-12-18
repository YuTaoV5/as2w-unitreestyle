#!/usr/bin/env bash
# Official-mode NATIVE MOTION SEQUENCE read-only capture (2026-11-24).
#
# The dog stays under the factory ai service the WHOLE time. The operator
# drives the FACTORY remote through: remote stand-up -> switch to ai walk ->
# walking -> lie down (ai_damping). This script NEVER publishes, never
# releases control rights; it only records (all concurrent on one window):
#   1. lowcmd-capture (rt/lowcmd subscription, 5 ms sampling): per-axis
#      mode/q/dq/kp/kd/tau the FACTORY controller commands + low_tick
#      pairing -- the kp/kd + q_target transition curves across the
#      stand-up -> walk switch are the point of this capture.
#   2. low-capture 2 ms (rt/lowstate): actual q/dq/tau_est feedback.
#   3. low-protection: board/motor warning stream.
#   4. fsm_trace: read-only GetState poll every 2 s to timestamp the FSM
#      phase boundaries (ai_damping -> ai_stand_up -> ai_free_walk ...).
#
# Usage: run_official_native_seq_session.sh native-seq [seconds]   (default 240, 30..300)
#        run_official_native_seq_session.sh native-seq-dry-run [seconds]
# Requires per-session field consent per AGENTS.md: the MOTION is entirely
# the operator's (factory remote); this script is read-only.
set -u

MODE=${1:-}
case "$MODE" in
    native-seq) : ;;
    native-seq-dry-run) : ;;
    *) echo "usage: $0 [native-seq|native-seq-dry-run] [seconds]" >&2; exit 2 ;;
esac
DURATION=240
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && DURATION=$2
if (( DURATION < 30 || DURATION > 300 )); then
    echo 'FATAL: seconds must be 30..300' >&2; exit 2
fi
DRY_RUN=0
[[ $MODE == *dry-run* ]] && DRY_RUN=1

cd /root/as2w_official_stand_candidate || { echo "FATAL: candidate tree missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESS=/root/field_sessions/${STAMP}_official-${MODE}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE duration=${DURATION}s dry_run=$DRY_RUN dir=$SESS"
[[ -x build-sdk2/as2w_sdk2 ]] || { log "FATAL: build-sdk2/as2w_sdk2 missing"; exit 4; }
sha256sum tools/run_official_native_seq_session.sh | tee -a "$LOG"
AVAILABLE_MB=$(df -Pm /root | awk 'END{print $4}')
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
    log "FATAL: capture needs >=1024 MB free (available=${AVAILABLE_MB:-?} MB)"; exit 5; }
log "disk free ${AVAILABLE_MB} MB"

# ── 1. LowState alive (read-only) ──────────────────────────────────────────
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step1 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
MACHINE=$(echo "$PROBE" | grep -oP 'mode_machine=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { log "FATAL: LowState not flowing (got $PACKETS pkts/s). Robot/link down?"; exit 5; }
[[ "$MACHINE" == 2 ]] || { log "FATAL: mode_machine=$MACHINE (expected 2). Unexpected firmware state."; exit 5; }

# ── 2. factory control MUST be active (premise of native capture) ──────────
MM=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
log "step2 motion-mode: $MM"
RC_PARSE=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC_PARSE" == 0 ]] || { log "FATAL: CheckMode rc=$RC_PARSE (main controller unreachable?)"; exit 5; }
NAME=$(echo "$MM" | grep -oP 'name=\K\S*' || true)
[[ -n $NAME ]] || { log "FATAL: motion service name is EMPTY (control already released)."; exit 5; }
log "step2 factory service active: $NAME (this script never releases)"
FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
log "step2 fsm at start: ${FSM:-<unreachable>}"

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-2 PASS; would now run the ${DURATION}s capture window (operator drives the factory remote)"
    exit 0
fi

# ── 3. capture window: operator drives the factory remote through the seq ──
log "step3 ${DURATION}s window starting NOW: operator drives FACTORY remote (stand-up -> ai walk -> walking -> lie down). All monitors read-only."
nice -n 10 $SDK lowcmd-capture $NIC rt/lowcmd $DURATION 5 >"$SESS/lowcmd_capture.log" 2>&1 &
MON0=$!
nice -n 10 $SDK low-capture $NIC rt/lowstate $DURATION 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC $DURATION >"$SESS/low_protection.log" 2>&1 &
MON2=$!
(
    END=$(( $(date +%s) + DURATION ))
    while (( $(date +%s) < END )); do
        TS=$(date +%H:%M:%S.%3N)
        FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
        echo "$TS $FSM"
        sleep 2
    done
) >"$SESS/fsm_trace.log" 2>&1 &
MON3=$!
wait $MON0 2>/dev/null; PROBE_RC=$?
wait $MON1 2>/dev/null; LOW_RC=$?
wait $MON2 2>/dev/null; PROT_RC=$?
wait $MON3 2>/dev/null; FSM_RC=$?
log "step4 monitor rc: lowcmd=$PROBE_RC low=$LOW_RC protection=$PROT_RC fsm_trace=$FSM_RC"
grep -a 'LOWCMD_CAPTURE_RESULT' "$SESS/lowcmd_capture.log" | tail -1 | tee -a "$LOG"
log "step5 capture done; leave the dog prone via FACTORY remote (ai_damping)."
log "monitoring artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "session complete (mode=$MODE). Copy $SESS back to the workstation and append INDEX."
exit 0
