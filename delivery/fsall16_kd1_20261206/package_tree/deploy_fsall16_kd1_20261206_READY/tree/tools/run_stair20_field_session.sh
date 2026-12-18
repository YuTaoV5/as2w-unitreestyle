#!/usr/bin/env bash
# STAIR20 (AS2-W 20 cm x 9 straight stairs) — bounded field session.
#
# Same non-skippable sequence as the validated factory sessions:
#   1. preflight: publisher binary + map/tape/onnx SHA + offline audit PASS +
#      "HIP FRAME: map hip sign=1" + "STAIR20 AUDIT PASS" + factory direct line
#      (refuses any pre-2026-11-23 binary or a map whose hip rows were flipped)
#   2. DDS probe: LowState alive, mode_machine=2, no other LowCmd process
#   3. control rights: factory (name=ai) -> prone -> ReleaseMode; or already
#      released -> continue
#   4. LowState 2s quality check (~1 kHz, 16-axis mode=0) + prone calf gate
#   5. local monitoring (low-capture 2ms + low-protection, niced)
#   6. launch the gated publisher
#
# Motion contract (2026-11-30, single policy, STANDALONE — not a chain):
#   A = measured factory ai_stand_up tape, 200/4 HELD, factory pose
#   B = gate-checked same-frame takeover; holds cmd 0 until the operator
#       pushes the stick forward once -> LATCHED 0.50 m/s (release does not stop); 40 s cap
#   Y = squat, A in walk = brake -> stand, X = emergency damping
#
# Usage: run_stair20_field_session.sh stair20 [monitor_seconds] [--debug] [--rise-exit squat]
#        run_stair20_field_session.sh stair20-dry-run [monitor_seconds]
# Requires per-session field consent per AGENTS.md; Ctrl+C is not a motion
# e-stop (X / physical e-stop is).
set -u

MODE=stair20
MONITOR_SECONDS=120
DRY_RUN=0
case "${1:-}" in
    stair20) MODE=stair20 ;;
    stair20-dry-run) MODE=stair20; DRY_RUN=1 ;;
    dry-run) MODE=stair20; DRY_RUN=1 ;;
    *) echo "usage: $0 [stair20|stair20-dry-run|dry-run] [monitor_seconds] [--debug] [--rise-exit squat]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
RISE_EXIT=squat
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;  # accepted for launcher compatibility; always on
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --flatstep-exit-wheel-dq|--flatstep-rise-exit-wheel-dq)
            # generic laptop entry may append these; they do not apply here
            [[ $# -ge 2 ]] && shift 2 ;;
        *) echo "FATAL: unexpected session option: $1" >&2; exit 2 ;;
    esac
done
if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS < 90 || MONITOR_SECONDS > 300 )); then
    [[ $DRY_RUN == 1 && $MONITOR_SECONDS =~ ^[0-9]+$ && $MONITOR_SECONDS -ge 10 && $MONITOR_SECONDS -le 300 ]] || {
        echo 'FATAL: monitor seconds must be 90..300 for motion (10..300 for dry-run)' >&2
        exit 2
    }
fi

cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESSION_LABEL=$MODE
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=stair20-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-stair20
LAUNCH="bash tools/run_stair20_trial.sh"
BIN=$BUILD/deploy/robots/as2w/stair20/as2w_stair20_publish
MAP=config/r152_measured.map
TAPE=models/factorystand/stand_trajectory_official.csv
ONNX=models/stair20/policy_20cm.onnx
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
    log "FATAL: debug recording requires >=1024 MB free before control release (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight: binary + SHA + audit + hip frame (never skipped) ─────────
for f in "$BIN" "$MAP" "$TAPE" "$ONNX"; do
    [[ -f $f ]] || { log "FATAL: missing $f (build/sync first)"; exit 4; }
done
[[ -x $BIN ]] || { log "FATAL: publisher binary not executable: $BIN"; exit 4; }
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/stair20/stair20_controller.cpp \
  deploy/robots/as2w/stair20/stair20_controller.hpp \
  deploy/robots/as2w/stair20/CMakeLists.txt \
  tools/run_stair20_trial.sh tools/run_stair20_field_session.sh \
  "$MAP" "$TAPE" models/stair20/deploy.yaml "$ONNX" "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_ALL=$($BIN models/stair20/deploy.yaml "$MAP" --stand t2 --zero-b-trial \
    --stand-trajectory "$TAPE" \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --offline-audit 2>&1)
AUDIT=$(echo "$AUDIT_ALL" | tail -1)
log "step1 audit: $AUDIT"
[[ "$AUDIT" == *"AUDIT PASS"* ]] || { log "FATAL: offline audit FAILED"; exit 5; }
# Hip-frame guard: a binary built before 2026-11-23 does not print this line
# and would mirror every stored pose against the +1 map. Refuse it.
echo "$AUDIT_ALL" | grep -q 'HIP FRAME: map hip sign=1' || {
    log "FATAL: binary/map hip frame mismatch (no 'HIP FRAME: map hip sign=1'); rebuild build-stair20"; exit 5;
}
echo "$AUDIT_ALL" | grep -a 'HIP FRAME' | tee -a "$LOG"
echo "$AUDIT_ALL" | grep -a 'FACTORY-STAND AUDIT PASS' | tee -a "$LOG"
echo "$AUDIT_ALL" | grep -q 'FACTORY-STAND DIRECT AUDIT PASS' || {
    log "FATAL: 2026-11-25 direct-takeover audit line missing; rebuild build-stair20"; exit 5;
}
# STAIR20 contract line: wheel dq KEPT in the observation (wheel-feedback).
echo "$AUDIT_ALL" | grep -q 'STAIR20 AUDIT PASS' || {
    log "FATAL: 'STAIR20 AUDIT PASS' missing (wrong binary or a zeroed wheel-dq contract); rebuild build-stair20"; exit 5;
}
echo "$AUDIT_ALL" | grep -a 'STAIR20 AUDIT PASS' | tee -a "$LOG"

# ── 2. DDS probe: LowState alive (read-only) ───────────────────────────────
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step2 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
MACHINE=$(echo "$PROBE" | grep -oP 'mode_machine=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { log "FATAL: LowState not flowing (got $PACKETS pkts/s). Robot/link down?"; exit 5; }
[[ "$MACHINE" == 2 ]] || { log "FATAL: mode_machine=$MACHINE (expected 2). Unexpected firmware state."; exit 5; }

# ── 3. control rights ──────────────────────────────────────────────────────
check_mode() { $SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode'; }
get_fsm() { $SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name'; }

MM=$(check_mode)
log "step3 motion-mode: $MM"
RC_PARSE=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC_PARSE" == 0 ]] || { log "FATAL: CheckMode rc=$RC_PARSE (main controller unreachable?)"; exit 5; }
NAME=$(echo "$MM" | grep -oP 'name=\K\S*' || true)

if [[ -n "$NAME" ]]; then
    [[ $DRY_RUN == 1 ]] && { log "dry-run: factory mode ($NAME); would stand-down-if-standing + ReleaseMode here"; exit 0; }
    log "step3 factory control ($NAME): ensure prone before releasing"
    FSM=$(get_fsm)
    log "step3 current fsm: ${FSM:-<unreachable>}"
    if ! echo "$FSM" | grep -q 'ai_damping'; then
        log "step3 not prone -> official stand-down"
        $SDK sport-command $NIC stand-down >>"$LOG" 2>&1
        for i in $(seq 1 15); do
            sleep 2
            FSM=$(get_fsm)
            log "step3 wait prone ($i): ${FSM:-<unreachable>}"
            echo "$FSM" | grep -q 'ai_damping' && break
        done
        if ! echo "$FSM" | grep -q 'ai_damping'; then
            log "step3 stand-down RPC did not reach ai_damping; use the FACTORY REMOTE to prone the dog now."
            log "step3 waiting up to 60s for ai_damping via remote..."
            for i in $(seq 1 30); do
                sleep 2
                FSM=$(get_fsm)
                echo "$FSM" | grep -q 'ai_damping' && break
            done
            echo "$FSM" | grep -q 'ai_damping' || { log "FATAL: dog not prone; aborting, no ReleaseMode"; exit 5; }
        fi
    fi
    log "step3 prone confirmed -> ReleaseMode"
    REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode')
    log "step3 release: $REL"
    echo "$REL" | grep -q 'rc=0' || { sleep 5; REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode'); log "step3 release retry: $REL"; }
    echo "$REL" | grep -q 'rc=0' || { log "FATAL: ReleaseMode failed"; exit 5; }
    MM2=$(check_mode)
    log "step3 recheck: $MM2"
    echo "$MM2" | grep -q 'name=$' || echo "$MM2" | grep -qE 'name= *$' || { log "FATAL: service still active after release"; exit 5; }
else
    log "step3 already released (name empty) -> continue"
fi

# ── 4. LowState quality check: ~1 kHz + 16-axis mode=0 (no other writer) ──
CAP=$($SDK low-capture $NIC rt/lowstate 2 200 2>&1 | grep -a '^LOW_SAMPLE,' | tail -1)
log "step4 sample: $(echo "$CAP" | cut -c1-120)"
N=$(echo "$CAP" | grep -oP '^\s*LOW_SAMPLE,[0-9.]+,\K[0-9]+' || echo 0)
MODES16=$(echo "$CAP" | python3 -c '
import sys
line = sys.stdin.read().strip()
f = line.split(",")
if len(f) < 14 + 35*6: print("?"); sys.exit()
modes = set(f[14+i*6+4] for i in range(16))
print(",".join(sorted(modes)))' 2>/dev/null || echo '?')
log "step4 packets=$N 16-axis modes={$MODES16}"
[[ "$N" -ge 1500 ]] || { log "FATAL: LowState degraded ($N/2s, expect >=1500)"; exit 5; }
[[ "$MODES16" == "0" ]] || { log "FATAL: 16-axis mode={$MODES16} but expected all 0 — another LowCmd writer is active! Close it first."; exit 5; }
PRONE_Q=$(echo "$CAP" | python3 -c '
import sys
f=sys.stdin.read().strip().split(",")
try:
 q=[float(f[14+i*6]) for i in (2,5,8,11)]
 print("yes" if all(-3.0 < x < -2.4 for x in q) else "no:"+",".join(f"{x:.3f}" for x in q))
except (ValueError,IndexError):
 print("invalid")' 2>/dev/null || echo invalid)
log "step4 prone calf gate=$PRONE_Q"
[[ $PRONE_Q == yes ]] || { log "FATAL: stair20 trial requires measured prone four-calf baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + stair20 launcher (A 200/4, B holds cmd 0 then stick-forward latches 0.50 m/s, Y squat)"
    exit 0
fi

# ── 5. local monitoring (background, CPRO-local files) ─────────────────────
log "step5 starting ${MONITOR_SECONDS}s monitoring (low-capture 2ms + low-protection)"
nice -n 10 $SDK low-capture $NIC rt/lowstate $MONITOR_SECONDS 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC $MONITOR_SECONDS >"$SESS/low_protection.log" 2>&1 &
MON2=$!
rm -f debug_policy.csv debug_lowcmd.csv

# ── 6. launch publisher (its own verified wake sequence) ──────────────────
log "step6 launching: $LAUNCH --debug"
log "    >>> Passive ready expected in ~3-5s; then hand the remote to the operator."
log "    >>> A = factory 200/4 rise on the measured ai_stand_up tape (HELD, no 55/2 blend)."
log "    >>> B = gate-checked same-frame takeover: holds cmd 0 (abort with Y/A here); FIRST forward stick push LATCHES 0.50 m/s (release does NOT stop)."
log "    >>> Y = squat (normal end on the top platform); A in walk = brake -> FixedStand; X = emergency. 40 s walk cap."
$LAUNCH --debug 2>&1 | tee "$SESS/publisher.log"
RC=${PIPESTATUS[0]}
log "publisher exited rc=$RC"

if [[ -f policy_diag.log ]]; then
    cp policy_diag.log "$SESS/policy_diag.log"
    rm -f policy_diag.log
    log "policy diagnostics archived: policy_diag.log ($(wc -l < "$SESS/policy_diag.log") lines)"
fi
for name in debug_policy.csv debug_lowcmd.csv; do
    if [[ -s $name ]]; then
        mv -- "$name" "$SESS/$name"
        log "debug diagnostics archived: $name ($(wc -l < "$SESS/$name") lines)"
    else
        log "FATAL: debug diagnostics missing or empty: $name"
        RC=1
    fi
done
grep -q 'DEBUG_LOWCMD_RESULT .*dropped=0 .*file_ok=1' "$SESS/publisher.log" || {
    log 'FATAL: debug LowCmd capture dropped rows or writer failed'; RC=1;
}
grep -q 'DEBUG_POLICY_RESULT .*file_ok=1' "$SESS/publisher.log" || {
    log 'FATAL: debug policy capture writer failed'; RC=1;
}

sleep 5
for monitor_pid in "$MON1" "$MON2"; do
    kill -TERM "$monitor_pid" 2>/dev/null || true
done
wait $MON1 2>/dev/null
wait $MON2 2>/dev/null
log "monitoring done; artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "session complete (mode=$MODE rc=$RC). Copy $SESS back to the workstation logs dir and append INDEX."
exit "$RC"
