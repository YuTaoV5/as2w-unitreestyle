#!/usr/bin/env bash
# RISE63 factory-pose A-only stand session (AS2W_RISE63_OFFICIAL_STAND_CANDIDATE).
#
# Candidate contract (2026-11-20, see 02_现场操作/RISE63_原厂FixStand_A单独候选_20261120.md):
#   * legs  kp=200 / kd=4  (measured factory ai_stand_up LowCmd)
#   * wheels kp=0 / kd=0.5 / dq=0
#   * target = factory joint-side pose: hip +-0.150 (mirrored), thigh +0.600,
#     calf -1.200 rad, mapped into project config order FL,FR,RL,RR
#   * A: snapshot measured q, single 3 s linear ramp to the target at 200/4
#     (no B1 thigh preload, no 20/3 phase), then FixedStand holds the same
#     target/gains until Y or --stand-hold-seconds.
#   * B is compile-time impossible in this binary (--stand-trial only).
#
# Usage: run_factorystand_field_session.sh factorystand [monitor_seconds] [--hold-seconds N] [--gain-transition-seconds N] [--stand-target-kp K] [--stand-target-kd K]
#        run_factorystand_field_session.sh factorystand-dry-run [monitor_seconds]
# Requires per-session field consent per AGENTS.md. Ctrl+C is not a motion
# e-stop (X / physical e-stop is). --debug is mandatory: the session must
# archive debug_lowcmd.csv (per-frame kp/kd/q targets) so the commanded gains
# and targets can be joined with the 2 ms LowState tau_est stream offline.
# --hold-seconds may go up to 600 s for this candidate only (load-test cell:
# stand once, re-position on four scales, capture per round).
set -u

MODE=${1:-}
DRY_RUN=0
case "$MODE" in
    factorystand) : ;;
    factorystand-dry-run) DRY_RUN=1 ;;
    *) echo "usage: $0 [factorystand|factorystand-dry-run] [monitor_seconds] [options]" >&2; exit 2 ;;
esac

MONITOR_SECONDS=150
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
HOLD_SECONDS=20
GAIN_TRANSITION=0
GAIN_DELAY=0
OFFICIAL_TRAJECTORY=1
DEBUG=1
END_KP=""
END_KD=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --hold-seconds) [[ $# -ge 2 ]] && HOLD_SECONDS=$2; shift 2 ;;
        --gain-transition-seconds) [[ $# -ge 2 ]] && GAIN_TRANSITION=$2; shift 2 ;;
        --gain-transition-delay) [[ $# -ge 2 ]] && GAIN_DELAY=$2; shift 2 ;;
        --official-trajectory) OFFICIAL_TRAJECTORY=1; shift ;;
        --no-trajectory) OFFICIAL_TRAJECTORY=0; shift ;;
        --no-debug) DEBUG=0; shift ;;
        --stand-target-kp) [[ $# -ge 2 ]] && END_KP=$2; shift 2 ;;
        --stand-target-kd) [[ $# -ge 2 ]] && END_KD=$2; shift 2 ;;
        *) echo "FATAL: unexpected session option: $1" >&2; exit 2 ;;
    esac
done
if ! [[ $HOLD_SECONDS =~ ^[0-9]+$ ]] || (( HOLD_SECONDS < 10 || HOLD_SECONDS > 1800 )); then
    echo 'FATAL: --hold-seconds must be 10..1800' >&2
    exit 2
fi
if ! [[ $GAIN_TRANSITION =~ ^[0-9]+$ ]] || (( GAIN_TRANSITION > 60 )); then
    echo 'FATAL: --gain-transition-seconds must be 0..60 (0 = stay at factory 200/4)' >&2
    exit 2
fi
if ! [[ $GAIN_DELAY =~ ^[0-9]+$ ]] || (( GAIN_DELAY > 60 )); then
    echo 'FATAL: --gain-transition-delay must be 0..60' >&2
    exit 2
fi
MIN_MONITOR=$(( HOLD_SECONDS + 90 ))
# Long holds (up to 1800 s) are monitored in <=290 s chunks; the capture window
# may be shorter than the hold (the publisher's debug_lowcmd.csv spans it all).
(( MIN_MONITOR > 900 )) && MIN_MONITOR=900
if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]]; then
    echo 'FATAL: monitor seconds must be numeric' >&2
    exit 2
fi
if (( MONITOR_SECONDS < MIN_MONITOR )); then
    if [[ $DRY_RUN == 1 && $MONITOR_SECONDS -ge 10 ]]; then :; else
        echo "FATAL: monitor seconds must be >= ${MIN_MONITOR}s for this session (rise ~6s + hold ${HOLD_SECONDS}s + squat ~8s + tail)" >&2
        exit 2
    fi
fi
if (( MONITOR_SECONDS > 900 )); then
    echo 'FATAL: monitor seconds must be <= 900' >&2
    exit 2
fi

cd "$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)" || { echo "FATAL: cannot resolve deploy root" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESSION_LABEL=$MODE
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-factorystand
BIN=$BUILD/deploy/robots/as2w/factorystand/as2w_factorystand_publish
YAML=models/factorystand/deploy.yaml
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN hold=${HOLD_SECONDS}s debug=$DEBUG dir=$SESS"
if (( DEBUG == 1 )); then
    AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
    [[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
        log "FATAL: debug recording requires >=1024 MB free before control release (available=${AVAILABLE_MB:-?} MB)"; exit 5;
    }
fi

# ── 1. preflight: binary + audit + SHA (never skipped) ─────────────────────
if [[ ! -x $BIN ]]; then
    log "FATAL: publisher binary missing: $BIN (build it first)"
    exit 4
fi
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  tools/run_factorystand_field_session.sh \
  "$YAML" "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT=$($BIN "$YAML" config/r152_measured.map --stand t2 --stand-trial \
    --interp-sec 3 --squat-sec 4 --offline-audit 2>&1 | tail -1)
log "step1 audit: $AUDIT"
[[ "$AUDIT" == *"AUDIT PASS"* ]] || { log "FATAL: offline audit FAILED"; exit 5; }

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
    # factory motion service active -> must prone first, then release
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
  print("yes" if all(-3.1 < x < -2.3 for x in q) else "no:"+",".join(f"{x:.3f}" for x in q))
except (ValueError,IndexError):
  print("invalid")' 2>/dev/null || echo invalid)
log "step4 prone calf gate=$PRONE_Q"
[[ $PRONE_Q == yes ]] || { log "FATAL: this stand session requires the measured prone four-calf baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + factory A stand (hold=${HOLD_SECONDS}s)"
    exit 0
fi

# ── 5. local monitoring (background, CPRO-local files, 2 ms capture) ───────
# --no-debug skips the debug CSVs AND these monitors (operator asked for a
# no-log run); only the tiny session/publisher text records remain.
log "step5 monitoring: $([[ $DEBUG == 1 ]] && echo "low-capture 2ms + low-protection, 290s chunks" || echo "disabled (--no-debug)")"
run_capture() {
    local remain=$MONITOR_SECONDS first=1 chunk
    while (( remain > 0 )); do
        chunk=$(( remain > 290 ? 290 : remain ))
        if (( first )); then
            nice -n 10 $SDK low-capture $NIC rt/lowstate "$chunk" 2 >"$SESS/low_capture_fast.log" 2>&1 &
            first=0
        else
            nice -n 10 $SDK low-capture $NIC rt/lowstate "$chunk" 2 >>"$SESS/low_capture_fast.log" 2>&1 &
        fi
        echo $! >"$SESS/.cap_child.pid"
        wait $!
        remain=$(( remain - chunk ))
    done
}
run_protection() {
    local remain=$MONITOR_SECONDS first=1 chunk
    while (( remain > 0 )); do
        chunk=$(( remain > 290 ? 290 : remain ))
        if (( first )); then
            nice -n 10 $SDK low-protection $NIC "$chunk" >"$SESS/low_protection.log" 2>&1 &
            first=0
        else
            nice -n 10 $SDK low-protection $NIC "$chunk" >>"$SESS/low_protection.log" 2>&1 &
        fi
        echo $! >"$SESS/.prot_child.pid"
        wait $!
        remain=$(( remain - chunk ))
    done
}
if (( DEBUG == 1 )); then
    run_capture &
    MON1=$!
    run_protection &
    MON2=$!
    rm -f debug_policy.csv debug_lowcmd.csv policy_diag.log
else
    MON1=""
    MON2=""
fi

# ── 6. launch publisher (A-only rise; gain blend automatic; Y = squat) ─────
GAIN_ARGS=()
(( DEBUG == 1 )) && GAIN_ARGS+=(--debug)
if (( GAIN_TRANSITION > 0 )); then
    GAIN_ARGS+=(--stand-gain-transition-seconds "$GAIN_TRANSITION"
                --stand-gain-transition-delay "$GAIN_DELAY")
fi
[[ -n $END_KP ]] && GAIN_ARGS+=(--stand-target-kp "$END_KP")
[[ -n $END_KD ]] && GAIN_ARGS+=(--stand-target-kd "$END_KD")
if (( OFFICIAL_TRAJECTORY == 1 )); then
    GAIN_ARGS+=(--stand-trajectory models/factorystand/stand_trajectory_official.csv)
fi
log "step6 launching: $BIN (factory A stand: 200/4, $( (( OFFICIAL_TRAJECTORY == 1 )) && echo "measured ai_stand_up tape" || echo "linear 3 s ramp" ), hold ${HOLD_SECONDS}s, A-end -> automatic gain blend ${GAIN_TRANSITION}s to end gains ${END_KP:-yaml}/${END_KD:-yaml}; Y squats; debug=${DEBUG})"
log "    >>> Passive ready expected in ~3-5s; then hand the remote to the operator."
log "    >>> FACTORY-STAND: A = rise; A-end = automatic gain blend; Y = squat; X = emergency."
printf 'GO\n' | "$BIN" "$YAML" config/r152_measured.map eth0 \
    --i-confirm-lowcmd-publish --stand-trial \
    --stand t2 --interp-sec 3 --squat-sec 4 \
    --stand-hold-seconds "$HOLD_SECONDS" "${GAIN_ARGS[@]}" \
    2>&1 | tee "$SESS/publisher.log"
RC=${PIPESTATUS[1]}
log "publisher exited rc=$RC"

if (( DEBUG == 1 )); then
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
fi  # DEBUG == 1

sleep 5
for monitor_pid in "$MON1" "$MON2"; do
    [[ -n $monitor_pid ]] && kill -TERM "$monitor_pid" 2>/dev/null || true
done
# Stop the in-flight chunk's subscriber so it cannot keep appending after the
# session directory is archived.
for pidfile in "$SESS/.cap_child.pid" "$SESS/.prot_child.pid"; do
    [[ -f $pidfile ]] && kill -TERM "$(cat "$pidfile")" 2>/dev/null || true
done
[[ -n $MON1 ]] && wait $MON1 2>/dev/null
[[ -n $MON2 ]] && wait $MON2 2>/dev/null
rm -f "$SESS/.cap_child.pid" "$SESS/.prot_child.pid"
log "monitoring done; artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "session complete (mode=$MODE rc=$RC). Copy $SESS back to the workstation logs dir and append INDEX."
exit "$RC"

