#!/usr/bin/env bash
# Bounded standing single-hip identification session (2026-11-23).
#
# Same non-skippable preflight as the validated stand sessions:
#   1. binary + map/tape SHA + offline audit PASS + "HIP FRAME: map hip
#      sign=1" + "HIP PROBE AUDIT PASS"
#   2. DDS probe: LowState alive, mode_machine=2
#   3. control rights: factory -> prone -> ReleaseMode (or already released)
#   4. LowState 2s quality check (~1 kHz, 16-axis mode=0) + prone calf gate
#   5. local monitoring (low-capture 2ms + low-protection, niced)
#   6. launch: A factory rise (200/4 tape) -> 5 s blend to 55/2 ->
#      ONE hip smoothstep +amp/hold/return -> hold; Y squats; 20 s timeout
#      squats; B is compile-time inert; X = emergency damping
#
# Usage: run_r4000_hip_probe_field_session.sh hip-probe [monitor_seconds]
#        run_r4000_hip_probe_field_session.sh hip-probe-dry-run [monitor_seconds]
# The probe parameters are fixed here on purpose (one validated shape):
# FL_hip, +0.05 rad model frame, delay 6 s, ramp 0.5 s, hold 1 s.
# Requires per-session field consent per AGENTS.md; Ctrl+C is not a motion
# e-stop (X / physical e-stop is).
set -u

MODE=hip-probe
MONITOR_SECONDS=150
DRY_RUN=0
case "${1:-}" in
    hip-probe) MODE=hip-probe ;;
    hip-probe-dry-run) MODE=hip-probe; DRY_RUN=1 ;;
    dry-run) MODE=hip-probe; DRY_RUN=1 ;;
    *) echo "usage: $0 [hip-probe|hip-probe-dry-run|dry-run] [monitor_seconds]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;  # accepted for launcher compatibility; always on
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
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=r4000-hip-probe-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-r4000-hip-probe
LAUNCH="bash tools/run_r4000_hip_probe_trial.sh"
BIN=$BUILD/deploy/robots/as2w/r4000/as2w_r4000_hip_probe_publish
MAP=config/r152_measured.map
TAPE=models/factorystand/stand_trajectory_official.csv
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0
PROBE_ARGS=(--stand t2 --stand-trial --interp-sec 3 --squat-sec 4
    --stand-trajectory "$TAPE" --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0
    --hip-probe-index 0 --hip-probe-amplitude 0.05
    --hip-probe-delay 6 --hip-probe-ramp 0.5 --hip-probe-hold 1)

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
    log "FATAL: debug recording requires >=1024 MB free (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight ───────────────────────────────────────────────────────────
for f in "$BIN" "$MAP" "$TAPE"; do
    [[ -f $f ]] || { log "FATAL: missing $f (build/sync first)"; exit 4; }
done
[[ -x $BIN ]] || { log "FATAL: publisher binary not executable: $BIN"; exit 4; }
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/r4000/r4000_controller.cpp \
  deploy/robots/as2w/r4000/r4000_observations.hpp \
  deploy/robots/as2w/r4000/CMakeLists.txt \
  tools/run_r4000_hip_probe_trial.sh \
  "$MAP" "$TAPE" models/r4000/policy.onnx "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_ALL=$($BIN models/r4000/deploy.yaml "$MAP" "${PROBE_ARGS[@]}" --offline-audit 2>&1)
AUDIT=$(echo "$AUDIT_ALL" | tail -1)
log "step1 audit: $AUDIT"
[[ "$AUDIT" == *"AUDIT PASS"* ]] || { log "FATAL: offline audit FAILED"; exit 5; }
echo "$AUDIT_ALL" | grep -q 'HIP FRAME: map hip sign=1' || {
    log "FATAL: binary/map hip frame mismatch (no 'HIP FRAME: map hip sign=1')"; exit 5;
}
echo "$AUDIT_ALL" | grep -q 'HIP PROBE AUDIT PASS' || {
    log "FATAL: hip-probe profile audit missing"; exit 5;
}
echo "$AUDIT_ALL" | grep -aE 'HIP FRAME|HIP PROBE|FACTORY-STAND AUDIT' | tee -a "$LOG"

# ── 2. DDS probe ───────────────────────────────────────────────────────────
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step2 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
MACHINE=$(echo "$PROBE" | grep -oP 'mode_machine=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { log "FATAL: LowState not flowing ($PACKETS pkts/s)"; exit 5; }
[[ "$MACHINE" == 2 ]] || { log "FATAL: mode_machine=$MACHINE (expected 2)"; exit 5; }

# ── 3. control rights ──────────────────────────────────────────────────────
check_mode() { $SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode'; }
get_fsm() { $SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name'; }

MM=$(check_mode)
log "step3 motion-mode: $MM"
RC_PARSE=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC_PARSE" == 0 ]] || { log "FATAL: CheckMode rc=$RC_PARSE"; exit 5; }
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
            for i in $(seq 1 30); do
                sleep 2
                FSM=$(get_fsm)
                echo "$FSM" | grep -q 'ai_damping' && break
            done
            echo "$FSM" | grep -q 'ai_damping' || { log "FATAL: dog not prone; no ReleaseMode"; exit 5; }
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

# ── 4. LowState quality ────────────────────────────────────────────────────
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
[[ "$N" -ge 1500 ]] || { log "FATAL: LowState degraded ($N/2s)"; exit 5; }
[[ "$MODES16" == "0" ]] || { log "FATAL: 16-axis mode={$MODES16} — another LowCmd writer is active!"; exit 5; }
PRONE_Q=$(echo "$CAP" | python3 -c '
import sys
f=sys.stdin.read().strip().split(",")
try:
 q=[float(f[14+i*6]) for i in (2,5,8,11)]
 print("yes" if all(-3.0 < x < -2.4 for x in q) else "no:"+",".join(f"{x:.3f}" for x in q))
except (ValueError,IndexError):
 print("invalid")' 2>/dev/null || echo invalid)
log "step4 prone calf gate=$PRONE_Q"
[[ $PRONE_Q == yes ]] || { log "FATAL: hip-probe session requires the measured prone baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + A rise + FL_hip +0.05 probe"
    exit 0
fi

# ── 5. monitoring ──────────────────────────────────────────────────────────
log "step5 starting ${MONITOR_SECONDS}s monitoring (low-capture 2ms + low-protection)"
nice -n 10 $SDK low-capture $NIC rt/lowstate $MONITOR_SECONDS 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC $MONITOR_SECONDS >"$SESS/low_protection.log" 2>&1 &
MON2=$!
rm -f debug_policy.csv debug_lowcmd.csv

# ── 6. launch ──────────────────────────────────────────────────────────────
log "step6 launching: $LAUNCH"
log "    >>> Passive ready ~3-5s. A = factory rise (200/4 tape) -> 5s blend to 55/2."
log "    >>> 6s after FixedStand: FL_hip model +0.05 rad, 0.5s ramp / 1s hold / 0.5s back."
log "    >>> WATCH the FL leg/wheel: which side of the ROBOT does it move toward?"
log "    >>> Y = squat, 20s stand timeout squats, B inert, X = emergency."
$LAUNCH 2>&1 | tee "$SESS/publisher.log"
RC=${PIPESTATUS[0]}
log "publisher exited rc=$RC"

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
grep -q 'HIP PROBE phase=hold' "$SESS/publisher.log" || {
    log 'FATAL: HIP PROBE never reached the hold phase'; RC=1;
}

sleep 5
for monitor_pid in "$MON1" "$MON2"; do
    kill -TERM "$monitor_pid" 2>/dev/null || true
done
wait $MON1 2>/dev/null
wait $MON2 2>/dev/null
log "monitoring done; artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "session complete (mode=$MODE rc=$RC). Copy $SESS back and append INDEX."
exit "$RC"
