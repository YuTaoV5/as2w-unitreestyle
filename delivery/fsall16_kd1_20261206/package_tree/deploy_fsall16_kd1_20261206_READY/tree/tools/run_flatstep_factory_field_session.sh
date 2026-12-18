#!/usr/bin/env bash
# FLATSTEP v9 bounded field session: verify -> control-rights -> safe remote
# state. Same non-skippable sequence as the validated RISE63/R1199/R2000A
# sessions:
#   1. preflight: publisher binary exists + offline-audit PASS + SHA record
#   2. DDS probe: LowState alive, mode_machine=2
#   3. control rights: factory (name=ai) -> prone -> ReleaseMode; or already
#      released -> continue
#   4. LowState 2s quality check (~1 kHz, 16-axis mode=0) + prone calf gate
#   5. local monitoring (low-capture 2ms + low-protection, niced)
#   6. launch the gated FLATSTEP publisher (0.5 s handoff, 10 s rise cap inside
#      the binary, --rise-exit choose how the cycle ends)
#
# The policy is a rise-onto-the-rear-wheels skill with a fixed zero command;
# the V6.6 front-wheel actions are masked to 0 inside the controller wrapper.
# There is NO driving tier: any --vx/--vy/--wz limit is rejected by the binary.
#
# FIRST-FIELD-VERIFICATION SAFETY PROFILE (operator decision 2026-11-25):
# the field guard envelope is RELAXED (warn levels sit above the delivered-
# tape transients and are log-only; hard levels only catch runaway). The
# session CSVs are the dataset for re-deriving the envelope afterwards:
#   low_capture_fast.log  LOW_SAMPLE 500 Hz incl. per-axis q/dq/ddq/tau_est
#                        (convert with tools/low_sample_to_csv.py)
#   debug_lowcmd.csv      every published LowCmd (targets at publish rate)
#   debug_policy.csv      obs53 / raw action / targets at 50 Hz
#   low_protection.log    protection stream
#
# Usage: run_flatstep_factory_field_session.sh flatstep-factory [monitor_seconds] [--rise-exit descend|x|squat]
#        run_flatstep_factory_field_session.sh flatstep-factory-dry-run [monitor_seconds]
# Motion requires per-session field consent per AGENTS.md; Ctrl+C is not a
# motion e-stop (X / physical e-stop is).
set -u

MODE=flatstep-factory
MONITOR_SECONDS=150
DRY_RUN=0
# The outdoor standard entry (run_outdoor_session.ps1) builds the mode from the
# deploy name = tools/run_<name>_field_session.sh minus the prefix/suffix, i.e.
# "flatstep_factory" (underscore), and appends "-dry-run" for the read-only pass.
# Normalise '_' -> '-' so both the underscore (outdoor) and hyphen (indoor
# -Mode flatstep-factory) spellings select this same validated session.
NORM=${1:-}
NORM=${NORM//_/-}
case "$NORM" in
    flatstep-factory) MODE=flatstep-factory ;;
    flatstep-factory-dry-run) MODE=flatstep-factory; DRY_RUN=1 ;;
    flatstep-factory) MODE=flatstep-factory ;;
    flatstep-factory-dry-run) MODE=flatstep-factory; DRY_RUN=1 ;;
    dry-run) MODE=flatstep-factory; DRY_RUN=1 ;;
    *) echo "usage: $0 [flatstep-factory|flatstep-factory-dry-run|flatstep-factory|flatstep-factory-dry-run|flatstep_factory|flatstep_factory-dry-run|flatstep_hold200|flatstep_hold200-dry-run|dry-run] [monitor_seconds] [--rise-exit descend|x|squat]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
RISE_EXIT=descend
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;  # accepted for launcher compatibility; always on
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        *) echo "FATAL: unexpected session option: $1" >&2; exit 2 ;;
    esac
done
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS < 90 || MONITOR_SECONDS > 300 )); then
    [[ $DRY_RUN == 1 && $MONITOR_SECONDS =~ ^[0-9]+$ && $MONITOR_SECONDS -ge 10 && $MONITOR_SECONDS -le 300 ]] || {
        echo 'FATAL: monitor seconds must be 90..300 for motion (10..300 for dry-run)' >&2
        exit 2
    }
fi

cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESSION_LABEL=$MODE
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=${MODE}-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-flatstep-factory
LAUNCH="bash tools/run_flatstep_factory_trial.sh"
TRIAL_SCRIPT=tools/run_flatstep_factory_trial.sh
BIN_NAME=as2w_flatstep_factory_publish
GAIN_TRANSITION_ARGS="--stand-gain-transition-seconds 0 --stand-gain-transition-delay 0"
AUDIT_EXTRA_GATE="AUDIT PASS"
if [[ $MODE == flatstep-factory ]]; then
    BUILD=build-flatstep-factory
    LAUNCH="bash tools/run_flatstep_hold200_trial.sh"
    TRIAL_SCRIPT=tools/run_flatstep_hold200_trial.sh
    BIN_NAME=as2w_flatstep_factory_publish
    GAIN_TRANSITION_ARGS="--stand-gain-transition-seconds 0 --stand-gain-transition-delay 0"
    AUDIT_EXTRA_GATE="AUDIT PASS"
fi
BIN=$BUILD/deploy/robots/as2w/flatstep/$BIN_NAME
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN rise_exit=$RISE_EXIT dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
    log "FATAL: debug recording requires >=1024 MB free before control release (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight: binary + audit + SHA (never skipped) ─────────────────────
if [[ ! -x $BIN ]]; then
    log "FATAL: publisher binary missing: $BIN (build it first)"
    exit 4
fi
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/flatstep/flatstep_controller.cpp \
  deploy/robots/as2w/flatstep/flatstep_controller.hpp \
  "$TRIAL_SCRIPT" \
  models/flatstep/deploy.yaml \
  models/flatstep/policy.onnx \
  models/factorystand/stand_trajectory_official.csv \
  config/r152_measured.map "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_FULL=$($BIN models/flatstep/deploy.yaml config/r152_measured.map --zero-b-trial --stand t2 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    $GAIN_TRANSITION_ARGS --offline-audit 2>&1)
HIPLINE=$(echo "$AUDIT_FULL" | grep -a 'HIP FRAME' | tail -1)
TAPELINE=$(echo "$AUDIT_FULL" | grep -a 'STAND TRAJECTORY loaded' | tail -1)
AUDIT=$(echo "$AUDIT_FULL" | tail -1)
log "step1 hip frame: ${HIPLINE:-<missing>}"
log "step1 tape: ${TAPELINE:-<missing>}"
log "step1 audit: $AUDIT"
[[ "$HIPLINE" == *"map hip sign=1"* ]] || { log "FATAL: map hip sign is not +1; the factory tape/pose conversion assumes +1"; exit 5; }
[[ "$AUDIT_FULL" == *"FACTORY-STAND AUDIT PASS"* ]] || { log "FATAL: factory-stand audit line missing"; exit 5; }
if [[ -n "$AUDIT_EXTRA_GATE" ]]; then
    [[ "$AUDIT_FULL" == *"$AUDIT_EXTRA_GATE"* ]] || { log "FATAL: $MODE audit line missing ($AUDIT_EXTRA_GATE)"; exit 5; }
    log "step1 variant: $AUDIT_EXTRA_GATE"
fi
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
[[ $PRONE_Q == yes ]] || { log "FATAL: flatstep trial requires measured prone four-calf baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + flatstep launcher (rise-exit=$RISE_EXIT)"
    exit 0
fi

# ── 5. local monitoring (background, CPRO-local files) ─────────────────────
log "step5 starting ${MONITOR_SECONDS}s monitoring (low-capture 2ms + low-protection)"
nice -n 10 $SDK low-capture $NIC rt/lowstate $MONITOR_SECONDS 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC $MONITOR_SECONDS >"$SESS/low_protection.log" 2>&1 &
MON2=$!
rm -f debug_policy.csv debug_lowcmd.csv policy_diag.log

# ── 6. launch publisher (its own verified wake sequence) ──────────────────
log "step6 launching: $LAUNCH --rise-exit $RISE_EXIT"
log "    >>> Passive ready expected in ~3-5s; then hand the remote to the operator."
log "    >>> A = factorystand contract: measured ai_stand_up tape, legs 200/4, wheels 0/0.5."
if [[ $MODE == flatstep-factory ]]; then
    log "    >>>     HOLD200: A holds 200/4, NO 5 s blend to 55/2."
    log "    >>> B once = DIRECT takeover in the same frame: policy q targets under legs 40/1,"
    log "    >>>     wheels 0/0.5, no handoff blend; V66 rise onto the two rear wheels (front-wheel targets masked to 0);"
else
    log "    >>>     A ends with the automatic 5 s gain blend to the 55/2 stand."
    log "    >>> B once = 0.5 s handoff then V66 rise onto the two rear wheels (front-wheel targets masked to 0);"
fi
log "    >>>     zero command; the binary caps the hold at 10 s; guard profile is RELAXED (warn=log-only, hard=runaway)."
log "    >>> OUTDOOR RUN hard requirements (S2 red flags): dry, high-friction, level ground only"
log "    >>>     (at friction 0.7 the rise pitches over ~1.5 s after B); the A-end entry window glides"
log "    >>>     0.32-0.39 m in simulation -> keep >=1.5 m clear floor around the robot;"
log "    >>>     the descend exit travels up to ~0.4 m."
if [[ $RISE_EXIT == descend ]]; then
    log "    >>> cycle end = DEPLOYMENT DESCEND (front legs first, wheels -2.5 rad/s, rear legs to stand) -> fixed stand -> Y/timeout squat."
    log "    >>> REQUIREMENT: >=1.5 m clear floor around the robot; the robot travels up to ~0.4 m during the descend."
elif [[ $RISE_EXIT == x ]]; then
    log "    >>> cycle end = EmergencyDamping (passive). Harnessed/slung test only: the sling must catch the body."
else
    log "    >>> cycle end = direct FixSquat (belly landing 2.1-2.7 kN body contact). Fallback only."
fi
log "    >>> X = emergency passive in any state; Ctrl+C is not a motion e-stop."
$LAUNCH --rise-exit "$RISE_EXIT" 2>&1 | tee "$SESS/publisher.log"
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
log "post-session envelope re-analysis (operator decision 2026-11-25): convert"
log "  $SESS/low_capture_fast.log with tools/low_sample_to_csv.py (LOW_SAMPLE 500 Hz incl. tau_est)"
log "  and re-derive the FLATSTEP field guard profile from low_capture_fast.log + debug_lowcmd.csv + debug_policy.csv."
log "session complete (mode=$MODE rise_exit=$RISE_EXIT rc=$RC). Copy $SESS back to the workstation logs dir and append INDEX."
exit "$RC"
