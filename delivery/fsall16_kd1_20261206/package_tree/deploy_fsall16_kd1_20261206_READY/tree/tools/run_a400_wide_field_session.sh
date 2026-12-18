#!/usr/bin/env bash
# A400 wide-envelope joystick + 40 ms leg lowpass: bounded session.
# vx +-0.60, vy +-0.45, yaw +-0.30 (LX/RX mapped), 60 s cap, same A-rise/B chain.
#
# Usage: run_a400_wide_field_session.sh a400-wide|a400_wide [monitor_seconds] [--debug] [--rise-exit descend|x|squat]
#        run_a400_wide_field_session.sh a400-wide-dry-run|a400_wide-dry-run|dry-run [monitor_seconds]
# 06 contract (策略交付到实机全流程/06 §3): the underscore deploy name (a400_wide,
# derived from this filename) is accepted as an alias of the a400-wide mode so the
# laptop launcher (-DeployName a400_wide) and the indoor entry (-Mode a400-wide)
# share one entry; --rise-exit is accepted for launcher compatibility and logged
# as unused here (this deploy has fixed exits: A in policy = brake/return, Y = squat,
# X / physical e-stop = Passive).
set -u

MODE=a400-wide
MONITOR_SECONDS=150
DRY_RUN=0
RISE_EXIT=''
case "${1:-}" in
    a400-wide|a400_wide) MODE=a400-wide ;;
    a400-wide-dry-run|a400_wide-dry-run) DRY_RUN=1 ;;
    dry-run) DRY_RUN=1 ;;
    *) echo "usage: $0 [a400-wide|a400-wide-dry-run|dry-run] [monitor_seconds] [--debug] [--rise-exit descend|x|squat]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;
        --rise-exit)
            [[ $# -ge 2 && $2 =~ ^(descend|x|squat)$ ]] || { echo "FATAL: --rise-exit expects descend|x|squat" >&2; exit 2; }
            RISE_EXIT=$2; shift 2 ;;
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
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=a400-wide-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-unitree58v4-wide
LAUNCH="bash tools/run_unitree58v4_wide_trial.sh"
BIN=$BUILD/deploy/robots/as2w/unitree58v4/as2w_unitree58v4_wide_publish
YAML=models/unitree58-v4x/deploy-wide.yaml
MAP=config/unitree58_measured.map
TAPE=models/factorystand/stand_trajectory_official.csv
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN rise_exit=${RISE_EXIT:-unused} dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge 1024 ]] || {
    log "FATAL: debug recording requires >=1024 MB free (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight ───────────────────────────────────────────────────────────
for f in "$BIN" "$YAML" "$MAP" "$TAPE"; do
    [[ -f $f ]] || { log "FATAL: missing $f (build/sync first)"; exit 4; }
done
[[ -x $BIN ]] || { log "FATAL: publisher binary not executable: $BIN"; exit 4; }
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/unitree58v4/unitree58v4_controller.cpp \
  deploy/robots/as2w/unitree58v4/CMakeLists.txt \
  tools/run_unitree58v4_wide_trial.sh \
  "$YAML" "$MAP" "$TAPE" "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_ALL=$($BIN "$YAML" "$MAP" --stand t2 --zero-b-trial \
    --stand-trajectory "$TAPE" \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --vx-limit 0.60 --vy-limit 0.45 --wz-limit 0.30 \
    --policy-lowpass-ms 40 --offline-audit 2>&1)
AUDIT=$(echo "$AUDIT_ALL" | tail -1)
log "step1 audit: $AUDIT"
[[ "$AUDIT" == *"AUDIT PASS"* ]] || { log "FATAL: offline audit FAILED"; exit 5; }
echo "$AUDIT_ALL" | grep -q 'HIP FRAME: map hip sign=1' || {
    log "FATAL: binary/map hip frame mismatch"; exit 5;
}
echo "$AUDIT_ALL" | grep -q 'UNITREE58V4_MODEL' || {
    log "FATAL: ONNX tensor contract line missing"; exit 5;
}
echo "$AUDIT_ALL" | grep -aE 'UNITREE58V4_MODEL|HIP FRAME|FACTORY-STAND AUDIT' | tee -a "$LOG"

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
[[ $PRONE_Q == yes ]] || { log "FATAL: A400 session requires the measured prone baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start A rise + B wide joystick (vx<=0.60 vy<=0.45 wz<=0.30) + 40ms LP"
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
log "step6 launching: $LAUNCH (WIDE: vx<=0.60 vy<=0.45 wz<=0.30, 40 ms leg lowpass)"
log "    >>> A = factory rise -> 5s blend to 55/2; B = 2s handoff then sticks, <=60s."
log "    >>> rise-exit=${RISE_EXIT:-unused} (not used by this deploy: A in policy = brake/return, Y = squat, X/e-stop = Passive)."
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
log "session complete (mode=$MODE rc=$RC). Copy $SESS back and append INDEX."
exit "$RC"
