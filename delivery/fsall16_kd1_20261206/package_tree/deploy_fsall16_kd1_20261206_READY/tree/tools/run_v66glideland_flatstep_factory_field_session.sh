#!/usr/bin/env bash
# V66GLIDELAND_FLATSTEP bounded field session (FOUR strategies in ONE binary,
# 2026-11-27). Same non-skippable sequence as every validated session:
#   1. preflight: publisher binary exists + offline-audit PASS + SHA record
#   2. DDS probe: LowState alive, mode_machine=2
#   3. control rights: factory (name=ai) -> prone -> ReleaseMode; or already
#      released -> continue
#   4. LowState 2s quality check (~1 kHz, 16-axis mode=0) + prone calf gate
#   5. local monitoring (low-capture 2ms + low-protection, niced)
#   6. launch the gated FOUR-STAGE publisher
#
# THE CHAIN (operator table 2026-11-27):
#   prone -> four-foot stand            = A
#   four-foot stand -> STEPPING         = start      (FLATSTEP v9)
#   four-foot stand -> RISE             = B          (AS2W V7.5, <= 10 s)
#   rise -> GLIDE                       = AUTOMATIC 2 s after the reared stance
#                                         settles; B switches immediately
#   glide -> FOUR-FOOT STAND            = Y          (land-19a.10 <= 10 s ->
#                                         LandHold; Y AGAIN = FixSquat/prone)
#   stepping -> FOUR-FOOT STAND         = start      (ReturnStand 2.5 s blend)
#   stepping -> RISE (then auto glide)  = B          [zero-speed gate]
#   stepping -> PRONE                   = Y
#   any state                           = X -> EmergencyDamping
#   ZERO-SPEED GATES: start exit 0.50, B->rise 0.70, glide Y 2.00 rad/s (+ hold Y 1 s bypass) for 0.30 s
#   (release the stick first); the glide's Y needs the same. THESE THRESHOLDS
#   ARE PLACEHOLDERS (plan 2026-11-27 §4 D5, "measure the real glide exit wheel
#   speed first"). They can only REFUSE an exit. If the field run shows the gate
#   never passing, relaunch with --glide-exit-wheel-dq X / --flatstep-exit-wheel-dq X /
#   --flatstep-rise-exit-wheel-dq X
#   (hard ceiling 2.0 rad/s, dwell fixed). Record the values in the session log.
#
# CONTRACT DEVIATION (must be read to the field crew): the delivered landing
# latch is "four wheels carry load" (per-wheel Fz), and the AS2-W has no wheel
# load cells. This build latches on the IMU attitude proxy gravity_z <= -0.96
# for 3 consecutive 50 Hz frames and keeps the delivered front-wheel raw clip
# (+-0.4 => +-2 rad/s) until then.
#
# SAFETY PROFILE (unchanged from 2026-11-25, operator requirement): the
# protection table is the B14000 one for ALL states including FlatstepWalk
# (AS2W_POLICY_FLATSTEP is deliberately NOT compiled in). Warn levels sit above
# the delivered transients and are LOG-ONLY; hard levels only catch a runaway.
#
# PLATFORM NOTE (FLATSTEP blockers, NOT resolved by shipping it in this binary):
#   #1 the stepping policy has never been on the robot (first bounded test is a
#      separate review);
#   #2 its zero-command output is not quiet (22-33 action reversals/s, mean
#      |da| ~0.20) -- the field guard logs the resulting target steps and the
#      operator's X is the stop.
#
# Usage: run_v66glideland_flatstep_factory_field_session.sh v66glideland-flatstep-factory [monitor_seconds 300..1800, default 900] [--rise-exit descend|x|squat] [--glide-exit-wheel-dq X] [--flatstep-exit-wheel-dq X] [--flatstep-rise-exit-wheel-dq X]
#        run_v66glideland_flatstep_factory_field_session.sh v66glideland-flatstep-factory-dry-run [monitor_seconds]
# Motion requires per-session field consent per AGENTS.md; Ctrl+C is not a
# motion e-stop (X / physical e-stop is).
set -u

MODE=v66glideland-flatstep-factory
MONITOR_SECONDS=900
DRY_RUN=0
# The outdoor standard entry (run_outdoor_session.ps1) builds the mode from the
# deploy name = tools/run_<name>_field_session.sh minus the prefix/suffix, i.e.
# "v66glideland_flatstep_factory" (underscore), and appends "-dry-run" for the
# read-only pass. Normalise '_' -> '-' so both spellings select this session.
NORM=${1:-}
NORM=${NORM//_/-}
case "$NORM" in
    v66glideland-flatstep-factory) MODE=v66glideland-flatstep-factory ;;
    v66glideland-flatstep-factory-dry-run) MODE=v66glideland-flatstep-factory; DRY_RUN=1 ;;
    dry-run) MODE=v66glideland-flatstep-factory; DRY_RUN=1 ;;
    *) echo "usage: $0 [v66glideland-flatstep-factory|v66glideland-flatstep-factory-dry-run|v66glideland_flatstep_factory|v66glideland_flatstep_factory-dry-run|dry-run] [monitor_seconds 300..1800, default 900] [--rise-exit descend|x|squat] [--glide-exit-wheel-dq X] [--flatstep-exit-wheel-dq X] [--flatstep-rise-exit-wheel-dq X]" >&2; exit 2 ;;
esac
[[ $# -ge 2 && $2 =~ ^[0-9]+$ ]] && { MONITOR_SECONDS=$2; shift; }
shift $(( $# > 0 ? 1 : 0 ))
RISE_EXIT=descend
EXIT_GATE_ARGS=()
# STEPPING ENVELOPE (2026-11-27 field revision): NO CLI NARROWING BY DEFAULT
# (operator: "不要加限制"). The 0.10/0/0 first-flight default locked lateral and
# yaw off, so the robot could only creep forward/back. The stepping state now
# runs on the yaml envelope 0.8 / 0.45 / 0.8 (LX -> vy, RX -> wz live).
# --flatstep-vx/--flatstep-vy/--flatstep-wz still narrow explicitly if needed.
STEP_VX=""
STEP_VY=""
STEP_WZ=""
FLATSTEP_CAP=""
while [[ $# -gt 0 ]]; do
    case "$1" in
        --debug) shift ;;  # accepted for launcher compatibility; always on
        --rise-exit) [[ $# -ge 2 ]] && RISE_EXIT=$2; shift 2 ;;
        --flatstep-vx)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vx needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VX=0.8; else STEP_VX=$2; fi; shift 2 ;;
        --flatstep-vy)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-vy needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_VY=0.45; else STEP_VY=$2; fi; shift 2 ;;
        --flatstep-wz)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-wz needs a value' >&2; exit 2; }
            if [[ $2 == full ]]; then STEP_WZ=0.8; else STEP_WZ=$2; fi; shift 2 ;;
        --flatstep-cap-seconds)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-cap-seconds needs a value' >&2; exit 2; }
            FLATSTEP_CAP=$2; shift 2 ;;
        --glide-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo 'FATAL: --glide-exit-wheel-dq needs a value' >&2; exit 2; }
            EXIT_GATE_ARGS+=(--glide-exit-wheel-dq "$2"); shift 2 ;;
        --flatstep-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-exit-wheel-dq needs a value' >&2; exit 2; }
            EXIT_GATE_ARGS+=(--flatstep-exit-wheel-dq "$2"); shift 2 ;;
        --flatstep-rise-exit-wheel-dq)
            [[ $# -ge 2 ]] || { echo 'FATAL: --flatstep-rise-exit-wheel-dq needs a value' >&2; exit 2; }
            EXIT_GATE_ARGS+=(--flatstep-rise-exit-wheel-dq "$2"); shift 2 ;;
        *) echo "FATAL: unexpected session option: $1" >&2; exit 2 ;;
    esac
done
STEP_GATE_ARGS=()
[[ -n "$STEP_VX" ]] && STEP_GATE_ARGS+=(--flatstep-vx "$STEP_VX")
[[ -n "$STEP_VY" ]] && STEP_GATE_ARGS+=(--flatstep-vy "$STEP_VY")
[[ -n "$STEP_WZ" ]] && STEP_GATE_ARGS+=(--flatstep-wz "$STEP_WZ")
[[ -n "$FLATSTEP_CAP" ]] && STEP_GATE_ARGS+=(--flatstep-cap-seconds "$FLATSTEP_CAP")
case "$RISE_EXIT" in
    descend|x|squat) ;;
    *) echo "FATAL: --rise-exit must be descend, x or squat" >&2; exit 2 ;;
esac
# FOUR-stage chain: the motion window floor is 300 s (the operator's rule is
# "two-stage 150 / three-stage 300 / four-stage >= 300"); the monitor tool caps
# the window at 300 s, so motion accepts exactly 300.
if [[ $DRY_RUN == 0 ]]; then
    # 2026-11-27 (operator): the four-in-one cycle test needs a longer window --
    # the session backstop is 900 s (= 15 min, kChainAbsoluteCapSeconds) and it
    # restarts on every B from the four-foot stand, so the monitoring should
    # cover a full 15-minute session (300 s = the old short-test default).
    if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS < 300 || MONITOR_SECONDS > 1800 )); then
        echo 'FATAL: monitor seconds must be 300..1800 for the four-stage motion session (default 900)' >&2
        exit 2
    fi
else
    if ! [[ $MONITOR_SECONDS =~ ^[0-9]+$ ]] || (( MONITOR_SECONDS < 10 || MONITOR_SECONDS > 300 )); then
        echo 'FATAL: dry-run monitor seconds must be 10..300' >&2
        exit 2
    fi
fi

cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
STAMP=$(date +%Y%m%d-%H%M%S)
SESSION_LABEL=$MODE
[[ $DRY_RUN == 1 ]] && SESSION_LABEL=${MODE}-dry-run
SESS=/root/field_sessions/${STAMP}_${SESSION_LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[field-session] $*" | tee -a "$LOG"; }

BUILD=build-v66glideland-flatstep-factory
LAUNCH="bash tools/run_v66glideland_flatstep_factory_trial.sh"
TRIAL_SCRIPT=tools/run_v66glideland_flatstep_factory_trial.sh
BIN_NAME=as2w_v66glideland_flatstep_factory_publish
GAIN_TRANSITION_ARGS="--stand-gain-transition-seconds 0 --stand-gain-transition-delay 0"
AUDIT_EXTRA_GATE="FOUR-STAGE AUDIT PASS"
BIN=$BUILD/deploy/robots/as2w/v66glideland_flatstep/$BIN_NAME
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

log "mode=$MODE monitor=${MONITOR_SECONDS}s dry_run=$DRY_RUN rise_exit=$RISE_EXIT exit_gate_args=${EXIT_GATE_ARGS[*]:-<defaults 0.15/0.15>} step_envelope=${STEP_GATE_ARGS[*]:-yaml-default-0.8/0.45/0.8} dir=$SESS"
AVAILABLE_MB=$(df -Pm /root/as2w_deploy | awk 'END{print $4}')
# ~650 MB for a 900 s session (500 Hz low-capture + debug CSVs); 1024 MB for
# the old 300 s window.
NEED_MB=1024
(( MONITOR_SECONDS > 300 )) && NEED_MB=2048
[[ $AVAILABLE_MB =~ ^[0-9]+$ && $AVAILABLE_MB -ge $NEED_MB ]] || {
    log "FATAL: debug recording requires >=$NEED_MB MB free before control release (available=${AVAILABLE_MB:-?} MB)"; exit 5;
}

# ── 1. preflight: binary + audit + SHA (never skipped) ─────────────────────
if [[ ! -x $BIN ]]; then
    log "FATAL: publisher binary missing: $BIN (build it first: AS2W_V66GLIDELAND_FLATSTEP_BUILD=ON bash tools/build_on_cpro.sh)"
    exit 4
fi
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/b14000/b14000_controller.cpp \
  deploy/robots/as2w/b14000/b14000_controller.hpp \
  deploy/robots/as2w/glide/glide_controller.cpp \
  deploy/robots/as2w/glide/glide_controller.hpp \
  deploy/robots/as2w/land/land_controller.cpp \
  deploy/robots/as2w/land/land_controller.hpp \
  deploy/robots/as2w/flatstep/flatstep_controller.cpp \
  deploy/robots/as2w/flatstep/flatstep_controller.hpp \
  "$TRIAL_SCRIPT" \
  models/b14000/deploy.yaml \
  models/b14000/policy.onnx \
  models/glide/deploy.yaml \
  models/glide/glide_26000.onnx \
  models/land/deploy.yaml \
  models/land/actor.onnx \
  models/flatstep/deploy.yaml \
  models/flatstep/policy.onnx \
  models/factorystand/stand_trajectory_official.csv \
  config/r152_measured.map "$BIN" 2>/dev/null | tee -a "$LOG"
if [[ ! -x build-sdk2/as2w_sdk2 ]]; then
    log "FATAL: build-sdk2/as2w_sdk2 missing (run sdk-build first)"
    exit 4
fi
AUDIT_FULL=$($BIN models/b14000/deploy.yaml config/r152_measured.map --zero-b-trial --stand t2 \
    --stand-trajectory models/factorystand/stand_trajectory_official.csv \
    $GAIN_TRANSITION_ARGS --offline-audit 2>&1)
HIPLINE=$(echo "$AUDIT_FULL" | grep -a 'HIP FRAME' | tail -1)
TAPELINE=$(echo "$AUDIT_FULL" | grep -a 'STAND TRAJECTORY loaded' | tail -1)
GLIDELINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE: glide model loaded' | tail -1)
LANDLINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE: land model loaded' | tail -1)
FLATLINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE: flatstep model loaded' | tail -1)
CHAINLINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE CHAIN:' | tail -1)
DEVIATION=$(echo "$AUDIT_FULL" | grep -a 'CONTRACT DEVIATION' | tail -1)
AUDIT=$(echo "$AUDIT_FULL" | tail -1)
log "step1 hip frame: ${HIPLINE:-<missing>}"
log "step1 tape: ${TAPELINE:-<missing>}"
log "step1 models: ${GLIDELINE:-<missing>}"
log "step1 models: ${LANDLINE:-<missing>}"
log "step1 models: ${FLATLINE:-<missing>}"
log "step1 chain: ${CHAINLINE:-<missing>}"
log "step1 deviation: ${DEVIATION:-<missing>}"
log "step1 audit: $AUDIT"
[[ "$HIPLINE" == *"map hip sign=1"* ]] || { log "FATAL: map hip sign is not +1; the factory tape/pose conversion assumes +1"; exit 5; }
[[ "$AUDIT_FULL" == *"FACTORY-STAND AUDIT PASS"* ]] || { log "FATAL: factory-stand audit line missing"; exit 5; }
[[ "$AUDIT_FULL" == *"FACTORY-STAND DIRECT AUDIT PASS"* ]] || { log "FATAL: factorystand direct-takeover audit line missing"; exit 5; }
[[ -n "$GLIDELINE" ]] || { log "FATAL: glide model did not load (two-stage chain broken)"; exit 5; }
[[ -n "$LANDLINE" ]] || { log "FATAL: land model did not load (three-stage chain broken)"; exit 5; }
[[ -n "$FLATLINE" ]] || { log "FATAL: flatstep model did not load (four-stage chain broken / wrong binary?)"; exit 5; }
[[ -n "$DEVIATION" ]] || { log "FATAL: the landing contract-deviation line is missing (wrong binary?)"; exit 5; }
[[ "$AUDIT_FULL" == *"$AUDIT_EXTRA_GATE"* ]] || { log "FATAL: $MODE audit line missing ($AUDIT_EXTRA_GATE)"; exit 5; }
log "step1 variant: $AUDIT_EXTRA_GATE"
# Print the WHOLE four-stage audit line: it carries the stepping cap, the
# automatic-glide statement, both zero-speed gates and the statement that the
# rise/glide/land stages and the B14000 protection table are unchanged.
FOURSTAGELINE=$(echo "$AUDIT_FULL" | grep -a 'FOUR-STAGE AUDIT PASS:' | tail -1)
log "step1 four-stage: ${FOURSTAGELINE:-<missing>}"
[[ -n "$FOURSTAGELINE" ]] || { log "FATAL: four-stage audit line missing"; exit 5; }
[[ "$FOURSTAGELINE" == *"FLATSTEP v9 stepping"* ]] || { log "FATAL: the audit line does not name the FLATSTEP v9 stage"; exit 5; }
[[ "$FOURSTAGELINE" == *"AUTO glide 2 s"* ]] || { log "FATAL: the audit line does not carry the automatic 2 s glide switch"; exit 5; }
[[ "$FOURSTAGELINE" == *"zero-speed gate"* ]] || { log "FATAL: the audit line does not carry the zero-speed gates"; exit 5; }
[[ "$FOURSTAGELINE" == *"B->rise"* ]] || { log "FATAL: the audit line does not carry the B->rise gate"; exit 5; }
[[ "$FOURSTAGELINE" == *"0.7"* ]] || { log "FATAL: the B->rise zero-speed gate is not 0.70 rad/s in this binary"; exit 5; }
[[ "$FOURSTAGELINE" == *"2026-11-25 B14000 one"* ]] || { log "FATAL: the protection table is not the 2026-11-25 B14000 one"; exit 5; }
WINDOWLINE=$(echo "$AUDIT_FULL" | grep -a 'THREE-STAGE AUDIT PASS:' | tail -1)
log "step1 chain window: ${WINDOWLINE:-<missing>}"
[[ -n "$WINDOWLINE" ]] || { log "FATAL: three-stage audit line missing"; exit 5; }
[[ "$WINDOWLINE" == *"V7.5 rise 40/1"* ]] || { log "FATAL: the audit line does not name the AS2W V7.5 rise stage 40/1"; exit 5; }
[[ "$WINDOWLINE" == *"0.3..0.5"* ]] || { log "FATAL: glide speed window is not 0.30..0.50 m/s in this binary"; exit 5; }
[[ "$WINDOWLINE" == *"NO time cap"* ]] || { log "FATAL: this binary still time-caps the glide"; exit 5; }
[[ "$WINDOWLINE" == *"Y = land-19a.10"* ]] || { log "FATAL: the audit line does not name the land-19a.10 Y stage"; exit 5; }
[[ "$WINDOWLINE" == *"LandHold"* ]] || { log "FATAL: the audit line does not name the LandHold state"; exit 5; }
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
[[ $PRONE_Q == yes ]] || { log "FATAL: the four-stage trial requires the measured prone four-calf baseline"; exit 5; }

if [[ $DRY_RUN == 1 ]]; then
    log "dry-run: steps 1-4 PASS; would now start monitoring + the four-stage launcher (rise-exit=$RISE_EXIT)"
    exit 0
fi

# ── 5. local monitoring (background, CPRO-local files) ─────────────────────
# 2026-11-27 FIELD FIX: the SDK2 monitor tools REJECT any window >300 s
# ("Seconds must be 1..300"), so the 900 s session produced two 23-byte error
# logs and NO 500 Hz / protection data at all. Run them in <=300 s chunks that
# append to the same files, covering the whole session.
CHUNK_MAX=300
monitor_chunks() {
    local remaining=$MONITOR_SECONDS this p1 p2
    while (( remaining > 0 )); do
        this=$(( remaining < CHUNK_MAX ? remaining : CHUNK_MAX ))
        nice -n 10 $SDK low-capture "$NIC" rt/lowstate "$this" 2 >>"$SESS/low_capture_fast.log" 2>&1 &
        p1=$!
        nice -n 10 $SDK low-protection "$NIC" "$this" >>"$SESS/low_protection.log" 2>&1 &
        p2=$!
        wait "$p1" 2>/dev/null || true
        wait "$p2" 2>/dev/null || true
        remaining=$(( remaining - this ))
    done
}
: >"$SESS/low_capture_fast.log"
: >"$SESS/low_protection.log"
log "step5 starting ${MONITOR_SECONDS}s monitoring in <=${CHUNK_MAX}s chunks (low-capture 2ms + low-protection, appended)"
monitor_chunks &
MON=$!
rm -f debug_policy.csv debug_lowcmd.csv policy_diag.log

# ── 6. launch publisher (its own verified wake sequence) ──────────────────
log "step6 launching: $LAUNCH --rise-exit $RISE_EXIT ${EXIT_GATE_ARGS[*]:-}"
log "    >>> Passive ready expected in ~3-5s; then hand the remote to the operator."
log "    >>> A     = factorystand: measured ai_stand_up tape, legs 200/4 held (NO 55/2 blend), wheels 0/0.5."
log "    >>> start = FLATSTEP v9 stepping (legs 55/2, wheels 0/2): LY = vx, LX = vy, RX = wz"
log "    >>>         ENVELOPE: yaml default 0.8 m/s / 0.45 / 0.8 rad/s (no CLI narrowing; lateral + yaw live)"
log "    >>>         optional narrow: --flatstep-vx X --flatstep-vy Y --flatstep-wz Z (e.g. 0.10 0 0)"
log "    >>>         inside the deploy.yaml envelope; sticks centred = stand still."
log "    >>>         start AGAIN = back to the four-foot stand (2.5 s blend), only at zero speed."
log "    >>>         CAP: 180 s per entry (auto ReturnStand); --flatstep-cap-seconds 30..600 overrides"
log "    >>>         Y during stepping = prone. 60 s cap -> four-foot stand."
log "    >>> B     = AS2W V7.5 rear-wheel rise, DIRECT takeover (legs 40/1), zero command, cap 10 s."
log "    >>>         From the stepping state B needs zero speed (|wheel dq| <= 0.70 rad/s x 0.30 s)"
log "    >>>         + the factory stand pose. No long-press / stand-enable gate: one B press is enough."
log "    >>>         NO second B needed: the glide starts AUTOMATICALLY 2 s after the reared"
log "    >>>         stance settles ('reared stance not settled yet' until then). B switches at once."
log "    >>> glide = glide-26000, DIRECT takeover (legs 25/0.8, wheels 0/0.5), NO time cap."
log "    >>>         LY = vx (|vx| window 0.30..0.50 m/s, reverse allowed), RX = yaw (|wz| <= 0.5 rad/s)."
log "    >>> Y     = land-19a.10 (two wheels -> four), only at ZERO SPEED (|wheel dq| <= the gate value"
log "    >>>         for 0.30 s) and in the reared band ('Y deferred' otherwise) -> LandHold."
log "    >>>         In the hold: Y AGAIN = FixSquat (prone); A/B ignored; X = emergency."
log "    >>> OUTDOOR RUN hard requirements: dry, high-friction, level ground only;"
log "    >>>     >=2.0 m clear floor ahead (the glide has no time cap and the landing rolls"
log "    >>>     forward while it settles), >=1.0 m around for the stepping state,"
log "    >>>     >=0.4 m behind for the descend path."
if [[ $RISE_EXIT == descend ]]; then
    log "    >>> fallback cycle end = DEPLOYMENT DESCEND (front legs first, wheels -2.5 rad/s, rear legs to stand) -> four-foot stand -> Y/timeout squat."
elif [[ $RISE_EXIT == x ]]; then
    log "    >>> fallback cycle end = EmergencyDamping (passive). Harnessed/slung test only."
else
    log "    >>> fallback cycle end = direct FixSquat (belly landing). Fallback only."
fi
log "    >>> X = emergency passive in any state; Ctrl+C is not a motion e-stop."
$LAUNCH --rise-exit "$RISE_EXIT" "${EXIT_GATE_ARGS[@]+"${EXIT_GATE_ARGS[@]}"}" ${STEP_GATE_ARGS[@]+"${STEP_GATE_ARGS[@]}"} 2>&1 | tee "$SESS/publisher.log"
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
kill -TERM "$MON" 2>/dev/null || true
pkill -TERM -f 'as2w_sdk2 low-capture' 2>/dev/null || true
pkill -TERM -f 'as2w_sdk2 low-protection' 2>/dev/null || true
wait "$MON" 2>/dev/null || true
log "monitoring done; artifacts:"
ls -la "$SESS" | tee -a "$LOG"
log "post-session analysis: convert $SESS/low_capture_fast.log with tools/low_sample_to_csv.py and"
log "  re-derive the field guard profile from low_capture_fast.log + debug_lowcmd.csv + debug_policy.csv."
log "  Zero-speed gates: measure max|wheel dq| in the 1 s before each accepted stepping exit / Y"
log "  and replace the 0.15 rad/s placeholders if the margin is unrealistic."
log "session complete (mode=$MODE rise_exit=$RISE_EXIT rc=$RC). Copy $SESS back to the workstation logs dir and append INDEX."
exit "$RC"
