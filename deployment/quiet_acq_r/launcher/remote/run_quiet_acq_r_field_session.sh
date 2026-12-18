#!/usr/bin/env bash
# quiet_acq_r independent field session (2026-12-12).
#
# OWN tree / OWN build dir: /root/quiet_acq_r_20261214 + build-quiet_acq_r.
# It never touches /root/as2w_deploy, build-*, or any fsall16_kd1 artifact.
#
# Usage:
#   run_quiet_acq_r_field_session.sh quiet_acq_r [monitor_seconds] --confirm-motion
#   run_quiet_acq_r_field_session.sh quiet_acq_r-dry-run [monitor_seconds]
#
# --confirm-motion is passed by the Windows launcher ONLY after the operator
# types GO at the launcher prompt. It is consumed here to feed the publisher's
# own stdin GO gate; it is not a substitute for the physical e-stop.
#
# Motion requires per-session field consent (AGENTS.md 1.1).
# Ctrl+C is NOT a motion e-stop: the stock remote X / the physical e-stop are.
#
# Key chain (publisher FSM, factory-stand contract):
#   A = factorystand rise, measured ai_stand_up tape (200/4 held)
#   B = same-frame direct takeover -> PolicyWalk (legs 55/2, wheels 0/1)
#   LY = vx, LX = vy, RX = yaw, inside the deploy.yaml envelope 0.8/0.45/0.8
#   A in walk = brake -> FixedStand      Y = FixSquat      X = emergency passive
#   stand-hold 120 s auto-squat backstop; walk has NO 60 s / 180 s cap, only a 30 min backstop.
set -u

ROOT=/root/quiet_acq_r_20261214
BUILD=build-quiet_acq_r
BIN=$ROOT/$BUILD/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish
SDK=/root/as2w_deploy/build-sdk2/as2w_sdk2
export LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib:${LD_LIBRARY_PATH:-}
NIC=${AS2W_ROBOT_NIC:-}
if [ -z "$NIC" ]; then
    for i in eth0 eth1; do
        [ "$(cat /sys/class/net/$i/carrier 2>/dev/null)" = "1" ] && { NIC=$i; break; }
    done
fi
NIC=${NIC:-eth0}
YAML=$ROOT/models/quiet_acq_r/deploy.yaml
MAP=$ROOT/config/r152_measured.map
TRAJ=$ROOT/models/factorystand/stand_trajectory_official.csv

MODE=quiet_acq_r
MONITOR=900
DRY=0
CONFIRM=0
POS=0
for a in "$@"; do
    case "$a" in
        quiet_acq_r|quiet-acq-r) MODE=quiet_acq_r ;;
        quiet_acq_r-dry-run|quiet-acq-r-dry-run|dry-run) MODE=quiet_acq_r; DRY=1 ;;
        --debug) ;;
        --confirm-motion) CONFIRM=1 ;;
        [0-9]*) MONITOR=$a ;;
        *) echo "FATAL: unexpected argument: $a" >&2; exit 2 ;;
    esac
done
if (( DRY == 1 )); then
    for a in "$@"; do [[ "$a" =~ ^[0-9]+$ ]] && MONITOR=$a; done
    (( MONITOR < 10 || MONITOR > 300 )) && { echo "FATAL: dry-run monitor 10..300 s" >&2; exit 2; }
else
    (( MONITOR < 90 || MONITOR > 900 )) && { echo "FATAL: motion monitor 90..900 s" >&2; exit 2; }
fi

STAMP=$(date +%Y%m%d-%H%M%S)
LABEL=$MODE
(( DRY == 1 )) && LABEL=${MODE}-dry-run
SESS=/root/field_sessions/${STAMP}_${LABEL}
mkdir -p "$SESS"
LOG=$SESS/session.log
log() { echo "[quiet-session] $*" | tee -a "$LOG"; }
die() { log "FATAL: $*"; exit 5; }

cd "$ROOT" || { echo "FATAL: $ROOT missing" >&2; exit 4; }
log "mode=$MODE monitor=${MONITOR}s dry_run=$DRY nic=$NIC dir=$SESS"
if (( DRY == 0 && CONFIRM == 0 )); then
    echo "FATAL: motion session requires --confirm-motion (launcher passes it only after the operator types GO)" >&2
    exit 2
fi

# ---- 1. preflight: binary + offline audit + SHA (never skipped) -----------
[[ -x $BIN ]] || die "publisher binary missing: $BIN (build first)"
log "step1 binary: $BIN"
sha256sum deploy/robots/as2w/common/as2w_publish.cpp \
  deploy/robots/as2w/quiet_acq_r/quiet_acq_r_controller.cpp \
  deploy/robots/as2w/quiet_acq_r/quiet_acq_r_controller.hpp \
  "$YAML" "$MAP" "$TRAJ" "$BIN" 2>/dev/null | tee -a "$LOG"

AUDIT_FULL=$($BIN "$YAML" "$MAP" --stand t2 --zero-b-trial \
    --stand-trajectory "$TRAJ" \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --offline-audit 2>&1)
HIPLINE=$(echo "$AUDIT_FULL" | grep -a 'HIP FRAME' | tail -1)
log "step1 hip frame: ${HIPLINE:-<missing>}"
log "step1 audit tail: $(echo "$AUDIT_FULL" | tail -1)"
[[ "$HIPLINE" == *"map hip sign=1"* ]] || die "map hip sign is not +1"
echo "$AUDIT_FULL" | grep -qa 'FACTORY-STAND AUDIT PASS' || die "factory-stand audit line missing"
echo "$AUDIT_FULL" | grep -qa 'AS2W_QUIET_ACQ_R AUDIT PASS' || die "quiet_acq_r audit line missing"
echo "$AUDIT_FULL" | grep -qa 'AUDIT PASS' || die "offline audit FAILED"

# ---- 2. DDS probe: LowState alive (read-only) ----------------------------
[[ -x $SDK ]] || die "SDK diagnostic missing: $SDK"
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
log "step2 probe: ${PROBE:-<no packets>}"
PACKETS=$(echo "$PROBE" | sed -n 's/.*packets=\([0-9]*\).*/\1/p')
MACHINE=$(echo "$PROBE" | sed -n 's/.*mode_machine=\([0-9]*\).*/\1/p')
[[ -n "$PACKETS" && "$PACKETS" -ge 100 ]] || die "LowState not flowing (got ${PACKETS:-0} pkts/s). Robot/link down?"
[[ "$MACHINE" == 2 ]] || die "mode_machine=${MACHINE:-?} (expected 2)"

# ---- 3. control rights ---------------------------------------------------
MM=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
log "step3 motion-mode: ${MM:-<no answer>}"
RC_PARSE=$(echo "$MM" | sed -n 's/.*rc=\([0-9]*\).*/\1/p')
[[ "$RC_PARSE" == 0 ]] || die "CheckMode rc=${RC_PARSE:-?} (main controller unreachable?)"
NAME=$(echo "$MM" | sed -n 's/.*name= *\([^ ]*\).*/\1/p')

FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
log "step3 fsm: ${FSM:-<unreachable>}"

if [[ -n "$NAME" ]]; then
    if (( DRY == 1 )); then
        log "dry-run: factory mode ($NAME); WOULD stand-down-if-needed + ReleaseMode here"
    else
        if ! echo "$FSM" | grep -q 'ai_damping'; then
            log "step3 robot is not prone; move it to prone with the STOCK REMOTE now (no command sent by this script)."
            for i in $(seq 1 30); do
                sleep 2
                FSM=$($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')
                echo "$FSM" | grep -q 'ai_damping' && break
            done
            echo "$FSM" | grep -q 'ai_damping' || die "robot not prone; aborting, no ReleaseMode"
        fi
        log "step3 prone confirmed -> ReleaseMode"
        REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode')
        log "step3 release: ${REL:-<no answer>}"
        echo "$REL" | grep -q 'rc=0' || { sleep 5; REL=$($SDK motion-release $NIC 2>&1 | grep -a 'ReleaseMode'); log "step3 release retry: ${REL:-<no answer>}"; }
        echo "$REL" | grep -q 'rc=0' || die "ReleaseMode failed"
        MM2=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
        log "step3 recheck: $MM2"
        echo "$MM2" | grep -q 'name= *$' || echo "$MM2" | grep -q 'name=$' || die "service still active after release"
    fi
else
    log "step3 already released (name empty) -> continue"
fi

# ---- 4. LowState quality: ~1 kHz + 16-axis mode=0 ------------------------
CAP=$($SDK low-capture $NIC rt/lowstate 2 200 2>&1 | grep -a '^LOW_SAMPLE,' | tail -1)
N=$(echo "$CAP" | sed -n 's/^LOW_SAMPLE,[0-9.]*,\([0-9]*\),.*/\1/p')
MODES16=$(echo "$CAP" | python3 -c '
import sys
f = sys.stdin.read().strip().split(",")
if len(f) < 14 + 35*6:
    print("?"); sys.exit()
print(",".join(sorted(set(f[14+i*6+4] for i in range(16)))))' 2>/dev/null || echo '?')
log "step4 packets=${N:-0} 16-axis modes={$MODES16}"
if (( DRY == 1 )); then
    log "dry-run: steps 1-3 PASS; skipping quality gate that assumes released control"
else
    [[ -n "$N" && "$N" -ge 1500 ]] || die "LowState degraded (${N:-0}/2s, expect >=1500)"
    [[ "$MODES16" == "0" ]] || die "16-axis mode={$MODES16} but expected all 0 - another LowCmd writer is active"
fi

if (( DRY == 1 )); then
    log "dry-run: PASS (no ReleaseMode, no LowCmd, no motion)"
    exit 0
fi

# ---- 5. local monitoring -------------------------------------------------
log "step5 starting ${MONITOR}s monitoring"
nice -n 10 $SDK low-capture $NIC rt/lowstate "$MONITOR" 2 >"$SESS/low_capture_fast.log" 2>&1 &
MON1=$!
nice -n 10 $SDK low-protection $NIC "$MONITOR" >"$SESS/low_protection.log" 2>&1 &
MON2=$!
rm -f debug_policy.csv debug_lowcmd.csv policy_diag.log

# ---- 6. launch publisher -------------------------------------------------
log "step6 launching quiet_acq_r publisher"
log "    >>> A = factorystand rise (200/4 held); B = direct takeover -> PolicyWalk"
log "    >>> LY = vx, LX = vy, RX = yaw (envelope 0.8/0.45/0.8)"
log "    >>> A = brake -> FixedStand, Y = squat, X = EMERGENCY (remote X / physical e-stop)"
log "    >>> stand-hold 120 s auto-squat backstop; 30 min walk backstop (60 s/180 s caps removed)"
log "    >>> Ctrl+C is NOT an e-stop"
printf "GO\n" | $BIN "$YAML" "$MAP" "$NIC" --i-confirm-lowcmd-publish \
    --stand t2 --zero-b-trial \
    --stand-trajectory "$TRAJ" \
    --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 \
    --stand-hold-seconds 120 2>&1 | tee "$SESS/publisher.log"
RC=${PIPESTATUS[1]}
log "step6 publisher exit rc=$RC"

kill "$MON1" "$MON2" 2>/dev/null || true
wait "$MON1" "$MON2" 2>/dev/null || true

# ---- 7. control stays released; restoration is a MANUAL, consented step ----
# Do NOT auto SelectMode here: on this firmware SelectMode("ai") makes the dog
# stand up from prone (2026-11-09 field finding, repeated in the deployment
# contract). Restoring factory control must be a separate operator decision.
log "step7 NOTE: control remains RELEASED (name empty). Factory remote is inactive."
log "      To restore: as2w_sdk2 motion-select $NIC ai  -- this makes the dog STAND UP;"
log "      do it only with clear space and explicit consent."
log "done rc=$RC dir=$SESS"
exit "$RC"
