#!/usr/bin/env bash
# Bare-bones read-only transition capture (no waiting gates).
#
# Starts three pure-subscription recorders IMMEDIATELY from whatever state the
# dog is in, so nothing of a prone->stand-up->stable transition is missed.
# The operator stands the dog with the FACTORY remote inside the window.
# Read-only: zero LowCmd published, zero control-rights changes. Pure
# subscription cannot move the dog, so there is no safety gate to enforce;
# the two pre-flights below are fail-fast DATA checks (~2 s total, no waiting):
# they only stop a window from opening on a dead link or on a dog that is not
# under the factory controller (which would waste the operator's stand-up).
#
# Usage: run_hipdiag_transition_capture.sh [seconds]   # default 120
set -u
DURATION=${1:-120}
[[ $# -ge 2 || ! $DURATION =~ ^[0-9]+$ ]] && { echo "usage: $0 [seconds]" >&2; exit 2; }
cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
[[ -x build-sdk2/as2w_sdk2 ]] || { echo "FATAL: build-sdk2/as2w_sdk2 missing" >&2; exit 4; }

STAMP=$(date +%Y%m%d-%H%M%S)
SESS=/root/field_sessions/${STAMP}_official-og-trans
mkdir -p "$SESS"
LOG=$SESS/session.log
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

echo "[transition-capture] dir=$SESS duration=${DURATION}s start=$(date '+%F %T')" | tee -a "$LOG"

# Two instant fail-fast pre-flights (no waiting; ~2 s total).
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
echo "[transition-capture] pre: ${PROBE:-<no packets>}" | tee -a "$LOG"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { echo "FATAL: LowState not flowing ($PACKETS pkts) -- link down, nothing to record" >&2; exit 5; }
MM=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
echo "[transition-capture] pre: $MM" | tee -a "$LOG"
RC=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC" == 0 ]] || { echo "FATAL: CheckMode rc=$RC (main controller unreachable)" >&2; exit 5; }
echo "$MM" | grep -qP 'name=\K\S+' || { echo "FATAL: motion service name EMPTY (control released) -- a remote stand-up would NOT be the factory controller" >&2; exit 5; }

echo "[transition-capture] OPERATOR: stand the dog with the FACTORY remote NOW; keep it standing until the window ends." | tee -a "$LOG"

nice -n 10 $SDK lowcmd-capture $NIC rt/lowcmd "$DURATION" 10 >"$SESS/lowcmd_capture.log" 2>&1 &
M0=$!
nice -n 10 $SDK low-capture $NIC rt/lowstate "$DURATION" 2 >"$SESS/low_capture_fast.log" 2>&1 &
M1=$!
nice -n 10 $SDK low-protection $NIC "$DURATION" >"$SESS/low_protection.log" 2>&1 &
M2=$!
( for i in $(seq 1 $((DURATION / 2))); do
      sleep 2
      echo "fsm@+$((i*2))s: $($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')" >> "$LOG"
  done ) &
POLL=$!

wait $M0; R0=$?
wait $M1; R1=$?
wait $M2; R2=$?
kill $POLL 2>/dev/null

echo "[transition-capture] rc cmd=$R0 state=$R1 protect=$R2 end=$(date '+%F %T')" | tee -a "$LOG"
ls -la "$SESS" | tee -a "$LOG"
echo "[transition-capture] done: pull $SESS to the workstation and run validate_session.py --mode og-trans"
