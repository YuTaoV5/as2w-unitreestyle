#!/usr/bin/env bash
# Read-only WALK capture: stand -> default walking (fwd/back/strafe/turn) -> stand.
# Same zero-LowCmd guarantees as run_hipdiag_transition_capture.sh, plus two
# 1 Hz auxiliary read-only streams:
#   sport_state.log  -- rt/lf/sportmodestate: official mode + body velocity
#   remote_state.log -- rt/wirelesscontroller: operator stick/keys timeline
# Runs fully autonomously on CPRO once launched: if the management link (USB/
# WiFi) drops while the dog walks, recording continues; pull logs afterwards.
#
# Usage: run_hipdiag_walk_capture.sh [seconds]   # default 240
set -u
DURATION=${1:-240}
[[ $# -ge 2 || ! $DURATION =~ ^[0-9]+$ ]] && { echo "usage: $0 [seconds]" >&2; exit 2; }
cd /root/as2w_deploy || { echo "FATAL: /root/as2w_deploy missing" >&2; exit 4; }
[[ -x build-sdk2/as2w_sdk2 ]] || { echo "FATAL: build-sdk2/as2w_sdk2 missing" >&2; exit 4; }

STAMP=$(date +%Y%m%d-%H%M%S)
SESS=/root/field_sessions/${STAMP}_official-walk
mkdir -p "$SESS"
LOG=$SESS/session.log
SDK="env LD_LIBRARY_PATH=/root/unitree_sdk2_install/lib ./build-sdk2/as2w_sdk2"
NIC=eth0

echo "[walk-capture] dir=$SESS duration=${DURATION}s start=$(date '+%F %T')" | tee -a "$LOG"

# Two instant fail-fast pre-flights (~2 s total, no waiting).
PROBE=$($SDK low-state $NIC rt/lowstate 1 2>&1 | grep -a '^low ' | tail -1)
echo "[walk-capture] pre: ${PROBE:-<no packets>}" | tee -a "$LOG"
PACKETS=$(echo "$PROBE" | grep -oP 'packets=\K[0-9]+' || echo 0)
[[ "$PACKETS" -ge 100 ]] || { echo "FATAL: LowState not flowing ($PACKETS pkts) -- link down, nothing to record" >&2; exit 5; }
MM=$($SDK motion-mode $NIC 2>&1 | grep -a 'CheckMode')
echo "[walk-capture] pre: $MM" | tee -a "$LOG"
RC=$(echo "$MM" | grep -oP 'rc=\K[0-9]+' || echo 999)
[[ "$RC" == 0 ]] || { echo "FATAL: CheckMode rc=$RC (main controller unreachable)" >&2; exit 5; }
echo "$MM" | grep -qP 'name=\K\S+' || { echo "FATAL: motion service name EMPTY (control released)" >&2; exit 5; }

echo "[walk-capture] OPERATOR: walk the sequence with the FACTORY remote. You may UNPLUG USB after this line -- recording continues on CPRO." | tee -a "$LOG"

nice -n 10 $SDK lowcmd-capture $NIC rt/lowcmd "$DURATION" 10 >"$SESS/lowcmd_capture.log" 2>&1 &
M0=$!
nice -n 10 $SDK low-capture $NIC rt/lowstate "$DURATION" 2 >"$SESS/low_capture_fast.log" 2>&1 &
M1=$!
nice -n 10 $SDK low-protection $NIC "$DURATION" >"$SESS/low_protection.log" 2>&1 &
M2=$!
nice -n 10 $SDK sport-state $NIC "$DURATION" >"$SESS/sport_state.log" 2>&1 &
M3=$!
nice -n 10 $SDK remote-state $NIC "$DURATION" >"$SESS/remote_state.log" 2>&1 &
M4=$!
( for i in $(seq 1 $((DURATION / 2))); do
      sleep 2
      echo "fsm@+$((i*2))s: $($SDK sport-command $NIC get-state 2>&1 | grep -a 'fsm_name')" >> "$LOG"
  done ) &
POLL=$!

wait $M0; R0=$?
wait $M1; R1=$?
wait $M2; R2=$?
wait $M3; R3=$?
wait $M4; R4=$?
kill $POLL 2>/dev/null

echo "[walk-capture] rc cmd=$R0 state=$R1 protect=$R2 sport=$R3 remote=$R4 end=$(date '+%F %T')" | tee -a "$LOG"
ls -la "$SESS" | tee -a "$LOG"
echo "[walk-capture] done: pull $SESS to the workstation and run validate_session.py --mode og-trans"
