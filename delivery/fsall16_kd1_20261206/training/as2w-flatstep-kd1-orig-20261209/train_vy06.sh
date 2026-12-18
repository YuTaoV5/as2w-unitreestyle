#!/usr/bin/env bash
# Full vy06 lane training (400 iters, 4096 env, seed 123).
# ONE change vs the control arm: flat_env_cfg.py lin_vel_y (-0.9,0.9) -> (-0.6,0.6).
# Warm start: control arm model_6499 (doubled envelope, no cadence/support term).
# All gated reward lanes stay at their defaults (all 0.0) -- same as the control arm.
set -uo pipefail
RUN=/root/gpufree-data/as2w-vy06-20261204
CKPT=/root/gpufree-data/as2w-stepfreq-20261204/logs/rsl_rl/unitree_as2w_flat/2026-12-04_18-01-26_sf_ctl_ranges/model_6499.pt
D=/root/robotlab-refs/robot_lab/source/robot_lab/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w
LOG="$RUN/vy06_range060.log"
mkdir -p "$RUN"
cd "$RUN" || exit 3
if [ ! -f "$CKPT" ]; then echo "VY06 REFUSE missing warm start $CKPT"; exit 2; fi
{
  echo "VY06 start $(date -u +%FT%TZ) iters=400 envs=4096 seed=123 run_name=vy06_range060"
  echo "ckpt=$(sha256sum "$CKPT")"
  echo "flat_env_cfg=$(sha256sum "$D/flat_env_cfg.py")"
  echo "stepping_py=$(sha256sum "$D/stepping.py")"
  grep -n "lin_vel_y" "$D/flat_env_cfg.py"
  echo "env_gates STEP_FREQ_WEIGHT=${AS2W_STEP_FREQ_WEIGHT:-unset(default 0.0)} SUPPORT_WEIGHT=${AS2W_SUPPORT_WEIGHT:-unset(default 0.0)} BRAKE_LIFT_WEIGHT=${AS2W_BRAKE_LIFT_WEIGHT:-unset(default 0.0)} CMD_ENVELOPE=${AS2W_CMD_ENVELOPE:-unset(default stepfreq)}"
} > "$LOG"
/root/as2w/preflight/isaac-python \
  /root/robotlab-refs/robot_lab/scripts/reinforcement_learning/rsl_rl/train.py \
  --task RobotLab-Isaac-Velocity-Flat-Unitree-AS2W-v0 \
  --num_envs 4096 --max_iterations 400 --headless \
  --checkpoint "$CKPT" --seed 123 --run_name vy06_range060 \
  >> "$LOG" 2>&1
rc=$?
echo "VY06 end $(date -u +%FT%TZ) rc=$rc" >> "$LOG"
exit $rc
