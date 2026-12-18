#!/usr/bin/env bash
# Stage B (push speed back out: vx+-0.8 / vy+-0.45 / wz+-0.8), same acoustic pressure.
# Starts from stage A's final checkpoint, 400 it.
set -uo pipefail
CKPT=${CKPT:-/home/robot/as2w-quiet-flat-20261210/run/acq_a/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-34-39_acq_a/model_7499.pt}
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE"
cd /home/robot/as2w-quiet-flat-20261210/run/acq_b
ls $CKPT >/dev/null 2>&1 || { echo "REFUSE no stage-A ckpt: $CKPT"; exit 8; }
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-AcousticSpeed-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 400 \
  --checkpoint $CKPT --seed 123 \
  --run_name acq_b --logger tensorboard --device cuda:0 \
  > run.log 2>&1
echo "ACQ_B end $(date -u +%FT%TZ) rc=$?" >> run.log
