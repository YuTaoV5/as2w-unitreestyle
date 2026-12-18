#!/usr/bin/env bash
# E3: resume E2 (the delivered weight) for 800 more it -- marginal-gain probe.
set -uo pipefail
CKPT=/home/robot/as2w-quiet-flat-20261210/run/acq_ripple/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-12_21-20-44_acq_ripple/model_9895.pt
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE" AS2W_AC_W_RIPPLE=1.5 AS2W_AC_TOL_VY=0.05
cd /home/robot/as2w-quiet-flat-20261210/run/acq_r2
[ -f "$CKPT" ] || { echo "REFUSE missing $CKPT"; exit 8; }
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 800 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name acq_r2 --logger tensorboard --device cuda:0 \
  > run.log 2>&1
echo "ACQ_R2 end $(date -u +%FT%TZ) rc=$?" >> run.log
