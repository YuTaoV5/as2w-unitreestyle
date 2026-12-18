#!/usr/bin/env bash
# E3: resume E2 (the delivered weight) for 800 more it -- marginal-gain probe.
set -uo pipefail
CKPT=/home/robot/as2w-quiet-flat-20261210/run/acq_e2/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-12_20-46-03_acq_e2/model_9096.pt
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE" AS2W_AC_W_CONTACT=2.5
cd /home/robot/as2w-quiet-flat-20261210/run/acq_contact
[ -f "$CKPT" ] || { echo "REFUSE missing $CKPT"; exit 8; }
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 800 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name acq_contact --logger tensorboard --device cuda:0 \
  > run.log 2>&1
echo "ACQ_CONTACT end $(date -u +%FT%TZ) rc=$?" >> run.log
