#!/usr/bin/env bash
# Stage E: tighten only the lateral hinge band (vy 0.12 -> 0.07).
# Starts from stage B final (model_7898), 400 it.
set -uo pipefail
CKPT=/home/robot/as2w-quiet-flat-20261210/run/acq_b/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-43-48_acq_b/model_7898.pt
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE"
cd /home/robot/as2w-quiet-flat-20261210/run/acq_e
[ -f "$CKPT" ] || { echo "REFUSE missing $CKPT"; exit 8; }
sha256sum "$CKPT" > ckpt.sha
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 400 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name acq_e --logger tensorboard --device cuda:0 \
  > run.log 2>&1
echo "ACQ_E end $(date -u +%FT%TZ) rc=$?" >> run.log
