#!/usr/bin/env bash
# Stage A (acoustics-first, moderate envelope vx+-0.4 / vy+-0.3 / wz+-0.5)
# starts from the soft-landing policy quiet_v2 it7100, 400 it.
set -uo pipefail
CKPT=/home/robot/as2w-quiet-flat-20261210/run/quiet_v2/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-10_20-16-35_quiet_v2/model_7100.pt
CKPT_SHA_EXPECT=$(sha256sum "$CKPT" | cut -d' ' -f1)
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE"
cd /home/robot/as2w-quiet-flat-20261210/run/acq_a
sha256sum "$CKPT" > ckpt.sha
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-AcousticQuiet-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 400 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name acq_a --logger tensorboard --device cuda:0 \
  > run.log 2>&1
echo "ACQ_A end $(date -u +%FT%TZ) rc=$?" >> run.log
