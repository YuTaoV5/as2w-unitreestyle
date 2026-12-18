#!/usr/bin/env bash
set -uo pipefail
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONPATH=/home/robot/robotlab-p3-20261208/source/robot_lab
export MUJOCO_GL=egl
cd /home/robot/as2w-quiet-flat-20261210/smoke
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-Unitree-AS2W-v0 \
  --num_envs 8 --max_iterations 2 \
  --checkpoint /home/robot/as2w-archive-kd1-20261210/training/as2w-flatstep-kd1-orig-20261209/model_6800.pt \
  --seed 123 --run_name smoke_baseline --logger tensorboard --device cuda:0 \
  > smoke_baseline.log 2>&1
echo "SMOKE_RC=$?" >> smoke_baseline.log
