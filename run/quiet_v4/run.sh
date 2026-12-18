#!/usr/bin/env bash
# Quiet-flat continuation: model_6800 (fsall16_kd1) -> 500 it at the quiet reward set.
# Fail-closed: base SHA, task registration, patch SHA, then launch.
set -uo pipefail
CKPT=/home/robot/as2w-archive-kd1-20261210/training/as2w-flatstep-kd1-orig-20261209/model_6800.pt
CKPT_SHA_EXPECT=010ce1600a4df19724ccc25fd3f72fd168a00e8d12644860e02cda2ee31d2384
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES
export PYTHONPATH="$CLONE"
cd /home/robot/as2w-quiet-flat-20261210/run/quiet_v4
: > run.log
{
  echo "QUIET v4 start $(date -u +%FT%TZ)"
  echo "ckpt=$(sha256sum "$CKPT")"
  echo "quiet_py=$(sha256sum "$CLONE/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w/quiet.py")"
  echo "quiet_env_cfg=$(sha256sum "$CLONE/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w/quiet_env_cfg.py")"
  echo "flat_env_cfg=$(sha256sum "$CLONE/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w/flat_env_cfg.py")"
  grep -c "RobotLab-Isaac-Velocity-Flat-Quiet" "$CLONE/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w/__init__.py"
} >> run.log
SHA=$(sha256sum "$CKPT" | cut -d' ' -f1)
[ "$SHA" = "$CKPT_SHA_EXPECT" ] || { echo "REFUSE base sha mismatch $SHA" >> run.log; exit 8; }
grep -q "RobotLab-Isaac-Velocity-Flat-QuietBalancedLift-Unitree-AS2W-v0" "$CLONE"/robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w/__init__.py \
  || { echo "REFUSE task not registered" >> run.log; exit 8; }
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-QuietBalancedLift-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 500 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name quiet_v4 --logger tensorboard --device cuda:0 \
  >> run.log 2>&1
rc=$?
echo "QUIET v4 end $(date -u +%FT%TZ) rc=$rc" >> run.log
exit $rc
