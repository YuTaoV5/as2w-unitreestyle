#!/usr/bin/env bash
# Resume slow_v3 from the last periodic checkpoint (it was paused at ~iter 7080,
# last save = model_7050).  Same task/config; +550 it reaches 7600.
set -uo pipefail
CKPT="logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_14-35-59_slow_v3/model_7050.pt"
CKPT_SHA_EXPECT="88406f2c96f506baf731983a76cb696479ca39ce6cff5e838e711a22dd617af1"
CLONE=/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet
export OMNI_KIT_ACCEPT_EULA=YES PYTHONPATH="$CLONE"
cd /home/robot/as2w-quiet-flat-20261210/run/slow_v3
SHA=$(sha256sum "$CKPT" | cut -d' ' -f1)
[ "$SHA" = "$CKPT_SHA_EXPECT" ] || { echo "REFUSE ckpt sha mismatch"; exit 8; }
/home/robot/IsaacLab/.venv/bin/python /home/robot/as2w-quiet-flat-20261210/patch/quiet_train.py \
  --rl_library rsl_rl \
  --task RobotLab-Isaac-Velocity-Flat-QuietSlow-Unitree-AS2W-v0 \
  --num_envs 1024 --max_iterations 550 \
  --checkpoint "$CKPT" --seed 123 \
  --run_name slow_v3_resume --logger tensorboard --device cuda:0 \
  >> resume.log 2>&1
echo "SLOW v3 resume end $(date -u +%FT%TZ) rc=$?" >> resume.log
