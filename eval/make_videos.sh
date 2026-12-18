#!/usr/bin/env bash
# Produce every MuJoCo capability video for the quiet-flat lane.
#   ./videos/reel_<policy>.mp4        one continuous take: stand -> fwd -> turn -> lateral
#   ./videos/compare_<cap>.mp4        policies side by side, same seed, lockstep
set -uo pipefail
E=/home/robot/as2w-quiet-flat-20261210/eval
D=$E/deliverables_onnx
B=$E/model_6800.exported.onnx
Q=$E/audit/v2_7100.onnx
C=$E/audit/ctl_7299.onnx
S=$E/audit/sv3_7599.onnx
OUT=$E/videos
mkdir -p "$OUT"
run() { MUJOCO_GL=egl /home/robot/venvs/mujoco/bin/python "$E/mujoco_video.py" "$@"; }

# 1) capability reels
run reel --onnx "baseline=$B" --out "$OUT" --segments fast
run reel --onnx "quiet_v2_it7100=$Q" --out "$OUT" --segments fast
run reel --onnx "slow_v3_it7599=$S" --out "$OUT" --segments slow

# 2) A/B comparisons on one command each
run compare --onnx "baseline=$B" --onnx "quiet_v2_it7100=$Q" \
  --cmd 0.5,0,0 --seconds 5 --title compare_forward --out "$OUT"
run compare --onnx "baseline=$B" --onnx "quiet_v2_it7100=$Q" \
  --cmd 0,0,0.5 --seconds 5 --title compare_turn --out "$OUT"
run compare --onnx "baseline=$B" --onnx "quiet_v2_it7100=$Q" \
  --cmd 0,0.4,0 --seconds 5 --title compare_lateral --out "$OUT"
run compare --onnx "baseline=$B" --onnx "quiet_v2_it7100=$Q" --onnx "control_v0=$C" \
  --cmd 0,0,0.5 --seconds 5 --title compare_turn_3way --out "$OUT"
run compare --onnx "baseline=$B" --onnx "slow_v3_it7599=$S" \
  --cmd 0.15,0,0 --seconds 5 --title compare_slow_forward --out "$OUT"
run compare --onnx "baseline=$B" --onnx "slow_v3_it7599=$S" \
  --cmd 0,0,0.12 --seconds 6 --title compare_slow_turn --out "$OUT"
echo VIDEOS_DONE
