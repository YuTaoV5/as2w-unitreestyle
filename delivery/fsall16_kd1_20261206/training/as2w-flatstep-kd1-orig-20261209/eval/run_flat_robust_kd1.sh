#!/usr/bin/env bash
# Secondary robustness for the kd1 flat base: friction sweep + zero-command hold.
# Primary gate = run_flat_walk_kd1.sh (cmd 0.5 x 10 s, mean_vx >= 0.05).
set -uo pipefail
KD1=/home/robot/as2w-flatstep-kd1-orig-20261209
MUJ=/home/robot/venvs/mujoco-l40match/bin/python
cd "$KD1/eval/evalmj57" || exit 1
cp -f ../flat_robust_kd1.py .
"$MUJ" flat_robust_kd1.py 57 "$KD1/policy.onnx" 2>flat_robust_57.err
echo "FLAT_ROBUST_RC=$?"
tail -5 flat_robust_57.err
mkdir -p "$KD1/eval/evidence"
for f in $(ls -d /tmp/flat_robust_kd1_57_*/flat_robust.json 2>/dev/null); do
  cp -f "$f" "$KD1/eval/evidence/flat_robust_57.json"
done
sha256sum "$KD1/eval/evidence/flat_robust_57.json"
echo FLAT_ROBUST_DONE
