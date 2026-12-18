#!/usr/bin/env bash
# kd1 flat base MULTI-COMMAND capability (lead 2026-12-09 requirement).
#   vx +0.5 / -0.3, vy +0.3 / -0.3, wz +0.5 / -0.5, zero sit 5 s, combo 0.4/0.2/0.3
#   10 s each (zero 5 s), 2 seeds, same harness/contract as run_flat_walk_kd1.sh
set -uo pipefail
KD1=/home/robot/as2w-flatstep-kd1-orig-20261209
MUJ=/home/robot/venvs/mujoco-l40match/bin/python
cd "$KD1/eval" || exit 1
mkdir -p evidence
sha256sum flat_multicmd_kd1.py

echo "=== 57: shipped kd1 policy.onnx ==="
cd "$KD1/eval/evalmj57" || exit 1
cp -f ../flat_multicmd_kd1.py .
"$MUJ" flat_multicmd_kd1.py 57 "$KD1/policy.onnx" 2>flat_multicmd_57.err
echo "MULTICMD_57_RC=$?"
tail -4 flat_multicmd_57.err

echo "=== 342: HIM iter0 export (warmstart_kd1) ==="
cd "$KD1/eval/evalmj342" || exit 1
cp -f ../flat_multicmd_kd1.py .
"$MUJ" flat_multicmd_kd1.py 342 "$KD1/warmstart_kd1/export_iter0/policy.onnx" 2>flat_multicmd_342.err
echo "MULTICMD_342_RC=$?"
tail -4 flat_multicmd_342.err

echo "=== collect ==="
for f in $(ls -d /tmp/flat_multicmd_kd1_57_*/flat_multicmd.json 2>/dev/null); do cp -f "$f" "$KD1/eval/evidence/flat_multicmd_57.json"; done
for f in $(ls -d /tmp/flat_multicmd_kd1_342_*/flat_multicmd.json 2>/dev/null); do cp -f "$f" "$KD1/eval/evidence/flat_multicmd_342.json"; done
sha256sum "$KD1/eval/evidence/flat_multicmd_57.json" "$KD1/eval/evidence/flat_multicmd_342.json"
echo FLAT_MULTICMD_ALL_DONE
