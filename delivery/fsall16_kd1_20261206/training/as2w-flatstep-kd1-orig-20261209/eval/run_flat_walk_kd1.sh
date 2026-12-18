#!/usr/bin/env bash
# =============================================================================
# Flat-walk gate for the kd1 flat base (fsall16_kd1 / model_6800.pt)
#   machine = P3 (MuJoCo 3.2.3 / numpy 1.26.4 venv), CPU only, no GPU, no training
#   cmd vx = 0.5 m/s x 10 s, heading hold 0.5/+-1.6, 3 seeds
#   gate: mean_vx >= 0.05  (lead mapping criterion) and track_ratio reported
#   policies: shipped kd1 57-input ONNX and the HIM iter0 342-input export
# =============================================================================
set -uo pipefail
KD1=/home/robot/as2w-flatstep-kd1-orig-20261209
HIMSTACK=/home/robot/as2w-flatstep-him-20261209
ASSETDIR=/home/robot/as2w-evalmj-20261209
MUJ=/home/robot/venvs/mujoco-l40match/bin/python
cd "$KD1/eval" || exit 1

echo "=== assets sha ==="
sha256sum "$ASSETDIR/assets/mjcf/as2w_strict_cylwheel.xml"
sha256sum "$HIMSTACK/mj_strict_flatstep.py"

echo "=== assemble private eval dirs ==="
rm -rf evalmj57 evalmj342
mkdir -p evalmj57 evalmj342
cp "$HIMSTACK/mj_strict_flatstep.py" evalmj57/mj_strict_flatstep.py
cp mj_strict.py evalmj57/mj_strict.py
cp "$ASSETDIR/multicap_eval_mj.py" evalmj57/multicap_eval_mj.py
cp flat_walk_kd1.py evalmj57/flat_walk_kd1.py
ln -sfn "$ASSETDIR/assets" evalmj57/assets

cp "$HIMSTACK/mj_strict_flatstep.py" evalmj342/mj_strict.py
cp "$ASSETDIR/multicap_eval_mj.py" evalmj342/multicap_eval_mj.py
cp flat_walk_kd1.py evalmj342/flat_walk_kd1.py
ln -sfn "$ASSETDIR/assets" evalmj342/assets

echo "=== kd1 57-input policy.onnx (shipped) ==="
cd "$KD1/eval/evalmj57" || exit 1
"$MUJ" flat_walk_kd1.py 57 "$KD1/policy.onnx" 2>flat_walk_57.err
echo "FLAT_WALK_57_RC=$?"
tail -5 flat_walk_57.err

echo "=== HIM iter0 342-input export (warm start ckpt model_0.pt) ==="
cd "$KD1/eval/evalmj342" || exit 1
"$MUJ" flat_walk_kd1.py 342 "$KD1/warmstart_kd1/export_iter0/policy.onnx" 2>flat_walk_342.err
echo "FLAT_WALK_342_RC=$?"
tail -5 flat_walk_342.err

echo "=== collect ==="
"$MUJ" - <<'PY'
import glob, json, os
rows = []
for m in ("57", "342"):
    for p in glob.glob("/tmp/flat_walk_kd1_%s_*/flat_walk.json" % m):
        d = json.load(open(p))
        for r in d["rows"]:
            r["machine"] = "P3"
            r["mujoco"] = "3.2.3 / numpy 1.26.4"
            rows.append(r)
json.dump({"machine": "P3", "rows": rows,
           "kd1_in_package_sim2sim_reference": {
               "note": "full-envelope closed-loop sim2sim (kd1.0 sim2sim.json): "
                       "vx +-1.6 tracking_ratio 1.0837 / 0.9432, wz +-1.6 1.0382 / 0.9933, "
                       "vy +-0.6 1.0355 / 0.9683, 0 falls"},
           },
          open("/home/robot/as2w-flatstep-kd1-orig-20261209/eval/flat_walk_summary.json", "w"),
          indent=1)
print(json.dumps(rows, indent=1)[:4000])
print("COLLECT_DONE")
PY
echo FLAT_WALK_ALL_DONE
