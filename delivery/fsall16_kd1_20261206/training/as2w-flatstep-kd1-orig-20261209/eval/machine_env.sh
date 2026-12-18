#!/usr/bin/env bash
# Machine / contract / harness fingerprint for the flat-kd1 line (evidence, read-only).
set -uo pipefail
KD1=/home/robot/as2w-flatstep-kd1-orig-20261209
HIMSTACK=/home/robot/as2w-flatstep-him-20261209
MUJ=/home/robot/venvs/mujoco-l40match/bin/python
ISAAC=/home/robot/IsaacLab/.venv/bin/python
mkdir -p "$KD1/eval/evidence"
"$ISAAC" - "$KD1/eval/evidence/machine_env.json" "$KD1" "$HIMSTACK" "$MUJ" <<'PY'
import hashlib, json, os, subprocess, sys
outp, kd1, himstack, muj = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4]

def sha(p):
    if not os.path.isfile(p):
        return None
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()

def run(cmd):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=60).stdout.strip()
    except Exception as e:
        return "ERR " + str(e)

d = {
    "generated_at_utc": run("date -u +%FT%TZ"),
    "hostname": run("hostname"),
    "machine": "P3",
    "gpu": run("nvidia-smi --query-gpu=name,memory.total,driver_version --format=csv,noheader"),
    "gpu_busy_at_fingerprint": run(
        "nvidia-smi --query-gpu=memory.used,utilization.gpu --format=csv,noheader"),
    "training_processes_at_fingerprint": run(
        "ps aux | grep -E '[t]rain_flat|[t]rain_as2w' | wc -l"),
    "isaac_venv": {
        "python": os.path.realpath(sys.executable),
        "versions": run(sys.executable + " -c \"import sys,torch,numpy;print(sys.version.split()[0],"
                        "torch.__version__,numpy.__version__)\""),
        "onnx": run(sys.executable + " -c \"import onnx;print(onnx.__version__)\""),
        "onnxruntime": run(sys.executable + " -c \"import onnxruntime;print(onnxruntime.__version__)\""),
    },
    "mujoco_venv": {
        "python": muj,
        "versions": run(muj + " -c \"import sys,mujoco,numpy,onnxruntime as o;print(sys.version.split()[0],"
                        "mujoco.__version__,numpy.__version__,o.__version__)\""),
    },
    "kd1_assets": {n: {"bytes": os.path.getsize(os.path.join(kd1, n)),
                       "sha256": sha(os.path.join(kd1, n))}
                   for n in ("model_6800.pt", "policy.onnx", "env.yaml", "agent.yaml", "run.json")},
    "him_stack": {n: sha(os.path.join(himstack, n))
                  for n in ("contract.py", "strict_env_flat_multicmd.py",
                            "train_flat_multicmd.py", "export_onnx.py", "cmdblind.py",
                            "step_terrain_lib.py", "mj_strict_flatstep.py")},
    "him_rsl": {
        "path": "/home/robot/as2w-l40-migrate-20261209/himloco-go2w/rsl_rl",
        "him_actor_critic.py": sha("/home/robot/as2w-l40-migrate-20261209/himloco-go2w/"
                                   "rsl_rl/rsl_rl/modules/him_actor_critic.py"),
        "him_estimator.py": sha("/home/robot/as2w-l40-migrate-20261209/himloco-go2w/"
                                "rsl_rl/rsl_rl/modules/him_estimator.py"),
    },
    "mujoco_eval": {
        "asset_mjcf": "/home/robot/as2w-evalmj-20261209/assets/mjcf/as2w_strict_cylwheel.xml",
        "asset_mjcf_sha": sha("/home/robot/as2w-evalmj-20261209/assets/mjcf/"
                              "as2w_strict_cylwheel.xml"),
        "multicap_eval_mj.py": sha("/home/robot/as2w-evalmj-20261209/multicap_eval_mj.py"),
        "private_57_adapter": sha(os.path.join(kd1, "eval", "mj_strict.py")),
        "flat_walk_runner": sha(os.path.join(kd1, "eval", "flat_walk_kd1.py")),
        "flat_robust_runner": sha(os.path.join(kd1, "eval", "flat_robust_kd1.py")),
        "flat_multicmd_runner": sha(os.path.join(kd1, "eval", "flat_multicmd_kd1.py")),
    },
}
json.dump(d, open(outp, "w"), indent=1)
print(json.dumps(d, indent=1))
PY
sha256sum "$KD1/eval/evidence/machine_env.json"
echo MACHINE_ENV_DONE
