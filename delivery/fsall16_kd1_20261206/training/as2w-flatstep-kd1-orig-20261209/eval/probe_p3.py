"""P3 probe for the flat-kd1 (fsall16_kd1 / model_6800) migration line.

Read-only: sha256 of the migrated assets, checkpoint structure, ONNX graph,
HIM stack SHA, HIM rsl_rl path, MuJoCo evalmj availability.
"""
import hashlib
import json
import os
import subprocess
import sys

KD1 = "/home/robot/as2w-flatstep-kd1-orig-20261209"
HIMSTACK = "/home/robot/as2w-flatstep-him-20261209"
MIRROR = "/home/robot/as2w-l40-migrate-20261209"
ISAACPY = "/home/robot/IsaacLab/.venv/bin/python"
MUJ = "/home/robot/venvs/mujoco-l40match/bin/python"


def sha(p):
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def main():
    out = {"kd1_dir": KD1, "files": {}}
    for name in ("model_6800.pt", "policy.onnx", "env.yaml", "agent.yaml", "run.json",
                 "train_vy06.sh"):
        p = os.path.join(KD1, name)
        out["files"][name] = {"exists": os.path.isfile(p),
                              "bytes": os.path.getsize(p) if os.path.isfile(p) else None,
                              "sha256": sha(p) if os.path.isfile(p) else None}

    print("== kd1 assets ==")
    for k, v in out["files"].items():
        print(f"  {k:18s} {v['bytes']} {v['sha256']}")

    print("== HIM stack ==")
    out["him_stack"] = {}
    for name in ("contract.py", "strict_env_flat_multicmd.py", "train_flat_multicmd.py",
                 "export_onnx.py", "cmdblind.py", "step_terrain_lib.py"):
        p = os.path.join(HIMSTACK, name)
        ok = os.path.isfile(p)
        out["him_stack"][name] = {"exists": ok, "sha256": sha(p) if ok else None}
        print(f"  {name:32s} {out['him_stack'][name]['sha256']}")

    print("== HIM rsl / mujoco evalmj ==")
    for p in (os.path.join(MIRROR, "himloco-go2w", "rsl_rl"),
              os.path.join(MIRROR, "as2w-strict-work", "mjeval"),
              os.path.join(MIRROR, "as2w-strict-work", "mjeval", "assets")):
        print("  exists", os.path.exists(p), p)
        out.setdefault("paths", {})[p] = os.path.exists(p)
    mj = os.path.join(MIRROR, "as2w-strict-work", "mjeval", "assets", "mjcf",
                      "as2w_strict_cylwheel.xml")
    out["paths"][mj] = os.path.exists(mj)
    print("  exists", os.path.exists(mj), mj)

    # checkpoint structure (torch)
    print("== ckpt structure ==")
    code = r"""
import torch, json
ck = torch.load(%r, map_location="cpu", weights_only=False)
print("top keys:", sorted(ck.keys()))
a = ck["actor_state_dict"]; c = ck["critic_state_dict"]
print("iter:", ck.get("iter"))
for k in sorted(a): print("  actor", k, tuple(a[k].shape))
for k in sorted(c): print("  critic", k, tuple(c[k].shape))
print("infos:", str(ck.get("infos"))[:300])
""" % os.path.join(KD1, "model_6800.pt")
    r = subprocess.run([ISAACPY, "-c", code], capture_output=True, text=True, timeout=300)
    print(r.stdout)
    if r.returncode != 0:
        print("STDERR", r.stderr[-3000:])
    out["ckpt_stdout"] = r.stdout

    # ONNX graph
    print("== onnx graph ==")
    code2 = r"""
import onnxruntime as ort, numpy as np
s = ort.InferenceSession(%r, providers=["CPUExecutionProvider"])
i = s.get_inputs()[0]; o = s.get_outputs()[0]
print("input", i.name, i.shape, i.type)
print("output", o.name, o.shape, o.type)
print("providers", s.get_providers())
try:
    import onnx
    m = onnx.load(%r)
    print("opset", [(x.domain, x.version) for x in m.opset_import])
    print("nodes", [n.op_type for n in m.graph.node])
    print("n_params", sum(int(np.prod(t.dims)) for t in m.graph.initializer))
except Exception as e:
    print("onnx pkg unavailable:", e)
x = np.zeros((2, 57), np.float32)
print("zero-obs action", s.run(None, {"obs": x})[0])
""" % (os.path.join(KD1, "policy.onnx"), os.path.join(KD1, "policy.onnx"))
    r2 = subprocess.run([MUJ, "-c", code2], capture_output=True, text=True, timeout=300)
    print(r2.stdout)
    if r2.returncode != 0:
        print("STDERR", r2.stderr[-3000:])
    out["onnx_stdout"] = r2.stdout

    # versions
    print("== versions ==")
    for py in (ISAACPY, MUJ):
        code3 = ("import sys, torch, numpy; print(sys.version.split()[0], 'torch', torch.__version__, "
                 "'numpy', numpy.__version__)" if py == ISAACPY else
                 "import sys, numpy, mujoco, onnxruntime as ort; print(sys.version.split()[0], 'mujoco', "
                 "mujoco.__version__, 'numpy', numpy.__version__, 'ort', ort.__version__)")
        r3 = subprocess.run([py, "-c", code3], capture_output=True, text=True, timeout=120)
        print(f"  {py}: {r3.stdout.strip()} {r3.stderr.strip()[:200]}")
        out.setdefault("versions", {})[py] = r3.stdout.strip()

    with open("/tmp/flat_kd1_probe.json", "w") as fh:
        json.dump(out, fh, indent=1)
    print("PROBE_DONE /tmp/flat_kd1_probe.json")


if __name__ == "__main__":
    main()
