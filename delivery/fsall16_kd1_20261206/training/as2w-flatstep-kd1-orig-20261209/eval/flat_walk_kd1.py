"""flat-walk gate for the kd1 flat base (lead criterion: mean_vx >= 0.05).

Same MuJoCo asset + contract as the Track2 flat_walk_diag.py:
  scene  : M.build_flat(mu=0.55)  (as2w_strict_cylwheel.xml + robot friction patch)
  spawn  : default stance, zero velocity, optional yaw / qvel seed jitter
  command: vx = 0.5 m/s, heading hold  wz = clip(0.5*(0 - yaw), +-1.6)
           (0.5 = the robot_lab/upstream heading gain; 1.6 = kd1 wz envelope)
  duration: 10 s @ 50 Hz policy / 200 Hz physics, 4 substeps per policy step
  metrics: mean_vx (displacement/time, same definition as Track2 flat_walk_diag),
           steady_vx_last5s, track_ratio = mean_vx/0.5, root_z_mean, tilt_max,
           fell (>60 deg), x_end

usage: python flat_walk_kd1.py <mode 57|342> <onnx> [<onnx> ...]
  mode 57  : evalmj57 dir, mj_strict.py = 57 adapter (mk_flat57.py)
  mode 342 : evalmj342 dir, mj_strict.py = patched 342 HIM runner (wheel-dq forced ON)
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))  # private evalmj

import mujoco as mj
import numpy as np

import multicap_eval_mj as M

MODE = sys.argv[1]
assert MODE in ("57", "342"), MODE
OUTDIR = "/tmp/flat_walk_kd1_%s_%d" % (MODE, os.getpid())
os.makedirs(OUTDIR, exist_ok=True)

VX = 0.5
DUR = 10.0
POLICY_DT = 0.02
HEADING_GAIN = 0.5
HEADING_CLIP = 1.6
MU = 0.55

SEEDS = [  # (tag, yaw0, qvel jitter amplitude)
    ("s0", 0.0, 0.0),
    ("s1", 0.05, 0.2),
    ("s2", -0.05, 0.2),
]


class ForceWheelFeedback(M.StrictMujoco):
    """kd1 obs has wheel dq; the HIM export.json meta would zero it (harness-only)."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.wheel_feedback = True


def run(onnx, seed_tag, yaw0, jitter):
    path = M.build_flat(MU, os.path.join(OUTDIR, "flat.xml"))
    cls = M.StrictMujoco if MODE == "57" else ForceWheelFeedback
    sim = cls(path, onnx, order=M.ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    if jitter:
        rng = np.random.default_rng({"s0": 0, "s1": 1, "s2": 2}[seed_tag])
        sim.data.qvel[6:] = rng.uniform(-jitter, jitter, sim.model.nv - 6)
    sim.data.qpos[3:7] = [np.cos(yaw0 / 2.0), 0.0, 0.0, np.sin(yaw0 / 2.0)]
    mj.mj_forward(sim.model, sim.data)
    if hasattr(sim, "reset_history"):
        sim.reset_history()
    sim.last_action[:] = 0.0
    n = int(round(DUR / POLICY_DT))
    x0 = float(sim.data.qpos[0])
    xs, zs, tilts, vx_body = [], [], [], []
    for _ in range(n):
        yaw = M.yaw_of(sim.data.qpos)
        cmd = (VX, 0.0, float(np.clip(HEADING_GAIN * (0.0 - yaw), -HEADING_CLIP, HEADING_CLIP)))
        obs = sim.build_obs(cmd)
        a, _, _ = sim.act(obs, cmd)
        sim.apply(a)
        sim.step(4)
        xs.append(float(sim.data.qpos[0]))
        zs.append(float(sim.data.qpos[2]))
        g = sim._projected_gravity()
        tilts.append(float(np.degrees(np.arccos(np.clip(-g[2], -1.0, 1.0)))))
        vx_body.append(float(sim.data.qvel[0]))
    xs, zs, tilts = np.array(xs), np.array(zs), np.array(tilts)
    half = len(xs) // 2
    dx = float(xs[-1] - x0)
    steady = float((xs[-1] - xs[half]) / ((len(xs) - half) * POLICY_DT))
    mean_vx = float(dx / (len(xs) * POLICY_DT))
    res = {
        "mode": MODE, "onnx": onnx, "onnx_sha256": sha_of(onnx),
        "scene": "flat (M.build_flat, mu %.2f)" % MU,
        "cmd_vx": VX, "duration_s": DUR, "heading_gain": HEADING_GAIN,
        "heading_clip": HEADING_CLIP, "seed_tag": seed_tag, "yaw0_rad": yaw0,
        "qvel_jitter_rad_s": jitter,
        "x0": round(x0, 3), "x_end": round(float(xs[-1]), 3),
        "mean_vx": round(mean_vx, 4),
        "mean_body_vx": round(float(np.mean(vx_body)), 4),
        "steady_vx_last5s": round(steady, 4),
        "track_ratio": round(mean_vx / VX, 4),
        "root_z_mean": round(float(np.mean(zs)), 4),
        "tilt_max_deg": round(float(np.max(tilts)), 3),
        "fell": bool(float(np.max(tilts)) > 60.0),
        "mapping_gate_mean_vx_ge_0p05": bool(mean_vx >= 0.05),
        "final_displacement_m": round(dx, 3),
    }
    return res


def sha_of(p):
    import hashlib
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def main():
    out = []
    for onnx in sys.argv[2:]:
        for tag, yaw0, jit in SEEDS:
            r = run(onnx, tag, yaw0, jit)
            out.append(r)
            print(json.dumps(r), flush=True)
    p = os.path.join(OUTDIR, "flat_walk.json")
    with open(p, "w") as fh:
        json.dump({"mode": MODE, "rows": out}, fh, indent=2)
    print("WROTE", p)
    bad = [r for r in out if not r["mapping_gate_mean_vx_ge_0p05"]]
    print("MAPPING_GATE", "FAIL" if bad else "PASS")
    for r in out:
        print(f"  {os.path.basename(os.path.dirname(r['onnx'])):28s} {r['seed_tag']} "
              f"mean_vx={r['mean_vx']:.3f} steady={r['steady_vx_last5s']:.3f} "
              f"track={r['track_ratio']:.3f} z={r['root_z_mean']:.3f} "
              f"tilt={r['tilt_max_deg']:.2f} fell={r['fell']}")
    print("FLAT_WALK_DONE")


if __name__ == "__main__":
    main()
