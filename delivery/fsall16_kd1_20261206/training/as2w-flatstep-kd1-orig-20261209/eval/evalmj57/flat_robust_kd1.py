"""kd1 flat base robustness: friction sweep at cmd vx=0.5 and a zero-command hold.

Machine P3, MuJoCo 3.2.3 CPU. Contract: kd1 deploy contract via the [d16] patched
runner (see mj_strict.py / mj_strict_flatstep.py SHAs in the output JSON).

The primary flat-walk gate (lead) is cmd vx=0.5 x 10 s at mu 0.55 -> mean_vx >= 0.05
(flat_walk_kd1.py).  This script adds secondary evidence only:
  * mu 0.55 / 0.73 (training DR mean ~0.73) / 0.90 at cmd 0.5 m/s
  * zero command, mu 0.73, 10 s -> stand still: |mean drift| and tilt

usage: python flat_robust_kd1.py <mode 57|342> <onnx>
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mujoco as mj
import numpy as np

import multicap_eval_mj as M

MODE = sys.argv[1]
ONNX = sys.argv[2]
OUTDIR = "/tmp/flat_robust_kd1_%s_%d" % (MODE, os.getpid())
os.makedirs(OUTDIR, exist_ok=True)
POLICY_DT = 0.02
HEADING_GAIN = 0.5
HEADING_CLIP = 1.6


class ForceWheelFeedback(M.StrictMujoco):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.wheel_feedback = True


def rollout(onnx, mu, vx, duration, seed):
    path = M.build_flat(mu, os.path.join(OUTDIR, "flat_mu%02d.xml" % int(mu * 100)))
    cls = M.StrictMujoco if MODE == "57" else ForceWheelFeedback
    sim = cls(path, onnx, order=M.ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    rng = np.random.default_rng(seed)
    sim.data.qvel[6:] = rng.uniform(-0.2, 0.2, sim.model.nv - 6)
    mj.mj_forward(sim.model, sim.data)
    if hasattr(sim, "reset_history"):
        sim.reset_history()
    sim.last_action[:] = 0.0
    n = int(round(duration / POLICY_DT))
    x0, y0 = float(sim.data.qpos[0]), float(sim.data.qpos[1])
    xs, ys, zs, tilts = [], [], [], []
    for _ in range(n):
        yaw = M.yaw_of(sim.data.qpos)
        cmd = (vx, 0.0, float(np.clip(HEADING_GAIN * (0.0 - yaw), -HEADING_CLIP, HEADING_CLIP)))
        obs = sim.build_obs(cmd)
        a, _, _ = sim.act(obs, cmd)
        sim.apply(a)
        sim.step(4)
        xs.append(float(sim.data.qpos[0]))
        ys.append(float(sim.data.qpos[1]))
        zs.append(float(sim.data.qpos[2]))
        g = sim._projected_gravity()
        tilts.append(float(np.degrees(np.arccos(np.clip(-g[2], -1.0, 1.0)))))
    xs, zs, tilts = np.array(xs), np.array(zs), np.array(tilts)
    half = len(xs) // 2
    return {
        "mode": MODE, "seed": seed, "mu": mu, "cmd_vx": vx, "duration_s": duration,
        "x_end": round(float(xs[-1]), 3), "y_drift": round(float(ys[-1] - y0), 3),
        "mean_vx": round(float((xs[-1] - x0) / (len(xs) * POLICY_DT)), 4),
        "steady_vx_last5s": round(float((xs[-1] - xs[half]) / ((len(xs) - half) * POLICY_DT)), 4),
        "track_ratio": round(float((xs[-1] - x0) / (len(xs) * POLICY_DT) / vx), 4) if vx else None,
        "root_z_mean": round(float(np.mean(zs)), 4),
        "tilt_max_deg": round(float(np.max(tilts)), 3),
        "fell": bool(float(np.max(tilts)) > 60.0),
    }


def main():
    rows = []
    for mu in (0.55, 0.73, 0.90):
        for seed in (0, 1):
            r = rollout(ONNX, mu, 0.5, 10.0, seed)
            rows.append(r)
            print(json.dumps(r), flush=True)
    for seed in (0, 1):
        r = rollout(ONNX, 0.73, 0.0, 10.0, seed)
        rows.append(r)
        print(json.dumps(r), flush=True)
    p = os.path.join(OUTDIR, "flat_robust.json")
    with open(p, "w") as fh:
        json.dump({"rows": rows}, fh, indent=2)
    print("WROTE", p)
    print("ROBUST_DONE")


if __name__ == "__main__":
    main()
