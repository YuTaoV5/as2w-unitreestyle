#!/usr/bin/env python3
"""C++ AS2W V7.5-24000 replay <-> delivered MuJoCo/PhysX sensor-tape parity.

2026-11-30 weights-only revision over B14000. The V7.5 package does not ship the
old replay/tapes/sensor_model_14000_*.npz; it ships the closed-loop evidence
tapes simulation/evidence/onnx_portable*/{nominal,vx+,vx-}.npz. This script
feeds each tape through as2w_b14000_replay in SEEDED mode (the tape's own
previous_action is injected every frame) and checks:

  * obs53 the C++ controller fed the model          (vs tape['obs'])
  * leg q targets and wheel dq targets              (vs tape['target'])
  * the front-wheel mask invariant (policy 12/13)   (must be exactly 0)

Usage:
  python3 tools/b14000_v75_cpp_parity.py --exe <as2w_b14000_replay> \
      --yaml models/b14000/deploy.yaml \
      --tapes /tmp/.../rise_nominal.npz /tmp/.../rise_vxplus.npz ... \
      [--tol-obs 1e-4] [--tol-target 1e-4] [--report out.json]
"""
import argparse
import json
import subprocess
import tempfile
from pathlib import Path

import numpy as np

POLICY_ORDER = [f"{l}_{j}" for l in ("FR", "FL", "RR", "RL")
                for j in ("hip", "thigh", "calf")] + \
               [f"{l}_foot" for l in ("FR", "FL", "RR", "RL")]
BY_TYPE = ["FL_hip", "FR_hip", "RL_hip", "RR_hip",
           "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
           "FL_calf", "FR_calf", "RL_calf", "RR_calf",
           "FL_foot", "FR_foot", "RL_foot", "RR_foot"]
P2C = [BY_TYPE.index(n) for n in POLICY_ORDER]   # policy -> config


def make_fixture(tape, out_path):
    n = tape["q"].shape[0]
    with open(out_path, "w", encoding="utf-8") as f:
        for t in range(n):
            q = np.empty(16)
            dq = np.empty(16)
            q[P2C] = tape["q"][t]
            dq[P2C] = tape["dq"][t]
            fields = [0, t, 1]
            fields += list(tape["orientation_wxyz"][t])
            fields += list(tape["gyro_body_rad_s"][t])
            fields += list(q) + list(dq)
            fields += list(tape["command"][t])
            fields += list(tape["previous_action"][t])
            f.write(f"0 {t} 1 " +
                    " ".join(repr(float(x)) for x in fields[3:]) + "\n")


def run_replay(exe, yaml, fixture):
    res = subprocess.run([exe, yaml, fixture], capture_output=True, text=True)
    if res.returncode != 0:
        raise SystemExit(f"replay failed rc={res.returncode}\n{res.stderr[-2000:]}")
    obs, tgt = {}, {}
    for line in res.stdout.splitlines():
        p = line.split(",")
        if p[0] == "B14000_OBS":
            obs[int(p[2])] = np.array([float(x) for x in p[3:]])
        elif p[0] == "B14000_TARGET":
            tgt[int(p[2])] = np.array([float(x) for x in p[3:]])
    return obs, tgt


def check(exe, yaml, tape_path, tol_obs, tol_target):
    tape = np.load(tape_path, allow_pickle=False)
    n = tape["q"].shape[0]
    with tempfile.TemporaryDirectory() as td:
        fx = Path(td) / "fixture.txt"
        make_fixture(tape, fx)
        obs, tgt = run_replay(exe, yaml, fx)
    e_obs = e_tgt = 0.0
    f_obs = f_tgt = -1
    front_max = 0.0
    for t in range(n):
        e = float(np.abs(obs[t] - tape["obs"][t]).max())
        if e > e_obs:
            e_obs, f_obs = e, t
        leg = np.array([tgt[t][16 + P2C[p]] for p in range(12)])
        whe = np.array([tgt[t][28 + (P2C[12 + k] - 12)] for k in range(4)])
        got = np.concatenate((leg, whe))
        e = float(np.abs(got - tape["target"][t]).max())
        if e > e_tgt:
            e_tgt, f_tgt = e, t
        front_max = max(front_max, float(np.abs(whe[:2]).max()))
    return dict(frames=n, obs=e_obs, obs_frame=f_obs, target=e_tgt,
                target_frame=f_tgt, front_wheel_target_abs_max=front_max,
                obs_pass=e_obs <= tol_obs, target_pass=e_tgt <= tol_target,
                front_mask_pass=front_max == 0.0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True)
    ap.add_argument("--yaml", required=True)
    ap.add_argument("--tapes", nargs="+", required=True)
    ap.add_argument("--tol-obs", type=float, default=1e-4)
    ap.add_argument("--tol-target", type=float, default=1e-4)
    ap.add_argument("--report", default="")
    args = ap.parse_args()

    rows = {}
    ok = True
    for tape in args.tapes:
        name = Path(tape).stem
        r = check(args.exe, args.yaml, tape, args.tol_obs, args.tol_target)
        rows[name] = r
        ok = ok and r["obs_pass"] and r["target_pass"] and r["front_mask_pass"]
        print(f"[{name}] frames={r['frames']} "
              f"obs={r['obs']:.3e} (frame {r['obs_frame']}) "
              f"target={r['target']:.3e} (frame {r['target_frame']}) "
              f"front_mask_max={r['front_wheel_target_abs_max']:.1e}")
    verdict = "PASS" if ok else "FAIL"
    print(f"B14000_V75_CPP_PARITY_{verdict} obs_tol={args.tol_obs} "
          f"target_tol={args.tol_target} front_mask=strict_zero")
    if args.report:
        Path(args.report).write_text(json.dumps(dict(verdict=verdict, rows=rows),
                                                indent=2))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
