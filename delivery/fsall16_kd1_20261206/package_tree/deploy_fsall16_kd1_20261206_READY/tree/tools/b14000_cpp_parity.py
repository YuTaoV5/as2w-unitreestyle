#!/usr/bin/env python3
"""AS2W V6.6 (B14000) C++ replay <-> delivered sensor tape parity.

Feeds the delivered replay/tapes/sensor_model_14000_*.npz through the C++
controller (as2w_b14000_replay) and compares, frame by frame:

  * the 53-dim observation the C++ controller actually fed the model
  * the 16-axis target chain (leg position / wheel speed; the front wheels
    are masked to 0 by the V6.6 contract, inside the C++ wrapper)

Both are compared in the DELIVERED (policy) axis order; the deploy.yaml order is
by-type, so the fixture is converted by name and the targets are mapped back.

The tape was recorded with a different ONNX Runtime build, so the seeded mode
(the tape's own recorded previous_action is injected every frame) is the gate:
it isolates our observation construction and action wrapper (INCLUDING the
front-wheel mask) from the ~6e-6 per-frame ONNX numeric difference. A closed
run (our own recursive history) is reported for information only.

Usage:
  python3 b14000_cpp_parity.py --exe <as2w_b14000_replay> \
      --yaml models/b14000/deploy.yaml --package <delivery dir> \
      [--tol-obs 1e-6] [--tol-target 1e-4] [--report out.json]
"""
import argparse
import json
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

LEGS = ("FR", "FL", "RR", "RL")
POLICY_ORDER = [f"{l}_{j}" for l in LEGS for j in ("hip", "thigh", "calf")] + \
               [f"{l}_foot" for l in LEGS]
BY_TYPE = ["FL_hip", "FR_hip", "RL_hip", "RR_hip",
           "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
           "FL_calf", "FR_calf", "RL_calf", "RR_calf",
           "FL_foot", "FR_foot", "RL_foot", "RR_foot"]
# policy index -> config index
P2C = [BY_TYPE.index(n) for n in POLICY_ORDER]


def make_fixture(tape_path, out_path, seeded):
    d = np.load(tape_path, allow_pickle=False)
    n = d["q"].shape[0]
    rows = []
    for t in range(n):
        q = np.empty(16)
        dq = np.empty(16)
        q[P2C] = d["q"][t]
        dq[P2C] = d["dq"][t]
        prev = d["previous_action"][t] if seeded else np.zeros(16)
        fields = [0, t, 1 if seeded else 0]
        fields += list(d["orientation_wxyz"][t])
        fields += list(d["gyro_body_rad_s"][t])
        fields += list(q) + list(dq) + [0.0, 0.0, 0.0] + list(prev)
        rows.append(f"{fields[0]} {fields[1]} {fields[2]} " +
                    " ".join(repr(float(x)) for x in fields[3:]))
    Path(out_path).write_text("\n".join(rows) + "\n")
    return d


def run_replay(exe, yaml, fixture):
    res = subprocess.run([exe, yaml, fixture], capture_output=True, text=True)
    if res.returncode != 0:
        print(res.stderr[-2000:])
        raise SystemExit(f"replay failed rc={res.returncode}")
    obs, tgt = {}, {}
    for line in res.stdout.splitlines():
        p = line.split(",")
        if p[0] == "B14000_OBS":
            obs[int(p[2])] = np.array([float(x) for x in p[3:]])
        elif p[0] == "B14000_TARGET":
            tgt[int(p[2])] = np.array([float(x) for x in p[3:]])
    return obs, tgt


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True)
    ap.add_argument("--yaml", required=True)
    ap.add_argument("--package", required=True)
    ap.add_argument("--tol-obs", type=float, default=1e-6)
    ap.add_argument("--tol-target", type=float, default=1e-4)
    ap.add_argument("--report", default="")
    args = ap.parse_args()

    pkg = Path(args.package)
    out = {}
    ok = True
    for tag in ("nominal", "vx+", "vx-"):
        tape = pkg / "replay/tapes" / f"sensor_model_14000_{tag}.npz"
        with tempfile.TemporaryDirectory() as td:
            fx = Path(td) / "fixture.txt"
            d = make_fixture(tape, fx, seeded=True)
            obs, tgt = run_replay(args.exe, args.yaml, fx)
        n = d["q"].shape[0]
        e_obs = e_tgt = 0.0
        w_obs = w_tgt = -1
        for t in range(n):
            e = float(np.abs(obs[t] - d["observation"][t]).max())
            if e > e_obs:
                e_obs, w_obs = e, t
            # C++ targets are in config order -> map back to policy order
            leg = np.array([tgt[t][16 + P2C[p]] for p in range(12)])
            whe = np.array([tgt[t][28 + (P2C[12 + k] - 12)] for k in range(4)])
            got = np.concatenate((leg, whe))
            e = float(np.abs(got - d["targets"][t]).max())
            if e > e_tgt:
                e_tgt, w_tgt = e, t
        # front-wheel mask invariant: the C++ front-wheel targets (policy
        # order 12/13 = FR/FL foot) must be exactly zero on every frame.
        front_max = max(float(np.abs(np.array(
            [tgt[t][28 + (P2C[12 + k] - 12)] for k in range(2)])).max())
            for t in range(n))
        # closed run (information only)
        with tempfile.TemporaryDirectory() as td:
            fx = Path(td) / "fixture.txt"
            make_fixture(tape, fx, seeded=False)
            obs_c, tgt_c = run_replay(args.exe, args.yaml, fx)
        c_obs = max(float(np.abs(obs_c[t] - d["observation"][t]).max()) for t in range(n))
        out[tag] = dict(frames=n, obs=e_obs, obs_frame=w_obs,
                        target=e_tgt, target_frame=w_tgt, closed_obs=c_obs,
                        front_wheel_target_abs_max=front_max)
        print(f"[{tag}] frames={n} obs={e_obs:.3e} (frame {w_obs}) "
              f"target={e_tgt:.3e} (frame {w_tgt}) front_mask_max={front_max:.1e} "
              f"closed_obs={c_obs:.3e}")
        if e_obs > args.tol_obs or e_tgt > args.tol_target or front_max != 0.0:
            ok = False
    verdict = "PASS" if ok else "FAIL"
    print(f"B14000_CPP_PARITY_{verdict} obs_tol={args.tol_obs} "
          f"target_tol={args.tol_target} front_mask=strict_zero")
    if args.report:
        Path(args.report).write_text(json.dumps(dict(verdict=verdict, rows=out), indent=2))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
