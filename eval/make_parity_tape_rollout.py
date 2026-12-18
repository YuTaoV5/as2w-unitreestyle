#!/usr/bin/env python3
"""Build a C++ parity tape that covers the *commanded* envelope, not just standstill.

The delivered ``parity_tape.csv`` is 60 frames of a zero-command stand.  That validates
the implementation path but not the commands the deployment will actually use, so this
script records a MuJoCo rollout of the shipped weight through the envelope
(forward / combo / lateral / turn / stand), emits the same CSV layout the C++ replay
tool expects, and thereby lets ``as2w_fsall16_kd1_replay`` check obs assembly, inference
and target computation on moving frames.

The observation columns are built with the **deployment contract** (mj_strict.frame), not
by replicating the C++ code, so the obs check is an independent cross-check rather than
a tautology.

usage: MUJOCO_GL=egl python make_parity_tape_rollout.py <policy.onnx> <out.csv>
"""

from __future__ import annotations

import csv
import math
import os
import sys

import numpy as np

EVAL7 = "/home/robot/as2w-flatstep-kd1-orig-20261209/eval/evalmj57"
sys.path.insert(0, EVAL7)
os.chdir(EVAL7)

import mujoco as mj  # noqa: E402

import multicap_eval_mj as M  # noqa: E402
from mj_strict import ACTION_ORDER, StrictMujoco  # noqa: E402

SEGMENTS = [
    ("fwd08", (0.8, 0.0, 0.0), 2.0),
    ("combo", (0.4, 0.2, 0.3), 2.0),
    ("lat045", (0.0, 0.45, 0.0), 2.0),
    ("turn08", (0.0, 0.0, 0.8), 2.0),
    ("stand", (0.0, 0.0, 0.0), 1.0),
]
SAMPLE_EVERY = 2
POLICY_DT = 0.02


def main() -> int:
    onnx, out = sys.argv[1], sys.argv[2]
    scene = M.build_flat(0.55, "/tmp/parity_rollout.xml")
    sim = StrictMujoco(scene, onnx, order=ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    mj.mj_forward(sim.model, sim.data)
    sim.reset_history()
    sim.last_action[:] = 0.0

    hdr = (["scen"] + [f"q{i}" for i in range(16)] + [f"dq{i}" for i in range(16)]
           + ["gx", "gy", "gz", "qw", "qx", "qy", "qz", "vx", "vy", "wz"]
           + [f"ref_obs{i}" for i in range(57)]
           + [f"ref_action{i}" for i in range(16)]
           + [f"clean_action{i}" for i in range(16)])
    rows = []
    for name, cmd, secs in SEGMENTS:
        n = int(round(secs / POLICY_DT))
        for k in range(n):
            q = sim.get_q()
            dq = sim.get_dq()
            # The tape's gx,gy,gz columns are the IMU **gyro** (body frame), not the
            # projected gravity: the controller derives gravity from the quaternion.
            # MuJoCo's free-joint qvel[3:6] is already body-local angular velocity.
            g = sim.data.qvel[3:6].copy()
            quat = sim.data.qpos[3:7]
            obs = sim.frame(tuple(cmd))
            a = sim.sess.run(None, {sim.inp: obs[None]})[0][0].astype(float)
            if k % SAMPLE_EVERY == 0:
                rows.append([name]
                            + [repr(float(x)) for x in q]
                            + [repr(float(x)) for x in dq]
                            + [repr(float(x)) for x in g]
                            + [repr(float(x)) for x in quat]
                            + [repr(float(cmd[0])), repr(float(cmd[1])), repr(float(cmd[2]))]
                            + [repr(float(x)) for x in obs]
                            + [repr(float(x)) for x in a]
                            + [repr(float(x)) for x in a])
            # step with the deployment action path
            sim.apply(a)
            sim.step(4)

    with open(out, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(hdr)
        w.writerows(rows)
    print(f"frames={len(rows)} segments={len(SEGMENTS)} -> {out}")
    print("ROLLOUT_TAPE_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
