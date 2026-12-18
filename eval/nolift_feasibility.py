#!/usr/bin/env python3
"""Physical feasibility of the "no-lift" manoeuvres (wheel differential + leg shift).

The no-lift continuation froze, so before spending more RL time: can this robot
actually turn and translate with all four wheels on the ground, at the deployment
wheel contract (kp0/kd1, +-15 Nm effort) and the training friction?

Four open-loop manoeuvres, same strict MuJoCo asset, legs held at the official stance:

  diff_inplace : left wheels +6 rad/s, right -6 rad/s  (skid-steer in place)
  diff_roll    : all +5 rad/s, then right dropped to +3 (differential while rolling)
  leg_shift    : wheels held at 0 rad/s, all hips ramped -0.15 -> +0.15 rad (挪腿)
  leg_shift_y  : same but hips ramped asymmetrically to push the body sideways

Reports yaw rate, lateral/forward body speed, wheel lateral scrub and tilt, at two
friction levels (mu 0.55 = the eval default, mu 1.0 = the training material).

usage: MUJOCO_GL=egl python nolift_feasibility.py --out <dir>
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

EVAL7 = "/home/robot/as2w-flatstep-kd1-orig-20261209/eval/evalmj57"
sys.path.insert(0, EVAL7)

import mujoco as mj  # noqa: E402

import multicap_eval_mj as M  # noqa: E402
from mj_strict import ACTION_ORDER, StrictMujoco, WHEELS  # noqa: E402

POLICY_DT = 0.02
DECIM = 4
LEGS = ["FL", "FR", "RL", "RR"]


def run(mu, kind, seconds=3.0, tmpdir="/tmp"):
    scene = M.build_flat(mu, os.path.join(tmpdir, f"feas_{mu}_{kind}.xml"))
    sim = StrictMujoco(scene, None, order=ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    mj.mj_forward(sim.model, sim.data)

    q0 = np.asarray(sim.default, dtype=np.float64)  # official stance in ACTION_ORDER
    aid = {n: sim.aid[n] for n in ACTION_ORDER}
    wheel_bid = [mj.mj_name2id(sim.model, mj.mjtObj.mjOBJ_BODY, w) for w in WHEELS]
    n = int(round(seconds / POLICY_DT))
    yaws, vz, vlat, vfwd, tilt = [], [], [], [], []
    yaw0 = None

    for k in range(n):
        t = k * POLICY_DT
        ctrl = q0.copy()  # legs: position target (default stance)
        ramp = min(1.0, t / 0.6)  # 0.6 s ramp, no step inputs

        if kind == "diff_inplace":
            s = 6.0 * ramp
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [s, -s, s, -s]
        elif kind == "diff_roll":
            base = 5.0 * ramp
            right = 5.0 - 2.0 * ramp
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [base, right, base, right]
        elif kind == "diff_inplace_slow":
            s = 2.0 * ramp
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [s, -s, s, -s]
        elif kind == "diff_roll_strong":
            base = 10.0 * ramp
            right = 1.0 * ramp
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [base, right, base, right]
        elif kind == "roll_1_0":
            # slow roll 1 rad/s = 0.086 m/s, no differential
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [1.0 * ramp, 1.0 * ramp, 1.0 * ramp, 1.0 * ramp]
        elif kind == "roll_2_diff_0p5":
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [2.0 * ramp, 1.5 * ramp, 2.0 * ramp, 1.5 * ramp]
        elif kind == "roll_2_diff_1p5":
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [2.5 * ramp, 1.0 * ramp, 2.5 * ramp, 1.0 * ramp]
        elif kind == "roll_3_diff_2p5":
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [3.5 * ramp, 1.0 * ramp, 3.5 * ramp, 1.0 * ramp]
        elif kind == "inplace_vslow":
            s_ = 0.4 * min(1.0, t / 2.5)   # 2.5 s ramp to +-0.4 rad/s
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [s_, -s_, s_, -s_]
        elif kind == "leg_shift":
            # all hips sweep -0.15 -> +0.15 rad about the official stance
            delta = -0.15 + 0.30 * ramp
            for leg in LEGS:
                ctrl[ACTION_ORDER.index(f"{leg}_hip")] = q0[ACTION_ORDER.index(f"{leg}_hip")] + delta
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [0.0, 0.0, 0.0, 0.0]
        elif kind == "leg_shift_y":
            # left legs extend outward, right legs retract: push the body to +y
            for leg in LEGS:
                i = ACTION_ORDER.index(f"{leg}_hip")
                sgn = -1.0 if leg in ("FL", "RL") else 1.0
                ctrl[i] = q0[i] + sgn * 0.25 * ramp
            ctrl[[ACTION_ORDER.index(w) for w in WHEELS]] = [0.0, 0.0, 0.0, 0.0]
        else:
            raise ValueError(kind)

        for i, nm in enumerate(ACTION_ORDER):
            sim.data.ctrl[aid[nm]] = ctrl[i]
        sim.step(DECIM)
        y = M.yaw_of(sim.data.qpos)
        if yaw0 is None:
            yaw0 = y
        yaws.append(math.atan2(math.sin(y - yaw0), math.cos(y - yaw0)))
        vz.append(float(sim.data.qpos[2]))
        c, s_ = math.cos(y), math.sin(y)
        v = sim.data.qvel
        vfwd.append(float(c * v[0] + s_ * v[1]))
        vlat.append(float(-s_ * v[0] + c * v[1]))
        tilt.append(sim.tilt_deg())

    # lateral scrub of the wheel links in the body frame
    lat = []
    for b in wheel_bid:
        res = np.zeros(6)
        mj.mj_objectVelocity(sim.model, sim.data, mj.mjtObj.mjOBJ_BODY, b, res, 0)
        y = M.yaw_of(sim.data.qpos)
        lat.append(abs(-math.sin(y) * res[3] + math.cos(y) * res[4]))

    yaw_end = yaws[-1]
    return {
        "mu": mu,
        "kind": kind,
        "yaw_rate_rad_s": round(yaw_end / seconds, 4),
        "yaw_total_deg": round(math.degrees(yaw_end), 2),
        "mean_vfwd": round(float(np.mean(vfwd[n // 2:])), 4),
        "mean_vlat": round(float(np.mean(vlat[n // 2:])), 4),
        "disp_lat_m": round(float(np.mean(vlat[n // 2:])) * seconds / 2, 4),
        "root_z_end": round(float(vz[-1]), 4),
        "tilt_max_deg": round(float(np.max(tilt)), 2),
        "fell": bool(np.max(tilt) > 60.0),
        "wheel_lat_scrub_end": round(float(np.mean(lat)), 4),
    }


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/home/robot/as2w-quiet-flat-20261210/eval/audit")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    (out / "_feas").mkdir(parents=True, exist_ok=True)
    os.chdir(EVAL7)

    rows = []
    for mu in (0.55, 1.0):
        for kind in ("roll_1_0", "roll_2_diff_0p5", "roll_2_diff_1p5", "roll_3_diff_2p5",
                     "inplace_vslow", "leg_shift", "leg_shift_y"):
            r = run(mu, kind, tmpdir=str(out / "_feas"))
            rows.append(r)
            print(f"mu={mu:<5} {kind:<13} yaw_rate={r['yaw_rate_rad_s']:+.3f} "
                  f"v_fwd={r['mean_vfwd']:+.3f} v_lat={r['mean_vlat']:+.3f} "
                  f"tilt={r['tilt_max_deg']:.1f} fall={r['fell']} "
                  f"lat_scrub={r['wheel_lat_scrub_end']:.3f}", flush=True)

    (out / "nolift_feasibility.json").write_text(json.dumps(rows, indent=2))
    print(json.dumps(rows, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
