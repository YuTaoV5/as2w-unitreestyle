#!/usr/bin/env python3
"""Can the robot translate sideways at 0.1-0.2 m/s with all four wheels down?

Motivation: every quiet lane has a lateral dead zone -- commands below ~0.2 m/s
produce 0.00 m/s of motion (report Sec. 13.3 / 14.5 / 16.3).  The policy's only learned
lateral mechanism is lift-and-plant, which the acoustic objective makes expensive, so
below some command it prefers to stand.  The question this script answers is whether a
*slow skid* (wheels loaded, legs pushing the body sideways) is physically available and
acoustically cheaper -- i.e. whether the dead zone is worth attacking in training at all.

Method (open loop, no policy): hold the legs at the official stance targets, brake the
wheels with the deployment velocity servo (target 0 rad/s), then apply a ramped lateral
force to the base and measure
  * the body's lateral speed vs applied force (is 0.1-0.2 m/s reachable? at what force?),
  * the joint torques needed, converted through the same motor channel as the acoustic
    model (mean_j[(tau/30)^2 + 0.30*(dq/10)^2 + 0.50*(dtau/2)^2]).

The acoustic numbers are then comparable with the measured stepping gait (the evaluation
side reports motor ~0.33 for lateral 0.4 on the quiet/acoustic policies).

usage: MUJOCO_GL=egl python slow_lateral_feasibility.py --out <dir>
"""

from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path

import numpy as np

EVAL7 = "/home/robot/as2w-flatstep-kd1-orig-20261209/eval/evalmj57"
sys.path.insert(0, EVAL7)
os.chdir(EVAL7)

import mujoco as mj  # noqa: E402

import multicap_eval_mj as M  # noqa: E402
from mj_strict import ACTION_ORDER, StrictMujoco, WHEELS  # noqa: E402

POLICY_DT = 0.02
DECIM = 4
TAU_REF, DQ_REF, DTAU_REF = 30.0, 10.0, 2.0
W_SPEED, W_RIPPLE = 0.30, 0.50
BASE_BODY = "base_link"


def run(force_n: float, mu: float, seconds: float = 3.0, tmpdir: str = "/tmp"):
    scene = M.build_flat(mu, os.path.join(tmpdir, f"lat_{force_n:.0f}.xml"))
    sim = StrictMujoco(scene, None, order=ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    # wheels braked: velocity target 0 through the deployment servo
    for w in WHEELS:
        sim.data.ctrl[sim.aid[w]] = 0.0
    for n in ACTION_ORDER:
        if n not in WHEELS:
            sim.data.ctrl[sim.aid[n]] = float(sim.default[ACTION_ORDER.index(n)])
    mj.mj_forward(sim.model, sim.data)

    bid = mj.mj_name2id(sim.model, mj.mjtObj.mjOBJ_BODY, BASE_BODY)
    aid = [sim.aid[n] for n in ACTION_ORDER]
    n_steps = int(round(seconds / POLICY_DT))
    prev_tau = None
    vlat, torques, motor = [], [], []
    for k in range(n_steps):
        ramp = min(1.0, (k * POLICY_DT) / 1.0)  # 1 s ramp
        sim.data.xfrc_applied[bid, 1] = force_n * ramp  # +y force on the base
        for w in WHEELS:
            sim.data.ctrl[sim.aid[w]] = 0.0
        sim.step(DECIM)
        tau = np.array([sim.data.actuator_force[i] for i in aid])
        dq = sim.get_dq()
        dtau = np.zeros_like(tau) if prev_tau is None else tau - prev_tau
        prev_tau = tau.copy()
        motor.append(float(np.mean((tau / TAU_REF) ** 2 + W_SPEED * (dq / DQ_REF) ** 2
                                   + W_RIPPLE * (dtau / DTAU_REF) ** 2)))
        vlat.append(float(sim.data.qvel[1]))
        torques.append(tau.copy())
    warm = int(1.0 / POLICY_DT)
    return dict(
        force_n=force_n,
        mu=mu,
        vlat_mean=float(np.mean(vlat[warm:])),
        vlat_max=float(np.max(np.abs(vlat))),
        motor=float(np.mean(motor[warm:])),
        tau_max=float(np.max(np.abs(np.array(torques[warm:])))),
        tilt_max=float(np.max([sim.tilt_deg()])),
        drift_y=float(sim.data.qpos[1]),
    )


def main() -> int:
    out = Path(sys.argv[sys.argv.index("--out") + 1] if "--out" in sys.argv else
               "/home/robot/as2w-quiet-flat-20261210/eval/slow_lateral").resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "_scenes").mkdir(parents=True, exist_ok=True)

    rows = []
    for mu in (0.55,):
        for f in (20, 25, 30, 35, 40, 45, 50):
            r = run(f, mu, tmpdir=str(out / "_scenes"))
            rows.append(r)
            print(f"mu={mu} F={f:3d} N -> v_lat={r['vlat_mean']:+.3f} m/s "
                  f"motor={r['motor']:.4f} tau_max={r['tau_max']:.1f} Nm "
                  f"drift={r['drift_y']:+.3f} m tilt={r['tilt_max']:.1f} deg", flush=True)
    (out / "slow_lateral_feasibility.json").write_text(json.dumps(rows, indent=2))
    print("WRITTEN", out / "slow_lateral_feasibility.json")
    print("SLOW_LATERAL_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
