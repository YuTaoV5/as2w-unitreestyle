#!/usr/bin/env python3
"""Acceptance: the same three-channel acoustic model, evaluated in MuJoCo.

``patch/acoustic.py`` is the training side; this script re-implements the identical
formulas on the strict MuJoCo asset so the optimised quantity and the accepted
quantity are one and the same number:

    motor  = mean_j [ (tau_j/30)^2 + 0.30*(dq_j/10)^2 + 0.50*(dtau_j/2)^2 ]
    contact= sum_i max(F_i - 63.8, 0)^2 / 150^2
    self   = sum_non-wheel-bodies |F|^2 / 150^2
    P_ac   = 0.30*motor + 1.00*contact + 2.00*self          [au]

and reports ``10*log10(P_ac / P_ac(reference))`` — the only dB statement the model
supports.  Absolute SPL is NOT claimed: the coefficients are assumptions pending a
sound-level-meter calibration.

usage: MUJOCO_GL=egl python acoustic_eval.py --onnx tag=path [--onnx ...] --out dir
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
os.chdir(EVAL7)

import mujoco as mj  # noqa: E402

import multicap_eval_mj as M  # noqa: E402
from mj_strict import ACTION_ORDER, StrictMujoco, WHEELS  # noqa: E402

# must match patch/acoustic.py
TAU_REF, DQ_REF, DTAU_REF = 30.0, 10.0, 2.0
W_SPEED, W_RIPPLE = 0.30, 0.50
F_STATIC, F_REF = 63.8, 150.0
AC_W = {"motor": 0.30, "contact": 1.00, "self_collision": 2.00}
#: v3 adds the floor as a load-variation radiator (see patch/acoustic.py::floor_load_variation)
W_FLOOR = 1.00
POLICY_DT = 0.02
DECIM = 4
LEGS = ["FL", "FR", "RL", "RR"]

SCENARIOS = [
    ("stand", (0.0, 0.0, 0.0), 6.0),
    ("fwd_0.3", (0.3, 0.0, 0.0), 8.0),
    ("fwd_0.8", (0.8, 0.0, 0.0), 8.0),
    ("turn_0.5", (0.0, 0.0, 0.5), 8.0),
    ("lateral_0.4", (0.0, 0.4, 0.0), 8.0),
    ("combo", (0.4, 0.2, 0.3), 8.0),
]


def wheel_and_self_forces(model, data):
    """(4,) normal force per wheel on the floor, and the self-collision force sum."""
    fz = np.zeros(4)
    self_f = 0.0
    for i in range(data.ncon):
        con = data.contact[i]
        n1 = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, con.geom1) or ""
        n2 = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, con.geom2) or ""
        res = np.zeros(6)
        mj.mj_contactForce(model, data, i, res)
        fn = abs(float(res[0]))
        if n1 == "floor" or n2 == "floor":
            other = n2 if n1 == "floor" else n1
            for k, leg in enumerate(LEGS):
                if other.startswith(f"{leg}_foot"):
                    fz[k] += fn
                    break
        else:
            # robot-robot contact (no floor involved) = link collision
            self_f += fn
    return fz, self_f


WHEEL_KD = None  # set from the CLI; None keeps whatever the runner configured


def _force_wheel_kd(sim, kd: float) -> None:
    """Set the wheel velocity-servo damping explicitly.

    The strict runner *intends* to rewrite the MJCF's native kv=2.0 to the deployment
    contract 1.0, but its detection branch does not fire on this asset (measured: the
    actuator keeps gainprm[0]=2.0), and when it does fire it writes biasprm[1] (the
    position coefficient) instead of biasprm[2] (the velocity coefficient).  So the
    damping is set here explicitly from the model, which is also what makes the kd sweep
    honest: gainprm[0] = kd, biasprm[2] = -kd.
    """
    for w in WHEELS:
        aid = mj.mj_name2id(sim.model, mj.mjtObj.mjOBJ_ACTUATOR, "a_" + w)
        if aid < 0:
            continue
        sim.model.actuator_gainprm[aid, 0] = float(kd)
        sim.model.actuator_biasprm[aid, 2] = -float(kd)


def rollout(onnx, cmd, duration, seed=0, mu=0.55, tmpdir="/tmp/ac"):
    scene = M.build_flat(mu, os.path.join(tmpdir, f"ac_{seed}.xml"))
    sim = StrictMujoco(scene, onnx, order=ACTION_ORDER, servo=True)
    if WHEEL_KD is not None:
        _force_wheel_kd(sim, WHEEL_KD)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    mj.mj_forward(sim.model, sim.data)
    sim.reset_history()
    sim.last_action[:] = 0.0

    aid = [sim.aid[n] for n in ACTION_ORDER]
    n = int(round(duration / POLICY_DT))
    prev_tau = None
    contact_prev = np.zeros(4, dtype=bool)
    win_left = np.zeros(4)
    peak = np.zeros(4)
    ch = {"motor": [], "contact": [], "self_collision": [], "floor": []}
    prev_fz = None
    vx_hist, vy_hist, wz_hist, tilt = [], [], [], []

    for _ in range(n):
        yaw = M.yaw_of(sim.data.qpos)
        c = list(cmd)
        if c[2] == 0.0:
            c[2] = float(np.clip(-1.0 * yaw, -0.6, 0.6))
        obs = sim.build_obs(tuple(c))
        a, _, _ = sim.act(obs, tuple(c))
        sim.apply(a)
        sim.step(DECIM)

        tau = np.array([sim.data.actuator_force[i] for i in aid])
        dq = sim.get_dq()
        if prev_tau is None:
            dtau = np.zeros_like(tau)
        else:
            dtau = tau - prev_tau
        prev_tau = tau.copy()
        motor = float(np.mean((tau / TAU_REF) ** 2 + W_SPEED * (dq / DQ_REF) ** 2
                              + W_RIPPLE * (dtau / DTAU_REF) ** 2))

        fz, self_f = wheel_and_self_forces(sim.model, sim.data)
        # impact channel: first contact of a flight phase, running peak over 3 steps
        now = fz > 1.0
        first = now & ~contact_prev
        contact_prev = now
        win_left = np.where(first, 3.0, np.maximum(win_left - 1.0, 0.0))
        peak = np.where(first, fz, np.where(win_left > 0, np.maximum(peak, fz), 0.0))
        over = np.maximum(peak - F_STATIC, 0.0) ** 2 / F_REF ** 2 / 3.0
        contact = float(np.sum(over * (win_left > 0)))
        selfc = float((self_f / F_REF) ** 2)

        if prev_fz is None:
            d_fz = np.zeros_like(fz)
        else:
            d_fz = fz - prev_fz
        prev_fz = fz.copy()
        ch["floor"].append(float(np.sum((d_fz / F_REF) ** 2)))

        ch["motor"].append(motor)
        ch["contact"].append(contact)
        ch["self_collision"].append(selfc)
        vx_hist.append(float(sim.data.qvel[0]))
        vy_hist.append(float(sim.data.qvel[1]))
        wz_hist.append(float(sim.data.qvel[5]) if sim.model.nv > 5 else 0.0)
        tilt.append(sim.tilt_deg())

    warm = int(1.0 / POLICY_DT)
    means = {k: float(np.mean(v[warm:])) for k, v in ch.items()}
    power = sum(AC_W[k] * means[k] for k in AC_W)          # v2 (for continuity)
    power_v3 = power + W_FLOOR * means["floor"]            # v3 (adds the floor channel)
    return dict(means=means, power=power, power_v3=power_v3,
                impact_frames=int(sum(1 for v in ch["contact"][warm:] if v > 1e-3)),
                self_frames=int(sum(1 for v in ch["self_collision"][warm:] if v > 1e-6)),
                mean_vx=float(np.mean(vx_hist[warm:])), mean_vy=float(np.mean(vy_hist[warm:])),
                mean_wz=float(np.mean(wz_hist[warm:])),
                tilt_p95=float(np.percentile(tilt[warm:], 95)),
                fall=bool(np.max(tilt) > 60.0))


def main() -> int:
    global SCENARIOS
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", action="append", required=True, help="tag=path")
    ap.add_argument("--out", required=True)
    ap.add_argument("--seeds", type=int, default=2)
    ap.add_argument("--wheel-kd", type=float, default=1.0,
                    help="override the wheel velocity-servo damping (deployment contract is 1.0)")
    ap.add_argument("--extra-speeds", action="store_true",
                    help="append fwd 1.0 / 1.2 scenarios (speed-envelope probe)")
    args = ap.parse_args()
    if args.extra_speeds:
        SCENARIOS = SCENARIOS + [("fwd_1.0", (1.0, 0.0, 0.0), 8.0),
                                 ("fwd_1.2", (1.2, 0.0, 0.0), 8.0)]
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / "_scenes").mkdir(parents=True, exist_ok=True)

    global WHEEL_KD
    WHEEL_KD = float(args.wheel_kd)
    print(f"[kd] wheel velocity-servo damping forced to {WHEEL_KD} (asset default 2.0)", flush=True)
    global ch_keys
    ch_keys = ("motor", "contact", "self_collision", "floor")
    pols = [(t, str(Path(p).resolve())) for t, p in (s.split("=", 1) for s in args.onnx)]
    data = {}
    for tag, onnx in pols:
        rows = []
        print(f"== {tag}", flush=True)
        for name, cmd, dur in SCENARIOS:
            acc = []
            for s in range(args.seeds):
                acc.append(rollout(onnx, cmd, dur, seed=hash((tag, name, s)) % 1000,
                                   tmpdir=str(out / "_scenes")))
            m = {k: float(np.mean([a["means"][k] for a in acc])) for k in ch_keys}
            power = sum(AC_W[k] * m[k] for k in AC_W)
            power_v3 = power + W_FLOOR * m["floor"]
            r = dict(scenario=name, cmd=list(cmd), **{f"mean_{k}": v for k, v in m.items()},
                     power=power, power_v3=power_v3,
                     impact_frames=int(np.mean([a["impact_frames"] for a in acc])),
                     self_frames=int(np.mean([a["self_frames"] for a in acc])),
                     mean_vx=float(np.mean([a["mean_vx"] for a in acc])),
                     mean_vy=float(np.mean([a["mean_vy"] for a in acc])),
                     mean_wz=float(np.mean([a["mean_wz"] for a in acc])),
                     tilt_p95=float(np.mean([a["tilt_p95"] for a in acc])),
                     fall=bool(any(a["fall"] for a in acc)))
            rows.append(r)
            print(f"  {name:<12} P={power:9.5f} (+floor {m['floor']:.5f} -> v3 {power_v3:9.5f}) "
                  f"motor={m['motor']:.5f} contact={m['contact']:.5f} self={m['self_collision']:.5f} "
                  f"vx={r['mean_vx']:+.2f} vy={r['mean_vy']:+.2f} wz={r['mean_wz']:+.2f}", flush=True)
        data[tag] = rows

    # relative dB re the first policy (conventionally the baseline)
    ref = pols[0][0]
    for tag, rows in data.items():
        for r, rr in zip(rows, data[ref]):
            r["db_re_" + ref] = round(10 * math.log10((r["power"] + 1e-9) / (rr["power"] + 1e-9)), 2)
            r["db3_re_" + ref] = round(10 * math.log10((r["power_v3"] + 1e-9) / (rr["power_v3"] + 1e-9)), 2)

    (out / "acoustic_eval.json").write_text(json.dumps({"reference": ref, "policies": data}, indent=2))

    print(f"\n{'scenario':<12}" + "".join(f"{t:>18}" for t, _ in pols))
    print(f"{'':<12}" + "".join(f"{'P_ac / dB re ' + ref:>18}" for _, _ in pols))
    for i, (name, _, _) in enumerate(SCENARIOS):
        line = f"{name:<12}"
        for tag, _ in pols:
            r = data[tag][i]
            line += f"{r['power']:9.5f} /{r['db_re_' + ref]:+6.1f}"
        print(line)
    print("ACOUSTIC_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
