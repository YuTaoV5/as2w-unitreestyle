#!/usr/bin/env python3
"""Quietness audit for the AS2-W 57-obs flat policy family (MuJoCo strict asset).

What it measures (per command scenario, identical seeds across policies):

  lift       kinematic wheel retraction (the same FK + 3 s EMA high-pass that
             ``stepping.gate_state`` uses in training), per-wheel peak per event
  impact     wheel-link downward speed on the first contact frame, and the peak
             normal force in the 60 ms after that frame
  scrub      wheel-speed step while in contact (tyre chirp proxy)
  chatter    |action step| RMS and direction-reversal rate of the action step
  safety     fall, tilt, tracking error

Why MuJoCo: reward terms say what we *ask* for; this says what the closed loop
actually does.  The strict asset/gains (legs kp55/kd2, wheels kp0/kd1) are the
deployment contract, so the numbers are the ones that matter.

usage:
  MUJOCO_GL=egl python quiet_audit.py --onnx <p.onnx> --out <dir> --tag baseline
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
WHEEL_R = 0.086
EMA_TAU = 3.0
LEGS = ["FL", "FR", "RL", "RR"]
THIGH = CALF = 0.212
Y_HIP = 0.1054
F_CONTACT = 1.0     # N, "wheel is loaded"
TD_GAP = 2          # policy steps of air required before a contact frame is a landing
TD_PEAK_STEPS = 3   # 60 ms window for the peak landing force
STATIC_N = 63.8     # N per wheel at the official stance (26 kg / 4)
TD_IMPULSE_STEPS = 5  # 100 ms window for the impact impulse (N*s)


# --------------------------------------------------------------------- FK hi-pass
def wheel_z_body(q16: np.ndarray) -> np.ndarray:
    """Wheel-centre z in the body frame from joint angles (mirror of stepping.py)."""
    q = {n: q16[i] for i, n in enumerate(ACTION_ORDER)}
    out = []
    for leg in LEGS:
        hip, thigh, calf = q[f"{leg}_hip"], q[f"{leg}_thigh"], q[f"{leg}_calf"]
        s1, c1 = math.sin(calf), math.cos(calf)
        x_c = -CALF * s1
        z_c = -CALF - CALF * c1
        z_h = -x_c * math.sin(thigh) + z_c * math.cos(thigh)
        y_h = Y_HIP if leg in ("FL", "RL") else -Y_HIP
        out.append(y_h * math.sin(hip) + z_h * math.cos(hip))
    return np.array(out, dtype=np.float64)


def _geom_leg(name: str):
    for leg in LEGS:
        if name and name.startswith(f"{leg}_foot"):
            return WHEELS.index(f"{leg}_foot")
    return None


def wheel_contacts(model, data):
    """(4,) normal force and (4,) contact flag for floor contacts on the wheels."""
    fz = np.zeros(4)
    for i in range(data.ncon):
        con = data.contact[i]
        n1 = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, con.geom1) or ""
        n2 = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, con.geom2) or ""
        if n1 == "floor":
            leg_i, other = _geom_leg(n2), n1
        elif n2 == "floor":
            leg_i, other = _geom_leg(n1), n2
        else:
            continue
        if leg_i is None or other != "floor":
            continue
        res = np.zeros(6)
        mj.mj_contactForce(model, data, i, res)
        fz[leg_i] += abs(float(res[0]))
    return fz, fz > F_CONTACT


def body_lin_vel(model, data, bid):
    res = np.zeros(6)
    mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, bid, res, 0)
    return res[3:6]


# ------------------------------------------------------------------------- rollout
def rollout(onnx, cmd, duration, yaw0, qvel_jitter, seed, mu, tmpdir):
    scene = M.build_flat(mu, os.path.join(tmpdir, f"flat_{seed}.xml"))
    sim = StrictMujoco(scene, onnx, order=ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    if qvel_jitter:
        rng = np.random.default_rng(seed)
        amp = abs(qvel_jitter)
        sim.data.qvel[6:] = rng.uniform(-amp, amp, sim.model.nv - 6)
    sim.data.qpos[3:7] = [math.cos(yaw0 / 2), 0.0, 0.0, math.sin(yaw0 / 2)]
    mj.mj_forward(sim.model, sim.data)
    sim.reset_history()
    sim.last_action[:] = 0.0

    wheel_bid = [mj.mj_name2id(sim.model, mj.mjtObj.mjOBJ_BODY, w) for w in WHEELS]
    n = int(round(duration / POLICY_DT))

    z_ema = wheel_z_body(sim.get_q()).copy()
    series = {k: [] for k in ("t", "fz", "contact", "vzw", "vxw", "vyw", "lift", "a", "dqw", "tilt", "vx_base", "vy_base", "yaw")}
    prev_action = np.zeros(16)
    prev_dq = sim.get_dq()

    for k in range(n):
        yaw = M.yaw_of(sim.data.qpos)
        yaw_of_now = yaw
        c = list(cmd)
        if c[2] == 0.0:
            c[2] = float(np.clip(-1.0 * yaw, -0.6, 0.6))
        obs = sim.build_obs(tuple(c))
        a, _, _ = sim.act(obs, tuple(c))
        sim.apply(a)
        sim.step(DECIM)

        fz, contact = wheel_contacts(sim.model, sim.data)
        vw = np.array([body_lin_vel(sim.model, sim.data, b) for b in wheel_bid])
        vzw = vw[:, 2]
        q = sim.get_q()
        dq = sim.get_dq()
        z_body = wheel_z_body(q)
        z_ema = z_ema + (z_body - z_ema) * min(1.0, POLICY_DT / EMA_TAU)
        lift = z_body - z_ema

        series["t"].append(k * POLICY_DT)
        series["fz"].append(fz)
        series["contact"].append(contact.astype(np.float32))
        series["vzw"].append(vzw)
        series["vxw"].append(vw[:, 0])
        series["vyw"].append(vw[:, 1])
        series["lift"].append(lift)
        series["a"].append(a.copy())
        series["dqw"].append(dq[[ACTION_ORDER.index(w) for w in WHEELS]].copy())
        series["tilt"].append(sim.tilt_deg())
        series["vx_base"].append(float(sim.data.qvel[0]))
        series["vy_base"].append(float(sim.data.qvel[1]))
        series["yaw"].append(float(yaw_of_now))
        prev_action = a.copy()
        prev_dq = dq.copy()

    out = {k: np.asarray(v) for k, v in series.items()}
    out["fall"] = bool(np.max(out["tilt"]) > 60.0)
    return out


# ------------------------------------------------------------------------ metrics
def q(x, p):
    return float(np.percentile(x, p)) if len(x) else 0.0


def summarize(run, tag, cmd, duration):
    contact = run["contact"].astype(bool)          # (T,4)
    fz = run["fz"]
    vzw = run["vzw"]
    lift = run["lift"]
    T, W = contact.shape
    warm = int(1.0 / POLICY_DT)

    lift_peaks, td_vz, td_fpeak, td_impulse, scrub = [], [], [], [], []
    for w in range(W):
        c = contact[:, w]
        # airborne episodes
        i = warm
        while i < T:
            if not c[i]:
                j = i
                while j < T and not c[j]:
                    j += 1
                if j - i >= 2:                      # a real lift, not a chatter blip
                    lift_peaks.append(float(lift[i:j, w].max()))
                i = j
            else:
                i += 1
        # landings
        for t in range(warm + TD_GAP, T):
            if c[t] and not contact[t - TD_GAP, w] and not contact[t - 1, w]:
                td_vz.append(float(-vzw[t, w]))
                peak = fz[t:t + TD_PEAK_STEPS, w].max() if t + 1 < T else fz[t, w]
                td_fpeak.append(float(peak))
                # impulse of the part of the contact force above the static share:
                # this is the momentum the floor has to absorb, i.e. the acoustic
                # driver of the "thud" (peak force alone misses duration).
                seg = fz[t:t + TD_IMPULSE_STEPS, w]
                td_impulse.append(float(np.sum(np.maximum(seg - STATIC_N, 0.0)) * POLICY_DT))
        # scrub: |dq step| while in contact
        dq_series = run["dqw"][:, w]
        ddq = np.abs(np.diff(dq_series))
        m = contact[1:, w] & contact[:-1, w]
        if m.any():
            scrub.append(float(np.sqrt(np.mean(ddq[m] ** 2))))

    lift_peaks = np.array(lift_peaks)
    td_vz = np.array(td_vz)
    td_fpeak = np.array(td_fpeak)
    # yaw rate over the second half (post-settling), and tyre slip speed
    t = run["t"]
    half = t >= max(2.0, duration * 0.5)
    yaw = np.unwrap(run["yaw"])
    wz = 0.0
    if half.sum() > 2:
        dt = float(t[half][-1] - t[half][0])
        wz = float((yaw[half][-1] - yaw[half][0]) / dt) if dt > 0 else 0.0
    vx = run["vx_base"]
    slip = []
    for w in range(W):
        dqw = run["dqw"][:, w]
        m = contact[:, w] & (t >= 2.0)
        if m.sum() < 10:
            continue
        sign = 1.0 if float(np.median(vx[m] * dqw[m])) >= 0 else -1.0
        slip.append(np.abs(vx[m] - sign * dqw[m] * WHEEL_R))
    slip_rms = float(np.sqrt(np.mean(np.concatenate(slip) ** 2))) if slip else 0.0

    # lateral (sideways) tyre scrub while in contact -- the noise source that
    # survives when wheels never leave the ground (differential steering / skid)
    yaw_c = np.cos(np.asarray(run["yaw"]))[:, None]
    yaw_s = np.sin(np.asarray(run["yaw"]))[:, None]
    v_lat = -yaw_s * run["vxw"] + yaw_c * run["vyw"]
    m_lat = contact & (run["t"][:, None] >= 2.0)
    slip_lat_rms = float(np.sqrt(np.mean(v_lat[m_lat] ** 2))) if m_lat.any() else 0.0

    act = run["a"][warm:]
    da = np.diff(act, axis=0)
    da_norm = np.linalg.norm(da, axis=1)
    rev = 0
    if len(da) > 2:
        s = np.sign(da)
        rev = int(np.sum(s[1:] * s[:-1] < 0) / (duration - 1.0))

    return {
        "tag": tag,
        "cmd": list(cmd),
        "duration_s": duration,
        "fall": run["fall"],
        "tilt_max_deg": round(float(run["tilt"].max()), 2),
        "tilt_p95_deg": round(q(run["tilt"], 95), 2),
        "mean_vx": round(float(run["vx_base"][warm:].mean()), 3),
        "mean_vy": round(float(run["vy_base"][warm:].mean()), 3),
        "mean_wz": round(wz, 3),
        "slip_rms": round(slip_rms, 4),
        "slip_lat_rms": round(slip_lat_rms, 4),
        "air_frac": round(float(1.0 - contact[warm:].mean()), 4),
        "all_air_frac": round(float((~contact[warm:]).all(axis=1).mean()), 5),
        "landings": int(len(td_vz)),
        "lift_events": int(len(lift_peaks)),
        "lift_p50_mm": round(q(lift_peaks, 50) * 1e3, 2) if len(lift_peaks) else 0.0,
        "lift_p95_mm": round(q(lift_peaks, 95) * 1e3, 2) if len(lift_peaks) else 0.0,
        "lift_max_mm": round(float(lift_peaks.max()) * 1e3, 2) if len(lift_peaks) else 0.0,
        "td_vz_p50": round(q(td_vz, 50), 3),
        "td_vz_p95": round(q(td_vz, 95), 3),
        "td_vz_max": round(float(td_vz.max()), 3) if len(td_vz) else 0.0,
        "td_force_p50": round(q(td_fpeak, 50), 1),
        "td_force_p95": round(q(td_fpeak, 95), 1),
        "td_impulse_p50": round(q(td_impulse, 50), 4),
        "td_impulse_p95": round(q(td_impulse, 95), 4),
        "td_impulse_sum": round(float(np.sum(td_impulse)), 3),
        "td_force_max": round(float(td_fpeak.max()), 1) if len(td_fpeak) else 0.0,
        "scrub_dq_rms": round(float(np.mean(scrub)), 3) if scrub else 0.0,
        "action_step_rms": round(float(np.sqrt(np.mean(da_norm ** 2))), 4),
        "action_reversals_per_s": round(float(rev), 2),
        "contact_force_p95": round(float(np.percentile(fz[warm:], 95)), 1),
    }


SCENARIOS = [
    ("stand", (0.0, 0.0, 0.0), 8.0),
    ("fwd_slow", (0.3, 0.0, 0.0), 10.0),
    ("fwd", (0.5, 0.0, 0.0), 10.0),
    ("turn", (0.0, 0.0, 0.5), 8.0),
    ("lateral", (0.0, 0.4, 0.0), 8.0),
]

#: Low-speed set for the "no-lift, differential steering" lane.  The physics sweep
#: (nolift_feasibility.json) shows these are reachable with all four wheels loaded.
SCENARIOS_SLOW = [
    ("s_stand", (0.0, 0.0, 0.0), 8.0),
    ("s_fwd", (0.15, 0.0, 0.0), 12.0),
    ("s_turn", (0.0, 0.0, 0.12), 12.0),
    ("s_turn_moving", (0.12, 0.0, 0.10), 12.0),
    ("s_lateral", (0.0, 0.06, 0.0), 10.0),
]
SEEDS = [(0.0, 0.0), (0.05, 0.2), (-0.05, -0.2)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--tag", required=True)
    ap.add_argument("--mu", type=float, default=0.55)
    ap.add_argument("--duration-scale", type=float, default=1.0)
    ap.add_argument("--scenarios", default="default", choices=("default", "slow"))
    args = ap.parse_args()
    # resolve before the chdir below (the strict asset paths are cwd-relative)
    args.onnx = str(Path(args.onnx).resolve())
    args.out = str(Path(args.out).resolve())
    # the strict asset paths in multicap_eval_mj are cwd-relative
    os.chdir(EVAL7)

    outdir = Path(args.out)
    outdir.mkdir(parents=True, exist_ok=True)
    tmpdir = outdir / "_scenes" / args.tag
    tmpdir.mkdir(exist_ok=True)

    global SCENARIOS
    if args.scenarios == "slow":
        SCENARIOS = SCENARIOS_SLOW
    rows = []
    for si, (name, cmd, dur) in enumerate(SCENARIOS):
        for ti, (yaw0, jit) in enumerate(SEEDS):
            run = rollout(args.onnx, cmd, dur * args.duration_scale, yaw0, jit,
                          seed=1000 + si * 10 + ti, mu=args.mu, tmpdir=str(tmpdir))
            row = summarize(run, f"{args.tag}:{name}:s{ti}", cmd, dur * args.duration_scale)
            row["scenario"] = name
            rows.append(row)
            print(f"{row['tag']:<28} vx={row['mean_vx']:+.2f} fall={int(row['fall'])} "
                  f"lift95={row['lift_p95_mm']:5.1f}mm td_vz95={row['td_vz_p95']:.2f} "
                  f"td_F95={row['td_force_p95']:6.1f}N", flush=True)

    by_scen = {}
    for name, _, _ in SCENARIOS:
        sel = [r for r in rows if r["scenario"] == name]
        by_scen[name] = {
            k: round(float(np.nanmean([r[k] for r in sel])), 4)
            for k in ("lift_p50_mm", "lift_p95_mm", "lift_max_mm", "td_vz_p50", "td_vz_p95",
                      "td_force_p50", "td_force_p95", "td_impulse_p50", "td_impulse_p95",
                      "td_impulse_sum", "scrub_dq_rms", "action_step_rms",
                      "action_reversals_per_s", "air_frac", "all_air_frac", "contact_force_p95",
                      "mean_vx", "mean_vy", "mean_wz", "slip_rms", "slip_lat_rms", "tilt_p95_deg")
        }
        by_scen[name]["fall_any"] = bool(any(r["fall"] for r in sel))
        by_scen[name]["landings"] = int(sum(r["landings"] for r in sel))

    report = {"policy": str(Path(args.onnx).resolve()), "tag": args.tag, "mu": args.mu,
              "scenarios": by_scen, "trials": rows}
    (outdir / f"{args.tag}.json").write_text(json.dumps(report, indent=2))
    print(json.dumps(by_scen, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
