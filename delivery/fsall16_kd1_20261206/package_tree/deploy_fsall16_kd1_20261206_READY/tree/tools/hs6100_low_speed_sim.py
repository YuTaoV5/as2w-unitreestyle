"""HS6100 low-speed sim2sim: the field ladder's FIRST steps, replayed in the
delivery's own MuJoCo model.

The delivery only validated vx 0.5/1.0/1.5/2.175 straight rolling (goal_verify).
The S4 ladder starts far below that, so this harness runs the SAME chain the tape
generator uses (hs_lib.AS2WSim + hs_control + the shipped actor) at the speeds a
first session will actually use, and reports the stability/latency numbers the
field contract needs:

  hold10     cmd 0 for 10 s           (zero-speed stand: drift, tilt, wheel dq)
  fwd003     hold 2 s -> +0.30 m/s 5 s -> brake -> hold 2 s
  fwd050     hold 2 s -> +0.50 m/s 5 s -> brake -> hold 2 s
  rev030     hold 2 s -> -0.30 m/s 4 s -> brake -> hold 2 s

Metrics per run: min projected gravity z (fall detector), max |pitch| in the
rolling window, XY drift, peak wheel dq, peak leg dq, peak predicted leg PD,
time to reach 85 % of the command, stop distance after the command drop.

Run on the Linux build host from the package root:
  python3 simulation/scripts/../<this file>          (see tools/README)
or:  python3 hs6100_low_speed_sim.py
"""
import json
import sys
from pathlib import Path

import numpy as np

PKG = Path("/tmp/opencode/bank6100")
sys.path.insert(0, str(PKG / "simulation" / "scripts"))
import hs_lib as H          # noqa: E402
import hs_control as HC     # noqa: E402

C = H.C
DT = C.POLICY_DT


def cmd_at(t, scenario):
    hold = 2.0
    if scenario == "hold10":
        return np.zeros(3)
    if scenario == "fwd003":
        return np.array([0.30, 0.0, 0.0]) if hold <= t < hold + 5.0 else np.zeros(3)
    if scenario == "fwd050":
        return np.array([0.50, 0.0, 0.0]) if hold <= t < hold + 5.0 else np.zeros(3)
    if scenario == "rev030":
        return np.array([-0.30, 0.0, 0.0]) if hold <= t < hold + 4.0 else np.zeros(3)
    raise SystemExit("unknown scenario")


def run(scenario, seed=7):
    total_s = 10.0 if scenario == "hold10" else 9.0
    sim = H.AS2WSim()
    ctl = HC.HSControl(HC.HSConfig(), q_default12=C.DEFAULT_Q_ARR[:12])
    pol = H.ReleasePolicy()
    sim.reset(seed=seed, settle_steps=150, settle_q=ctl._stance())
    q, dq, ang, grav, lin, quat, pos = sim.read()
    ctl.reset(q)
    prev = np.zeros(16)
    p0 = pos.copy()
    log = {"t": [], "vx": [], "cmd": [], "pitch": [], "gz": [], "wdq": [],
           "ldq": [], "pd": [], "speed": [], "x": [], "y": []}
    for k in range(int(total_s / DT)):
        t = k * DT
        cmd = cmd_at(t, scenario)
        pitch = float(np.degrees(np.arctan2(grav[0], -grav[2])))
        meas = {"vx": lin[0], "vy": lin[1], "wz": ang[2], "pitch": pitch,
                "pitch_rate": float(ang[1]) * 57.2958, "q": q, "dq": dq}
        info = ctl.pre(t, cmd, meas, DT)
        obs = C.build_obs(q, dq, ang, grav,
                          np.array([cmd[0], info.get("vy_eff", cmd[1]), cmd[2]]), prev)
        raw, _ = pol(obs, t)
        qp, dp = C.decode_action(raw)
        q_tgt, dq_tgt, info = ctl.post(meas, qp, dp, DT)
        pd_leg = C.KP_LEG * (q_tgt - q[:12]) - C.KD_LEG * dq[:12]
        log["t"].append(t); log["vx"].append(lin[0]); log["cmd"].append(cmd[0])
        log["pitch"].append(pitch); log["gz"].append(grav[2])
        log["wdq"].append(float(np.abs(dq[12:16]).max()))
        log["ldq"].append(float(np.abs(dq[:12]).max()))
        log["pd"].append(float(np.abs(pd_leg).max()))
        log["speed"].append(float(np.hypot(lin[0], lin[1])))
        log["x"].append(float(pos[0])); log["y"].append(float(pos[1]))
        sim.step_substeps(q_tgt, dq_tgt, sim.substeps)
        prev = np.asarray(raw, np.float32)
        q, dq, ang, grav, lin, quat, pos = sim.read()
    L = {k: np.array(v) for k, v in log.items()}
    roll = (L["t"] >= 2.0) & (L["t"] <= 7.0)
    out = {
        "scenario": scenario,
        "min_gravity_z": float(L["gz"].min()),
        "max_abs_pitch_deg_rolling": float(np.abs(L["pitch"][roll]).max()),
        "net_xy_m": float(np.hypot(L["x"][-1] - p0[0], L["y"][-1] - p0[1])),
        "peak_wheel_dq": float(L["wdq"].max()),
        "peak_leg_dq": float(L["ldq"].max()),
        "peak_leg_pd_nm": float(L["pd"].max()),
        "final_speed": float(L["speed"][-1]),
    }
    if scenario.startswith("fwd") or scenario.startswith("rev"):
        vmax = abs(cmd_at(4.0, scenario)[0])
        target = 0.85 * vmax
        reach = np.where(np.abs(L["vx"]) >= target)[0]
        out["t_85pct_s"] = float(L["t"][reach[0]] - 2.0) if reach.size else None
        # stop distance from the command drop until |v| < 0.05 m/s
        drop = np.where((L["t"] > 7.0) & (np.abs(L["vx"]) < 0.05))[0]
        x_drop = L["x"][np.searchsorted(L["t"], 7.0) - 1]
        out["stop_distance_m"] = float(abs(L["x"][drop[0]] - x_drop)) if drop.size else None
        out["settled_after_drop"] = bool(drop.size)
    out["fall"] = bool(out["min_gravity_z"] > -0.5)
    return out


def main():
    res = []
    for sc in ("hold10", "fwd003", "fwd050", "rev030"):
        for seed in (7, 11):
            r = run(sc, seed)
            r["seed"] = seed
            res.append(r)
            print(json.dumps(r))
    ok = all(not r["fall"] and r["final_speed"] < 0.10 for r in res)
    print("\nHS6100_LOWSPEED_SIM:", "PASS" if ok else "REVIEW")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
