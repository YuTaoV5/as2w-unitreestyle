"""kd1 flat-base multi-command capability (lead 2026-12-09 20:0x, task-15 addition).

Same MuJoCo harness/contract as flat_walk_kd1.py:
  scene  : M.build_flat(mu=0.55), default stance spawn, zero velocity (+ optional seed jitter)
  policy : kd1 57-input ONNX (mode 57) or the HIM iter0/ckpt 342-input export (mode 342)
  control: leg position servo kp55/kd2, wheel velocity servo kp0/kd1, action scales
           hip 0.125 / leg 0.25 / wheel raw*5 rad/s  ([d16] patched runner)
Commands (each 10 s except the zero-command stand which is 5 s):
  vx=+0.5 | vx=-0.3 | vy=+0.3 | vy=-0.3 | wz=+0.5 | wz=-0.5 |
  zero (vx=vy=wz=0, 5 s) | combo (vx=0.4, vy=0.2, wz=0.3)
Heading convention:
  * vz/wz == 0 and the robot is asked to move -> heading hold wz = clip(0.5*(0-yaw), +-1.6)
    (0.5 = robot_lab/upstream heading gain; 1.6 = kd1 wz envelope) -- this is what the
    training env does every step;
  * pure wz trials -> the wz command is written directly (no heading hold);
  * combo -> wz written directly (no heading hold), matching the tracking test convention;
  * zero command -> all channels 0.

Outputs (JSON + table): mean/steady body-frame vx,vy, yaw-rate wz, per-axis tracking ratio,
world dx/dy, root_z_mean, tilt_max, fell, sign-correct flags, and the lead gate verdict.
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import mujoco as mj
import numpy as np

import multicap_eval_mj as M

MODE = sys.argv[1]
assert MODE in ("57", "342"), MODE
ONNX = sys.argv[2]
OUTDIR = "/tmp/flat_multicmd_kd1_%s_%d" % (MODE, os.getpid())
os.makedirs(OUTDIR, exist_ok=True)

MU = 0.55
POLICY_DT = 0.02
HEADING_GAIN = 0.5
HEADING_CLIP = 1.6

SEEDS = [  # (tag, yaw0, qvel jitter rad/s)
    ("s0", 0.0, 0.0),
    ("s1", 0.05, 0.2),
]

TRIALS = [  # (name, cmd vx, vy, wz, duration, allows heading hold)
    ("vx_p0p5", 0.5, 0.0, 0.0, 10.0, True),
    ("vx_m0p3", -0.3, 0.0, 0.0, 10.0, True),
    ("vy_p0p3", 0.0, 0.3, 0.0, 10.0, True),
    ("vy_m0p3", 0.0, -0.3, 0.0, 10.0, True),
    ("wz_p0p5", 0.0, 0.0, 0.5, 10.0, False),
    ("wz_m0p5", 0.0, 0.0, -0.5, 10.0, False),
    ("stand_0", 0.0, 0.0, 0.0, 5.0, False),
    ("combo", 0.4, 0.2, 0.3, 10.0, False),
]


class ForceWheelFeedback(M.StrictMujoco):
    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.wheel_feedback = True


def sha_of(p):
    import hashlib
    h = hashlib.sha256()
    with open(p, "rb") as fh:
        for c in iter(lambda: fh.read(1 << 20), b""):
            h.update(c)
    return h.hexdigest()


def run_trial(onnx, name, vx, vy, wz, duration, hold, seed_tag, yaw0, jitter):
    path = M.build_flat(MU, os.path.join(OUTDIR, "flat.xml"))
    cls = M.StrictMujoco if MODE == "57" else ForceWheelFeedback
    sim = cls(path, onnx, order=M.ACTION_ORDER, servo=True)
    sim._place_default()
    sim.data.qvel[:] = 0.0
    if jitter:
        rng = np.random.default_rng({"s0": 0, "s1": 1}[seed_tag])
        sim.data.qvel[6:] = rng.uniform(-jitter, jitter, sim.model.nv - 6)
    if yaw0:
        sim.data.qpos[3:7] = [np.cos(yaw0 / 2.0), 0.0, 0.0, np.sin(yaw0 / 2.0)]
    mj.mj_forward(sim.model, sim.data)
    if hasattr(sim, "reset_history"):
        sim.reset_history()
    sim.last_action[:] = 0.0
    n = int(round(duration / POLICY_DT))
    x0 = float(sim.data.qpos[0])
    y0 = float(sim.data.qpos[1])
    yaw0_meas = M.yaw_of(sim.data.qpos)
    zs, tilts = [], []
    rows = []   # (t, body vx, body vy, yaw)
    for k in range(n):
        yaw = M.yaw_of(sim.data.qpos)
        cmd_wz = wz
        if hold:
            cmd_wz = float(np.clip(HEADING_GAIN * (0.0 - yaw), -HEADING_CLIP, HEADING_CLIP))
        cmd = (vx, vy, cmd_wz)
        obs = sim.build_obs(cmd)
        a, _, _ = sim.act(obs, cmd)
        sim.apply(a)
        sim.step(4)
        yaw_n = M.yaw_of(sim.data.qpos)
        c, s = np.cos(yaw_n), np.sin(yaw_n)
        vx_w, vy_w = float(sim.data.qvel[0]), float(sim.data.qvel[1])
        vx_b = c * vx_w + s * vy_w
        vy_b = -s * vx_w + c * vy_w
        rows.append((k * POLICY_DT, vx_b, vy_b, yaw_n))
        zs.append(float(sim.data.qpos[2]))
        g = sim._projected_gravity()
        tilts.append(float(np.degrees(np.arccos(np.clip(-g[2], -1.0, 1.0)))))
    rows = np.array(rows)
    t = rows[:, 0]
    mask = t >= 2.0 if duration > 4.0 else t >= 1.0
    yaw_unwrap = np.unwrap(rows[:, 3])
    span = max(1e-6, t[mask][-1] - t[mask][0])
    wz_mean = float((yaw_unwrap[mask][-1] - yaw_unwrap[mask][0]) / span)
    vx_m = float(rows[mask, 1].mean())
    vy_m = float(rows[mask, 2].mean())
    half = mask.nonzero()[0][0]
    steady_vx = float(rows[half:, 1].mean())
    steady_vy = float(rows[half:, 2].mean())
    zs = np.array(zs); tilts = np.array(tilts)
    dx = float(sim.data.qpos[0] - x0)
    dy = float(sim.data.qpos[1] - y0)
    res = {
        "mode": MODE, "onnx": onnx, "onnx_sha256": sha_of(onnx),
        "trial": name, "cmd": {"vx": vx, "vy": vy, "wz": wz},
        "duration_s": duration, "heading_hold": bool(hold),
        "seed": seed_tag, "yaw0_rad": yaw0, "qvel_jitter_rad_s": jitter,
        "mean_vx_body": round(vx_m, 4), "mean_vy_body": round(vy_m, 4),
        "mean_wz": round(wz_mean, 4),
        "steady_vx_body": round(steady_vx, 4), "steady_vy_body": round(steady_vy, 4),
        "track_ratio_vx": round(vx_m / vx, 4) if vx else None,
        "track_ratio_vy": round(vy_m / vy, 4) if vy else None,
        "track_ratio_wz": round(wz_mean / wz, 4) if wz else None,
        "world_dx": round(dx, 4), "world_dy": round(dy, 4),
        "disp_norm": round(float(np.hypot(dx, dy)), 4),
        "yaw_delta_rad": round(float(yaw_unwrap[-1] - yaw0_meas), 4),
        "root_z_mean": round(float(zs.mean()), 4),
        "tilt_max_deg": round(float(tilts.max()), 3),
        "fell": bool(float(tilts.max()) > 60.0),
    }
    # lead gate per trial
    if vx != 0.0 and vy == 0.0 and wz == 0.0:
        ok_sign = (vx_m * vx) > 0
        ok_mag = abs(vx_m) >= 0.5 * abs(vx)
        res["gate"] = {"sign_correct": bool(ok_sign), "track_ge_0p5": bool(ok_mag),
                       "pass": bool(ok_sign and ok_mag and not res["fell"])}
    elif vy != 0.0 and wz == 0.0:
        ok_sign = (vy_m * vy) > 0
        ok_mag = abs(vy_m) >= 0.15
        res["gate"] = {"sign_correct": bool(ok_sign), "abs_vy_ge_0p15": bool(ok_mag),
                       "pass": bool(ok_sign and ok_mag and not res["fell"])}
    elif wz != 0.0 and vx == 0.0 and vy == 0.0:
        ok_sign = (wz_mean * wz) > 0
        ok_mag = abs(wz_mean) >= 0.2
        res["gate"] = {"sign_correct": bool(ok_sign), "abs_wz_ge_0p2": bool(ok_mag),
                       "pass": bool(ok_sign and ok_mag and not res["fell"])}
    elif vx == 0.0 and vy == 0.0 and wz == 0.0:
        ok = res["disp_norm"] < 0.15
        res["gate"] = {"disp_lt_0p15": bool(ok), "pass": bool(ok and not res["fell"])}
    else:  # combo
        ok = (not res["fell"] and vx_m > 0.1 and vy_m > 0.05 and wz_mean > 0.1)
        res["gate"] = {"same_sign_all": bool(vx_m > 0 and vy_m > 0 and wz_mean > 0),
                       "combo_floor_vx0p1_vy0p05_wz0p1": bool(ok), "pass": bool(ok)}
    return res


def main():
    rows, per_trial = [], {}
    for name, vx, vy, wz, dur, hold in TRIALS:
        per = []
        for tag, yaw0, jit in SEEDS:
            r = run_trial(ONNX, name, vx, vy, wz, dur, hold, tag, yaw0, jit)
            per.append(r)
            rows.append(r)
        per_trial[name] = per
    agg = {}
    for name, per in per_trial.items():
        agg[name] = {
            "cmd": per[0]["cmd"], "duration_s": per[0]["duration_s"],
            "heading_hold": per[0]["heading_hold"],
            "mean_vx_body": round(float(np.mean([r["mean_vx_body"] for r in per])), 4),
            "mean_vy_body": round(float(np.mean([r["mean_vy_body"] for r in per])), 4),
            "mean_wz": round(float(np.mean([r["mean_wz"] for r in per])), 4),
            "track_ratio_vx": per[0]["track_ratio_vx"],
            "track_ratio_vy": per[0]["track_ratio_vy"],
            "track_ratio_wz": per[0]["track_ratio_wz"],
            "world_dx": round(float(np.mean([r["world_dx"] for r in per])), 4),
            "world_dy": round(float(np.mean([r["world_dy"] for r in per])), 4),
            "disp_norm": round(float(np.mean([r["disp_norm"] for r in per])), 4),
            "root_z_mean": round(float(np.mean([r["root_z_mean"] for r in per])), 4),
            "tilt_max_deg": round(float(np.max([r["tilt_max_deg"] for r in per])), 3),
            "fell_any": bool(any(r["fell"] for r in per)),
            "pass_both_seeds": bool(all(r["gate"]["pass"] for r in per)),
        }
    out = {"mode": MODE, "onnx": ONNX, "onnx_sha256": sha_of(ONNX),
           "scene": "flat (M.build_flat, mu %.2f)" % MU,
           "machine": "P3", "mujoco": "3.2.3 / numpy 1.26.4",
           "contract": "[d16] patched runner, kd1 deploy contract "
                       "(legs kp55/kd2, wheels kp0/kd1, hip .125/leg .25/wheel x5, cmd x1)",
           "seeds": [s[0] for s in SEEDS], "aggregate": agg, "rows": rows}
    p = os.path.join(OUTDIR, "flat_multicmd.json")
    with open(p, "w") as fh:
        json.dump(out, fh, indent=2)
    print("WROTE", p)
    hdr = f"{'trial':10s} {'cmd(vx,vy,wz)':18s} {'mean_vx':>8s} {'mean_vy':>8s} {'mean_wz':>8s} " \
          f"{'trk_vx':>7s} {'trk_vy':>7s} {'trk_wz':>7s} {'dx':>7s} {'dy':>7s} {'z':>7s} " \
          f"{'tilt':>6s} {'fall':>5s} {'gate':>5s}"
    print(hdr)
    for name, a in agg.items():
        print(f"{name:10s} ({a['cmd']['vx']:+.1f},{a['cmd']['vy']:+.1f},{a['cmd']['wz']:+.1f})   "
              f"{a['mean_vx_body']:8.3f} {a['mean_vy_body']:8.3f} {a['mean_wz']:8.3f} "
              f"{str(a['track_ratio_vx']):>7s} {str(a['track_ratio_vy']):>7s} "
              f"{str(a['track_ratio_wz']):>7s} {a['world_dx']:7.3f} {a['world_dy']:7.3f} "
              f"{a['root_z_mean']:7.3f} {a['tilt_max_deg']:6.2f} {str(a['fell_any']):>5s} "
              f"{str(a['pass_both_seeds']):>5s}")
    allpass = all(a["pass_both_seeds"] and not a["fell_any"] for a in agg.values())
    print("MULTICMD_GATE", "PASS" if allpass else "FAIL")
    print("MULTICMD_DONE")


if __name__ == "__main__":
    main()
