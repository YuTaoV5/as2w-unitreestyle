"""Attribute the HS6100 field-measurement deviation.

Runs the DELIVERED python chain (hs_control.py + torchscript actor + s2s_common)
over the shipped tape three times and compares the final targets:

  A  true vx/vy            -> reproduces the tape (the contract run)
  B  true vx, vy forced 0  -> the only thing the robot can actually measure
  C  wheel odometry vx, vy 0 -> the FIELD path (r=0.086 * mean(4 signed dq))

Output: max |delta q_tgt| / |delta dq_tgt| of B and C against A, plus the
frames where each is worst. Used for the HS6100 risk section: it separates the
"no lateral estimate" cost from the "wheel odometry scale" cost.

Run: python3 tools/hs6100_meas_attribution.py <tape.csv>
"""
import sys
from pathlib import Path

import numpy as np
import torch

PKG = Path("/tmp/opencode/bank6100")
sys.path.insert(0, str(PKG / "runtime"))
import hs_control as HC  # noqa: E402
import s2s_common as C   # noqa: E402

WHEEL_R = 0.086
LEGS4 = ("FL", "FR", "RL", "RR")


def run(tape, meas_mode):
    rows = np.loadtxt(tape, delimiter=",", skiprows=1)
    hdr = open(tape, encoding="utf-8").readline().strip().split(",")
    i = {n: k for k, n in enumerate(hdr)}
    net = torch.jit.load(str(PKG / "model" / "d1_6100.torchscript"), map_location="cpu").eval()
    ctl = HC.HSControl(HC.HSConfig(), q_default12=C.DEFAULT_Q_ARR[:12])
    q0 = np.array([rows[0][i[f"q_{n}"]] for n in C.ALL_JOINT_NAMES])
    ctl.reset(q0[:12])
    prev = np.zeros(16)
    out = []
    for k, r in enumerate(rows):
        q = np.array([r[i[f"q_{n}"]] for n in C.ALL_JOINT_NAMES])
        dq = np.array([r[i[f"dq_{n}"]] for n in C.ALL_JOINT_NAMES])
        quat = np.array([r[i["quat_w"]], r[i["quat_x"]], r[i["quat_y"]], r[i["quat_z"]]])
        ang = np.array([r[i["omg_x"]], r[i["omg_y"]], r[i["omg_z"]]])
        grav = C.proj_gravity_from_quat_wxyz(quat)
        cmd = np.array([r[i["cmd_vx"]], r[i["cmd_vy"]], r[i["cmd_wz"]]])
        vx_true, vy_true = r[i["vx"]], r[i["vy"]]
        if meas_mode == "A":
            vx, vy = vx_true, vy_true
        elif meas_mode == "B":
            vx, vy = vx_true, 0.0
        else:
            wdq = np.array([r[i[f"dq_{l}_foot"]] for l in LEGS4])
            vx, vy = WHEEL_R * wdq.mean(), 0.0
        pitch = np.degrees(np.arctan2(grav[0], -grav[2]))
        meas = {"vx": vx, "vy": vy, "wz": ang[2], "pitch": pitch,
                "pitch_rate": float(ang[1]) * 57.2958, "q": q, "dq": dq}
        info = ctl.pre(k * C.POLICY_DT, cmd, meas, C.POLICY_DT)
        obs = C.build_obs(q, dq, ang, grav,
                          np.array([cmd[0], info["vy_eff"], cmd[2]]), prev)
        with torch.inference_mode():
            raw = net(torch.from_numpy(obs.astype(np.float32)).unsqueeze(0)).squeeze(0).numpy()
        raw = np.clip(raw.astype(np.float64), -100, 100)
        qp, dp = C.decode_action(raw)
        q_tgt, dq_tgt, info = ctl.post(meas, qp, dp, C.POLICY_DT)
        out.append((q_tgt.copy(), dq_tgt.copy(), info["mode"], vx, vy))
        prev = raw.astype(np.float32)
    return out


def main():
    tape = sys.argv[1] if len(sys.argv) > 1 else str(PKG / "replay" / "tape_10s.csv")
    A = run(tape, "A")
    for tag, mode in (("B (true vx, vy=0)", "B"), ("C (odom vx, vy=0) FIELD", "C")):
        R = run(tape, mode)
        dq = np.array([np.abs(r[0] - a[0]).max() for r, a in zip(R, A)])
        dd = np.array([np.abs(r[1] - a[1]).max() for r, a in zip(R, A)])
        k = int(np.argmax(dq))
        modes_changed = sum(1 for r, a in zip(R, A) if r[2] != a[2])
        print(f"{tag:26s} max|dq_tgt|={dq.max():.4f} rad (frame {k}, t={k*0.02:.2f}s, "
              f"mode {R[k][2]} vs {A[k][2]})  max|ddq_tgt|={dd.max():.4f} rad/s  "
              f"mode-diff frames={modes_changed}/{len(A)}")
    # how good is the odometry estimate, and what is the true vy range?
    rows = np.loadtxt(tape, delimiter=",", skiprows=1)
    hdr = open(tape, encoding="utf-8").readline().strip().split(",")
    i = {n: k for k, n in enumerate(hdr)}
    vy = np.array([r[i["vy"]] for r in rows])
    vx = np.array([r[i["vx"]] for r in rows])
    w = np.array([[r[i[f"dq_{l}_foot"]] for l in LEGS4] for r in rows])
    print(f"tape |vy| max = {np.abs(vy).max():.3f} m/s; "
          f"odom vx error vs true: max {np.abs(WHEEL_R*w.mean(axis=1)-vx).max():.3f} "
          f"m/s, mean {np.abs(WHEEL_R*w.mean(axis=1)-vx).mean():.3f} m/s")


if __name__ == "__main__":
    main()
