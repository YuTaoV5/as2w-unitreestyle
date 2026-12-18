"""Generate the HS6100 C++ replay fixture from the delivered sensor tape, and
independently re-check the ONNX actor against the tape with Python.

Inputs
  --tape   delivery replay/tape_10s.csv (550 rows: cmd, measured vx/vy/wz, q16,
           dq16, quat(wxyz), omega(3), prev_action16, raw_action16, q_tgt12,
           dq_tgt4)
  --onnx   models/hs6100/policy.onnx (exported from d1_6100.torchscript,
           model/parity_onnx.json)
Output
  --out    models/hs6100/fixture_tape.csv (whitespace, one row per frame):
           reset(1) quat_wxyz(4) gyro(3) vx vy wz(3) cmd(3) q16(16) dq16(16)
           obs(57) raw(16) q_tgt(12) dq_tgt(4)

Also reports (no hard gate) the deployment measurement path: how well wheel
odometry (0.086 m * mean of the 4 signed wheel dq) tracks the tape's true vx,
which is what the field build feeds the control layer.

Run from the repository root:
  python3 tools/hs6100_cpp_parity.py \
      --tape  ../1130_高速行走2/高速-as2w-bank6100-hsctl-d-20261130/replay/tape_10s.csv \
      --onnx  models/hs6100/policy.onnx \
      --out   models/hs6100/fixture_tape.csv
"""
import argparse
import sys
from pathlib import Path

import numpy as np

LEGS = ("FL", "FR", "RL", "RR")
JOINTS3 = ("hip", "thigh", "calf")
LEG_NAMES = [f"{l}_{j}" for l in LEGS for j in JOINTS3]
ALL_NAMES = LEG_NAMES + [f"{l}_foot" for l in LEGS]
HIP = 0.15
DEFAULT_Q = {f"{l}_hip": -HIP if l in ("FL", "RL") else HIP for l in LEGS}
DEFAULT_Q.update({f"{l}_thigh": 0.60 for l in LEGS})
DEFAULT_Q.update({f"{l}_calf": -1.20 for l in LEGS})
DEFAULT_Q.update({f"{l}_foot": 0.0 for l in LEGS})
DEFAULT_Q_ARR = np.array([DEFAULT_Q[n] for n in ALL_NAMES], dtype=np.float64)
ACT_SCALE = np.array([0.125 if j == "hip" else 0.25 for l in LEGS for j in JOINTS3])
WHEEL_ACT_SCALE = 5.0
WHEEL_R = 0.086


def R_from_quat_wxyz(q):
    w, x, y, z = q
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tape", required=True)
    ap.add_argument("--onnx", required=True)
    ap.add_argument("--out", required=True)
    args = ap.parse_args()

    lines = Path(args.tape).read_text(encoding="utf-8").splitlines()
    hdr = lines[0].split(",")
    i = {n: k for k, n in enumerate(hdr)}
    rows = np.loadtxt(args.tape, delimiter=",", skiprows=1)
    n = len(rows)

    out_rows = []
    obs_all = np.zeros((n, 57), dtype=np.float32)
    raw_ref = np.zeros((n, 16))
    for k in range(n):
        r = rows[k]
        q16 = np.array([r[i[f"q_{nm}"]] for nm in ALL_NAMES])
        dq16 = np.array([r[i[f"dq_{nm}"]] for nm in ALL_NAMES])
        quat = np.array([r[i["quat_w"]], r[i["quat_x"]], r[i["quat_y"]], r[i["quat_z"]]])
        omg = np.array([r[i["omg_x"]], r[i["omg_y"]], r[i["omg_z"]]])
        cmd = np.array([r[i["cmd_vx"]], r[i["cmd_vy"]], r[i["cmd_wz"]]])
        vx, vy = r[i["vx"]], r[i["vy"]]
        prev = np.array([r[i[f"prev_action_{j}"]] for j in range(16)])
        grav = -R_from_quat_wxyz(quat).T @ np.array([0.0, 0.0, 1.0])
        q_rel = q16 - DEFAULT_Q_ARR
        q_rel[12:16] = 0.0
        obs = np.concatenate([omg * 0.25, grav, cmd, q_rel, dq16 * 0.05, prev]).astype(np.float32)
        obs_all[k] = obs
        raw = np.array([r[i[f"raw_action_{j}"]] for j in range(16)])
        q_tgt = np.array([r[i[f"q_tgt_{nm}"]] for nm in LEG_NAMES])
        dq_tgt = np.array([r[i[f"dq_tgt_{j}"]] for j in range(4)])
        raw_ref[k] = raw
        out_rows.append([1.0 if k == 0 else 0.0, *quat, *omg, vx, vy, r[i["wz"]], *cmd,
                         *q16, *dq16, *obs, *raw, *q_tgt, *dq_tgt])

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", encoding="utf-8") as f:
        for row in out_rows:
            f.write(" ".join(f"{v:.9g}" for v in row) + "\n")
    print(f"wrote {out} rows={len(out_rows)} cols={len(out_rows[0])}")

    # --- independent ONNX check against the delivered raw actions -------------
    import onnxruntime as ort
    sess = ort.InferenceSession(str(args.onnx), providers=["CPUExecutionProvider"])
    raw_onnx = sess.run(["action"], {"obs": obs_all})[0]
    d_obs_path_raw = float(np.abs(raw_onnx - raw_ref).max())
    print(f"ONNX vs delivered raw_action (550 frames): max|delta| = {d_obs_path_raw:.3e}")
    ok = d_obs_path_raw <= 1e-5

    # --- deployment measurement path (informational) --------------------------
    wheel_dq = np.array([[r[i[f"dq_{l}_foot"]] for l in LEGS] for r in rows])
    vx_true = np.array([r[i["vx"]] for r in rows])
    vx_odom = WHEEL_R * wheel_dq.mean(axis=1)
    v_abs = WHEEL_R * np.abs(wheel_dq).mean(axis=1)
    err = vx_odom - vx_true
    print("wheel-odometry vx vs tape true vx: "
          f"max|err| = {np.abs(err).max():.3f} m/s, rms = {np.sqrt((err**2).mean()):.3f} m/s, "
          f"|v_true| max = {np.abs(vx_true).max():.2f} m/s")
    print("wheel-odometry |v| vs |true v|  : "
          f"max|err| = {np.abs(v_abs - np.abs(vx_true)).max():.3f} m/s")
    print(f"wheel sign consistency (|mean|/mean|.|) min = "
          f"{(np.abs(wheel_dq.mean(axis=1)) / np.maximum(np.abs(wheel_dq).mean(axis=1), 1e-9)).min():.3f}")

    print("\nHS6100_PARITY_FIXTURE_VERDICT:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
