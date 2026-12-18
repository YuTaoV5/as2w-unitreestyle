#!/usr/bin/env python3
"""C++ LAND parity against the delivered sensor tape (AS2W-18b9-DR-hard-19000).

The delivered package ships replay/sensor_tape.npz: 150 frames x 3 initial
states of the EXACT sensors the training side fed the actor, plus the delivered
observation, raw action, wrapped target, history and `landed` flag. This script
writes that tape as the CSV `as2w_land_replay` consumes, runs the C++ controller
and compares every field against the tape.

Checked fields (max abs error, tolerances follow the delivery's replay/verify.py):
  obs           1e-4      (53)
  raw action    1e-4      (16, post-wrapper: clip + front clamp)
  leg target    5e-4      (12, q)
  wheel target  5e-4      (4, dq rad/s)
  landed        exact     (the proxy is bypassed here: the tape's flag is injected)

Usage:
  python tools/land_cpp_parity.py --tape <pkg>/replay/sensor_tape.npz \
      --replay <build>/deploy/robots/as2w/land/as2w_land_replay \
      --yaml models/land/deploy.yaml [--workdir /tmp/land_parity] [--json out.json]

Exit code 0 = parity PASS.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np

OBS_TOL = 1e-4
RAW_TOL = 1e-4
TARGET_TOL = 5e-4

# Delivered (BY-LEG) order -> the deploy.yaml (BY-TYPE) order the shared
# publisher uses. Identical to glide_controller.hpp / land_controller.hpp
# Pol2Cfg. The delivered npz stores q/dq in the DELIVERED order; the C++
# replay expects CONFIG order, so the CSV applies this permutation.
POL2CFG = [1, 5, 9, 0, 4, 8, 3, 7, 11, 2, 6, 10, 13, 12, 15, 14]


def to_config_order(policy_order_16):
    out = np.zeros_like(policy_order_16)
    for p, cfg in enumerate(POL2CFG):
        out[..., cfg] = policy_order_16[..., p]
    return out


def write_csv(tape, path):
    # as2w_land_replay row: t,qw,qx,qy,qz,gx,gy,gz, q16, dq16, history16, landed
    quat = tape["quat_wxyz"]
    omega = tape["omega_body"]
    q = to_config_order(tape["q"])
    dq = to_config_order(tape["dq"])
    history = tape["history_in"]
    landed = tape["landed"]
    time_s = tape["time_s"]
    frames, episodes = landed.shape
    with open(path, "w", encoding="utf-8") as f:
        f.write("# t,quat(4),gyro(3),q(16),dq(16),history(16),landed\n")
        for f_i in range(frames):
            for e in range(episodes):
                row = [time_s[f_i]]
                row += list(quat[f_i, e])
                row += list(omega[f_i, e])
                row += list(q[f_i, e])
                row += list(dq[f_i, e])
                row += list(history[f_i, e])
                row.append(1.0 if landed[f_i, e] else 0.0)
                f.write(",".join(f"{v:.9g}" for v in row) + "\n")
    return frames * episodes


def parse_output(text):
    obs, model_raw, raw, target, wheel, landed = [], [], [], [], [], []
    for line in text.splitlines():
        parts = line.split()
        if not parts:
            continue
        key = parts[0]
        if key == "LAND_OBS":
            obs.append([float(x) for x in parts[1:]])
        elif key == "LAND_MODEL_RAW":
            model_raw.append([float(x) for x in parts[1:]])
        elif key == "LAND_RAW":
            raw.append([float(x) for x in parts[1:]])
        elif key == "LAND_TARGET":
            target.append([float(x) for x in parts[1:]])
        elif key == "LAND_WHEEL_DQ":
            wheel.append([float(x) for x in parts[1:]])
        elif key == "LAND_LANDED":
            landed.append(int(parts[1]))
        elif key == "LAND_INACTIVE":
            raise SystemExit(f"replay reported an inactive controller: {line}")
    return (np.array(obs, dtype=float), np.array(model_raw, dtype=float),
            np.array(raw, dtype=float), np.array(target, dtype=float),
            np.array(wheel, dtype=float), np.array(landed, dtype=int))


def policy_order(action_16):
    """C++ target/wheel rows arrive in CONFIG order; the tape is BY-LEG."""
    out = np.zeros_like(action_16)
    for p, cfg in enumerate(POL2CFG):
        out[:, p] = action_16[:, cfg]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tape", required=True)
    ap.add_argument("--replay", required=True)
    ap.add_argument("--yaml", default="models/land/deploy.yaml")
    ap.add_argument("--workdir", default="/tmp/land_parity")
    ap.add_argument("--json")
    args = ap.parse_args()

    tape = np.load(args.tape)
    work = Path(args.workdir)
    work.mkdir(parents=True, exist_ok=True)
    csv_path = work / "sensor_tape.csv"
    rows = write_csv(tape, csv_path)
    print(f"tape: {rows} rows ({tape['landed'].shape[0]} frames x "
          f"{tape['landed'].shape[1]} episodes) -> {csv_path}")

    out = subprocess.run([args.replay, args.yaml, str(csv_path)],
                         check=True, capture_output=True, text=True)
    (cpp_obs, cpp_model_raw, cpp_raw, cpp_target, cpp_wheel,
     cpp_landed) = parse_output(out.stdout)

    frames, episodes = tape["landed"].shape
    ref_obs = tape["obs"].reshape(rows, -1).astype(float)
    ref_model_raw = tape["raw"].reshape(rows, -1).astype(float)
    ref_history = tape["history_next"].reshape(rows, -1).astype(float)
    ref_target = tape["target"].reshape(rows, -1).astype(float)
    ref_landed = tape["landed"].reshape(rows).astype(int)

    if cpp_obs.shape[0] != rows:
        raise SystemExit(f"replay produced {cpp_obs.shape[0]} rows, expected {rows}")

    result = {"rows": int(rows), "frames": int(frames), "episodes": int(episodes)}

    def compare(name, actual, reference, tol):
        err = np.abs(actual - reference)
        worst = float(err.max())
        idx = np.unravel_index(int(np.argmax(err)), err.shape)
        result[name] = {
            "max_abs": worst,
            "tolerance": tol,
            "worst_row": int(idx[0]),
            "worst_col": int(idx[1]),
            "worst_row_time_s": float(tape["time_s"][idx[0] // episodes]),
            "ok": bool(worst <= tol),
        }
        print(f"{name:14s} max_abs={worst:.3e} tol={tol:.0e} "
              f"row={idx[0]} col={idx[1]} -> "
              f"{'PASS' if worst <= tol else 'FAIL'}")

    compare("obs", cpp_obs, ref_obs, OBS_TOL)
    compare("model_raw", cpp_model_raw, ref_model_raw, RAW_TOL)
    compare("history_next", cpp_raw, ref_history, RAW_TOL)
    cpp_target_pol = policy_order(cpp_target)
    compare("leg_target", cpp_target_pol[:, :12], ref_target[:, :12], TARGET_TOL)
    # LAND_WHEEL_DQ prints CONFIG-order wheels 12..15; map them back to the
    # delivered FR,FL,RR,RL wheel order (policy 12..15) before comparing.
    cpp_wheel_full = np.zeros((rows, 16))
    cpp_wheel_full[:, 12:] = cpp_wheel
    compare("wheel_target", policy_order(cpp_wheel_full)[:, 12:],
            ref_target[:, 12:], TARGET_TOL)

    landed_ok = bool(np.array_equal(cpp_landed, ref_landed))
    result["landed"] = {"equal": landed_ok}
    print(f"{'landed':14s} exact match -> {'PASS' if landed_ok else 'FAIL'}")

    # The delivered tape's own front-wheel range, for the deployment brief: the
    # clip is only released at the latch and the policy never asks for much.
    front = np.abs(ref_target[:, 12:14]).max()
    result["tape_front_wheel_target_max"] = float(front)
    result["all_ok"] = bool(all(result[k]["ok"] for k in
                                ("obs", "model_raw", "history_next",
                                 "leg_target", "wheel_target"))
                            and landed_ok)
    print(f"front wheel |target| max in tape: {front:.3f} rad/s")
    print("PARITY:", "PASS" if result["all_ok"] else "FAIL")
    if args.json:
        Path(args.json).write_text(json.dumps(result, indent=2) + "\n")
    return 0 if result["all_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
