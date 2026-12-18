"""S1 parity port for policy as2w_residual_run2000a (r2000a), independent of the
delivered runtime/contract.py implementation.

Recomputes obs58 -> ONNX -> action wrapper from the SENSOR tape alone and compares
frame-by-frame with the recorded values in the delivery package's sensor_tape.json
(C8 fixture). This is our port-understanding check: the numbers follow the manifest.yaml
obs layout and handoff.md contract:

  obs[ 0: 3]  operator command (vx, vy, wz)  [m/s, m/s, rad/s], body frame, as commanded
  obs[ 3: 6]  base angular velocity, BODY frame [rad/s]  (tape stores world frame -> R^T)
  obs[ 6: 9]  projected gravity, BODY frame (unit, z ~= -1 upright)
  obs[ 9:25]  leg angles - defaults (12, by leg FL,FR,RL,RR x hip,thigh,calf); wheels ZEROED
  obs[25:41]  all 16 joint velocities * 0.05 (wheels included)
  obs[41:53]  previous filtered leg target / 0.25
  obs[53:57]  previous filtered wheel target / 12
  obs[57]     constant 0.37

  wrapper: leg_t  <- prev + (clip(action)*0.25 - prev) * (1 - exp(-2*pi*10*dt))
           wheel_t<- prev + (clip(vx/0.086, +/-12) - prev) * (1 - exp(-2*pi*5*dt))
           deadband 0.02 rad/s applied when |vx| < 1e-6
           leg_pos = defaults[:12] + leg_t

Tape boundaries: at scenario splices the previous-frame targets are taken from the
reset semantics (leg_t = q - defaults, wheel 0) and history obs slots 41:57 are not
comparable (true mid-run history), mirroring replay/verify_replay.py's rules.

Usage:
  python r2000a_parity.py [--tape <sensor_tape.json>] [--onnx <policy.onnx>] \
      [--tol-obs 5e-5] [--tol-target 5e-5] [--report <out.json>]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort

# ---- contract constants (manifest.yaml / handoff.md) -------------------------
OBS_DIM = 58
ACT_DIM = 12
DT = 0.02
LEG_KP, LEG_KD = 55.0, 2.0
WHEEL_KD = 2.0
WHEEL_RADIUS = 0.086
WHEEL_MAX = 12.0
LEG_SCALE = 0.25
ALPHA_LEG = 1.0 - math.exp(-2.0 * math.pi * 10.0 * DT)
ALPHA_WHEEL = 1.0 - math.exp(-2.0 * math.pi * 5.0 * DT)
WHEEL_DEADBAND = 0.02
HEIGHT_OBS = 0.37
DQ_SCALE = 0.05
# joint order: legs (FL,FR,RL,RR) x (hip,thigh,calf) then wheels (FL,FR,RL,RR)
JOINT_NAMES = [
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot",
]
DEFAULT_POS = np.array([0.0, 0.8, -1.6] * 4 + [0.0] * 4, dtype=np.float64)

DEFAULT_PKG = (Path(__file__).resolve().parents[2] / "as2w-rolling-full-bundle-20261120"
               / "deployment-package")


def quat_wxyz_to_R(q):
    """wxyz quaternion -> body->world rotation matrix (matches MuJoCo quat order)."""
    w, x, y, z = [float(v) for v in q]
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def build_obs(command, q16, dq16, gyro_b, grav_b, prev_leg_t, prev_wheel_t):
    """58-dim observation, float32 per the delivered build (contract.py casts f32)."""
    q_dev = np.asarray(q16, dtype=np.float32) - DEFAULT_POS.astype(np.float32)
    q_dev[12:] = 0.0                                  # wheels zeroed in obs
    dq = np.asarray(dq16, dtype=np.float32) * np.float32(DQ_SCALE)
    obs = np.concatenate([
        np.asarray(command, dtype=np.float32),
        np.asarray(gyro_b, dtype=np.float32),
        np.asarray(grav_b, dtype=np.float32),
        q_dev,
        dq,
        (np.asarray(prev_leg_t, dtype=np.float32) / np.float32(LEG_SCALE)),
        (np.asarray(prev_wheel_t, dtype=np.float32) / np.float32(WHEEL_MAX)),
        np.array([HEIGHT_OBS], dtype=np.float32),
    ])
    assert obs.shape == (OBS_DIM,), obs.shape
    return obs


def wrap_actions(raw12, prev_leg_t, prev_wheel_t, vx):
    """ONNX 12-dim action -> filtered (leg positions, wheel velocities)."""
    a = np.clip(np.asarray(raw12, dtype=np.float64), -1.0, 1.0)
    leg_t = np.asarray(prev_leg_t, dtype=np.float64) + \
        (a * LEG_SCALE - np.asarray(prev_leg_t, dtype=np.float64)) * ALPHA_LEG
    wheel = np.clip(float(vx) / WHEEL_RADIUS, -WHEEL_MAX, WHEEL_MAX)
    wheel_t = np.asarray(prev_wheel_t, dtype=np.float64) + \
        (wheel - np.asarray(prev_wheel_t, dtype=np.float64)) * ALPHA_WHEEL
    if abs(float(vx)) < 1e-6:
        wheel_t[np.abs(wheel_t) < WHEEL_DEADBAND] = 0.0
    leg_pos = DEFAULT_POS[:12] + leg_t
    return leg_pos, wheel_t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tape", default=str(DEFAULT_PKG / "simulation" / "mujoco" / "sensor_tape.json"))
    ap.add_argument("--onnx", default=str(DEFAULT_PKG / "model" / "as2w_residual_run2000a.onnx"))
    ap.add_argument("--input-name", default="obs")
    ap.add_argument("--output-name", default="actions")
    ap.add_argument("--tol-obs", type=float, default=5e-5)
    ap.add_argument("--tol-target", type=float, default=5e-5)
    ap.add_argument("--report", default="")
    args = ap.parse_args()

    so = ort.SessionOptions()
    so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_EXTENDED
    sess = ort.InferenceSession(args.onnx, so, providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    out_name = sess.get_outputs()[0].name
    if in_name != args.input_name or out_name != args.output_name:
        print(f"NOTE onnx io names: in={in_name!r} out={out_name!r}")

    tape = json.loads(Path(args.tape).read_text(encoding="utf-8"))

    obs_max = 0.0
    leg_max = 0.0
    wheel_max = 0.0
    obs_full_max = 0.0          # consecutive frames only, full 58 slots
    obs_checks = target_checks = 0
    per_scenario = {}
    first_bad = None

    for i, fr in enumerate(tape):
        s = fr["sensor"]
        R = quat_wxyz_to_R(s["quat_wxyz"])
        gyro_b = R.T @ np.asarray(s["ang_vel_world"], dtype=np.float64)
        grav_b = R.T @ np.array([0.0, 0.0, -1.0])
        q16 = np.asarray(s["q16"], dtype=np.float64)
        dq16 = np.asarray(s["dq16"], dtype=np.float64)
        cmd = np.asarray(s["command"], dtype=np.float64)

        prev = tape[i - 1] if i > 0 else None
        consecutive = (prev is not None and prev["scenario"] == fr["scenario"]
                       and prev["frame"] == fr["frame"] - 1)
        if consecutive:
            prev_leg_t = np.asarray(prev["leg_pos_targets"], dtype=np.float64) - DEFAULT_POS[:12]
            prev_wheel_t = np.asarray(prev["wheel_vel_targets"], dtype=np.float64)
        else:
            prev_leg_t = q16[:12] - DEFAULT_POS[:12]
            prev_wheel_t = np.zeros(4)

        obs = build_obs(cmd, q16, dq16, gyro_b, grav_b, prev_leg_t, prev_wheel_t)
        rec_obs = np.asarray(fr["obs58"], dtype=np.float64)
        cmp_obs = obs if consecutive else obs[:41]
        d = float(np.abs(np.asarray(cmp_obs, dtype=np.float64)
                         - (rec_obs if consecutive else rec_obs[:41])).max())
        obs_max = max(obs_max, d)
        if consecutive:
            obs_full_max = max(obs_full_max, d)
        obs_checks += 1

        raw = sess.run(None, {in_name: obs[None, :].astype(np.float32)})[0][0]
        if consecutive:
            leg_pos, wheel_t = wrap_actions(raw, prev_leg_t, prev_wheel_t, cmd[0])
            dl = float(np.abs(leg_pos - np.asarray(fr["leg_pos_targets"], dtype=np.float64)).max())
            dw = float(np.abs(wheel_t - np.asarray(fr["wheel_vel_targets"], dtype=np.float64)).max())
            leg_max = max(leg_max, dl)
            wheel_max = max(wheel_max, dw)
            target_checks += 1
            sc = per_scenario.setdefault(fr["scenario"],
                                          {"obs": 0.0, "leg": 0.0, "wheel": 0.0, "n": 0})
            sc["obs"] = max(sc["obs"], d)
            sc["leg"] = max(sc["leg"], dl)
            sc["wheel"] = max(sc["wheel"], dw)
            sc["n"] += 1
            if first_bad is None and (dl > args.tol_target or dw > args.tol_target):
                first_bad = (fr["scenario"], fr["frame"], dl, dw)

    ok = obs_max < args.tol_obs and leg_max < args.tol_target and wheel_max < args.tol_target
    out = {
        "policy": "as2w_residual_run2000a",
        "port": "python-onnxruntime",
        "onnxruntime": ort.__version__,
        "frames_obs_checked": obs_checks,
        "target_pairs_checked": target_checks,
        "obs_max_abs_diff": obs_max,
        "obs_consecutive_full58_max": obs_full_max,
        "leg_target_max_abs_diff": leg_max,
        "wheel_target_max_abs_diff": wheel_max,
        "tolerances": {"obs": args.tol_obs, "target": args.tol_target},
        "per_scenario": per_scenario,
        "verdict": "PASS" if ok else "FAIL",
    }
    if first_bad:
        out["first_bad_target_frame"] = {"scenario": first_bad[0], "frame": first_bad[1],
                                         "leg": first_bad[2], "wheel": first_bad[3]}
    print(json.dumps(out, indent=2))
    if args.report:
        Path(args.report).write_text(json.dumps(out, indent=2) + "\n", encoding="utf-8")
        print(f"report -> {args.report}")
    print("R2000A_PY_PARITY_OK" if ok else "R2000A_PY_PARITY_FAIL")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
