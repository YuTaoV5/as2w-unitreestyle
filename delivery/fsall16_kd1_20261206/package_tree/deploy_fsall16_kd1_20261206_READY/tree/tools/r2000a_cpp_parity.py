"""S3 C++ parity for policy as2w_residual_run2000a (r2000a): run the compiled
as2w_r2000a_replay binary against the DELIVERED sensor tape and compare, frame
by frame, with the recorded obs58 / leg_pos_targets / wheel_vel_targets.

This closes the port loop end-to-end on the C++ side:
  S1  r2000a_parity.py        independent Python + ONNX vs tape  (done, PASS)
  S3  r2000a_cpp_parity.py    compiled C++ controller vs tape    (this tool)

Two comparison modes, both over all 960 frames:

  seeded (GATE)   every frame's low-pass state is injected from the frame's
                  own recorded obs58 (obs[41:53]*0.25 legs, obs[53:57]*12
                  wheels - obs is built BEFORE the filter update, so those
                  slots ARE the true pre-step state). Per-frame semantics,
                  identical in spirit to S1 / the delivered verify_replay.py:
                  it tests obs construction from sensors, the ONNX call and
                  the action wrapper without letting cross-build ONNX noise
                  compound through the recurrent state slots. obs[41:57] is
                  excluded here (it is seeded); obs[0:41] and BOTH target
                  vectors are gated at --tol.

  closed (report)  state injected ONLY at the 16 scenario/tail splices;
                  inside each block the C++ carries its own state through
                  the real step() wrapper. All 58 obs slots and targets are
                  compared, but the verdict is INFORMATIONAL: the recurrent
                  obs[41:53] slots feed the net's output back into the
                  state, so ONNX-runtime build differences (tape was baked
                  by the delivery-side runtime; the C++ links ORT 1.22)
                  can amplify over a 60-frame block even with a perfect
                  port. Compounding there is an ONNX-version property, not
                  a port defect; it is recorded, not gated.

Fixture notes (see r2000a_replay.cpp):
  * The tape stores ang_vel_world; the C++ step() consumes BODY-frame gyro,
    so the fixture rotates it with R^T @ ang_vel_world - exactly what the
    S1 tool does at its line `gyro_b = R.T @ ang_vel_world` (the gravity
    conversion happens inside the C++, from the quaternion, like on the
    robot). An earlier revision of this fixture applied R without the
    transpose and fed world-frame gyro as body gyro: obs[3:6] diverged up
    to ~6 rad/s in tumbling scenarios and the state slots followed.
  * The tape has a hole at every scenario/tail splice (2 per scenario, 16
    total).

Usage (caolin x86 build):
  python3 r2000a_cpp_parity.py --exe <build>/as2w_r2000a_replay \
      --yaml <cpp_deploy>/models/r2000a/deploy.yaml \
      --tape <pkg>/simulation/mujoco/sensor_tape.json \
      [--tol 5e-5] [--report out.json] [--keep-fixture]
"""
import argparse
import datetime
import json
import platform
import subprocess
import sys
import tempfile
from pathlib import Path

OBS_DIM = 58
ACT_DIM = 12
MOTORS = 16
LEGS = 12
WHEELS = 4
SENSOR_OBS_SLOTS = 41          # obs[0:41] are pure sensor/command math
# obs[41:53] = pre-step filtered leg target / 0.25 (LegScale)
# obs[53:57] = pre-step filtered wheel target / 12  (WheelMax)

DEFAULT_TAPE = (Path(__file__).resolve().parents[2] / "as2w-rolling-full-bundle-20261120"
                / "deployment-package" / "simulation" / "mujoco" / "sensor_tape.json")
DEFAULT_YAML = Path(__file__).resolve().parents[1] / "models" / "r2000a" / "deploy.yaml"


def quat_wxyz_to_R(q):
    """wxyz quaternion -> body->world rotation (MuJoCo qpos[3:7] order)."""
    w, x, y, z = (float(v) for v in q)
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def world_to_body(R, v):
    """R^T @ v — the tape's ang_vel_world into body frame, matching the S1
    tool's `gyro_b = R.T @ ang_vel_world` (R is body->world, so the body-frame
    representation is the TRANSPOSE product; R @ v would be wrong)."""
    return [sum(R[c][r] * v[c] for c in range(3)) for r in range(3)]


def is_splice(prev, fr):
    return (prev is None or prev["scenario"] != fr["scenario"]
            or prev["frame"] != fr["frame"] - 1)


def build_fixture_rows(tape, mode):
    """Fixture rows for one mode; returns (scenario_ids, rows, injected)."""
    scenario_ids = {}
    rows = []
    prev = None
    injected = 0
    for fr in tape:
        sid = scenario_ids.setdefault(fr["scenario"], len(scenario_ids))
        s = fr["sensor"]
        inject = mode == "seeded" or is_splice(prev, fr)
        if inject:
            injected += 1
            # True pre-step low-pass state, recoverable from the frame's own
            # recorded obs (obs is built before the filter update).
            inj_leg = [float(v) * 0.25 for v in fr["obs58"][41:53]]
            inj_wheel = [float(v) * 12.0 for v in fr["obs58"][53:57]]
        else:
            inj_leg = [0.0] * LEGS
            inj_wheel = [0.0] * WHEELS
        R = quat_wxyz_to_R(s["quat_wxyz"])
        gyro_b = world_to_body(R, s["ang_vel_world"])
        rows.append([sid, fr["frame"], 1 if inject else 0]
                    + [float(v) for v in s["quat_wxyz"]]
                    + [float(v) for v in gyro_b]
                    + [float(v) for v in s["q16"]]
                    + [float(v) for v in s["dq16"]]
                    + [float(v) for v in s["command"]]
                    + inj_leg + inj_wheel)
        prev = fr
    return scenario_ids, rows, injected


def run_mode(args, tape, scenario_ids, rows, injected, mode):
    """Run the replay binary on one fixture and compare against the tape."""
    with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False,
                                      dir=".", newline="\n") as fh:
        fixture = fh.name
        for row in rows:
            fh.write(" ".join(repr(v) for v in row) + "\n")
    try:
        proc = subprocess.run([args.exe, args.yaml, fixture],
                             capture_output=True, text=True, timeout=600)
        if proc.returncode != 0:
            print(f"R2000A_CPP_PARITY_FAIL: replay exit={proc.returncode} ({mode})")
            print(proc.stderr[-4000:])
            return None
        obs_out, tgt_out = {}, {}
        for line in proc.stdout.splitlines():
            parts = line.split(",")
            if parts[0] == "R2000A_OBS" and len(parts) == 3 + OBS_DIM:
                obs_out[(parts[1], parts[2])] = [float(v) for v in parts[3:]]
            elif parts[0] == "R2000A_TARGET" and len(parts) == 3 + MOTORS + MOTORS:
                tgt_out[(parts[1], parts[2])] = [float(v) for v in parts[3:]]
        if len(obs_out) != len(tape) or len(tgt_out) != len(tape):
            print(f"R2000A_CPP_PARITY_FAIL: parsed obs={len(obs_out)} "
                  f"targets={len(tgt_out)} expected={len(tape)} ({mode})")
            return None

        # seeded mode excludes obs[41:57] (seeded from the tape itself);
        # closed mode checks all 58 slots.
        obs_slots = list(range(SENSOR_OBS_SLOTS)) if mode == "seeded" \
            else list(range(OBS_DIM))
        obs_max = leg_max = wheel_max = 0.0
        obs_bad = leg_bad = wheel_bad = 0
        per_scenario = {}
        first_bad = None
        for fr in tape:
            key = (str(scenario_ids[fr["scenario"]]), str(fr["frame"]))
            mine_obs = obs_out[key]
            rec_obs = [float(v) for v in fr["obs58"]]
            frame_obs_bad = 0
            for i in obs_slots:
                d = abs(mine_obs[i] - rec_obs[i])
                obs_max = max(obs_max, d)
                frame_obs_bad += d > args.tol
            obs_bad += frame_obs_bad
            mine = tgt_out[key]
            mine_leg, mine_wheel = mine[MOTORS:MOTORS + LEGS], mine[MOTORS + LEGS:]
            rec_leg = [float(v) for v in fr["leg_pos_targets"]]
            rec_wheel = [float(v) for v in fr["wheel_vel_targets"]]
            frame_tgt_bad = 0
            for a, b in zip(mine_leg, rec_leg):
                d = abs(a - b)
                leg_max = max(leg_max, d)
                frame_tgt_bad += d > args.tol
            for a, b in zip(mine_wheel, rec_wheel):
                d = abs(a - b)
                wheel_max = max(wheel_max, d)
                frame_tgt_bad += d > args.tol
            leg_bad += frame_tgt_bad
            sc = per_scenario.setdefault(fr["scenario"],
                                         {"obs_max": 0.0, "leg_max": 0.0,
                                          "wheel_max": 0.0, "n": 0})
            sc["n"] += 1
            for i in obs_slots:
                sc["obs_max"] = max(sc["obs_max"], abs(mine_obs[i] - rec_obs[i]))
            sc["leg_max"] = max(sc["leg_max"],
                                max((abs(a - b) for a, b in zip(mine_leg, rec_leg)),
                                    default=0.0))
            sc["wheel_max"] = max(sc["wheel_max"],
                                  max((abs(a - b) for a, b in zip(mine_wheel, rec_wheel)),
                                      default=0.0))
            if first_bad is None and (frame_obs_bad or frame_tgt_bad):
                first_bad = {"scenario": fr["scenario"], "frame": fr["frame"],
                             "obs_bad_slots": frame_obs_bad,
                             "target_bad_slots": frame_tgt_bad}
        slot_span = f"obs[0:{SENSOR_OBS_SLOTS}] (state slots seeded)" if mode == "seeded" \
            else f"obs[0:{OBS_DIM}] (state carried within blocks)"
        stats = {
            "mode": mode,
            "frames_checked": len(tape),
            "state_frames_injected": injected,
            "obs_slots_compared": slot_span,
            "obs58_max_abs_diff": obs_max,
            "obs_violations": obs_bad,
            "leg_target_max_abs_diff": leg_max,
            "leg_target_violations": leg_bad,
            "wheel_target_max_abs_diff": wheel_max,
            "wheel_target_violations": wheel_bad,
            "per_scenario": per_scenario,
        }
        if first_bad:
            stats["first_violating_frame"] = first_bad
        stats["verdict"] = ("PASS" if obs_bad == 0 and leg_bad == 0 and wheel_bad == 0
                            else "FAIL")
        return stats
    finally:
        if not args.keep_fixture:
            try:
                Path(fixture).unlink()
            except OSError:
                pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--exe", required=True, help="as2w_r2000a_replay binary")
    ap.add_argument("--yaml", default=str(DEFAULT_YAML), help="models/r2000a/deploy.yaml")
    ap.add_argument("--tape", default=str(DEFAULT_TAPE), help="delivered sensor_tape.json")
    ap.add_argument("--tol", type=float, default=5e-5,
                    help="max abs diff tolerance (obs and targets)")
    ap.add_argument("--report", default="r2000a_cpp_parity.json")
    ap.add_argument("--keep-fixture", action="store_true")
    args = ap.parse_args()

    tape = json.loads(Path(args.tape).read_text())
    if not isinstance(tape, list) or not tape:
        print("R2000A_CPP_PARITY_FAIL: tape is empty or not a list")
        return 1

    sections = {}
    for mode in ("seeded", "closed"):
        scenario_ids, rows, injected = build_fixture_rows(tape, mode)
        stats = run_mode(args, tape, scenario_ids, rows, injected, mode)
        if stats is None:
            return 1
        sections[mode] = stats

    # Gate: seeded mode only. The closed-loop section is informational (see
    # module docstring): cross-build ONNX noise compounds through the
    # recurrent state slots and is not a port-correctness property.
    ok = sections["seeded"]["verdict"] == "PASS"
    report = {
        "policy": "as2w_residual_run2000a",
        "stage": "S3 C++ tape parity",
        "generated": datetime.datetime.now().isoformat(timespec="seconds"),
        "machine": platform.platform(),
        "python": platform.python_version(),
        "exe": str(Path(args.exe).resolve()),
        "yaml": str(Path(args.yaml).resolve()),
        "tape": str(Path(args.tape).resolve()),
        "tolerance": args.tol,
        "gate": "seeded mode: obs[0:41] + both target vectors, all 960 frames",
        "informational": "closed mode: full-state carry, recurrent-compounding "
                         "sensitive, recorded not gated",
        "seeded": sections["seeded"],
        "closed": sections["closed"],
        "verdict": "PASS" if ok else "FAIL",
    }
    Path(args.report).write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report, indent=2))
    print("R2000A_CPP_PARITY_OK" if ok else "R2000A_CPP_PARITY_FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
