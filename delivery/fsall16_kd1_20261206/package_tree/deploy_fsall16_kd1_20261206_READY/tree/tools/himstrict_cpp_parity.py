#!/usr/bin/env python3
"""Generate the C++ replay fixture for the HIMSTRICT controller.

Reads the delivered replay/tape_contract.json (200 frames, 4 segments:
zero/fwd/rev/yaw+) and renders a whitespace CSV fixture consumed by
deploy/robots/as2w/himstrict/himstrict_replay.cpp:

  reset(1) quat_wxyz(4) gyro_body(3) cmd(3) q16(16) dq16(16)
  expected_obs(342) expected_raw(16) leg_target(12) wheel_dq(4)

The HIMSTRICT controller has no hidden filter state, so the replay drives the
real step() path with no state injection; the expected columns are compared
against the C++ output inside the replay binary. The leading `reset` flag is 1
on the first row of each tape segment (zero/fwd/rev/yaw+): the delivered tape
restarts the observation history at every segment boundary (all 6 frames equal
the current frame, last_action = 0), and the replay re-arms the controller on
those rows to reproduce the reset semantics.

Usage:  python himstrict_cpp_parity.py <tape_contract.json> <out_fixture.csv>
"""
import json
import sys


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    tape = json.load(open(sys.argv[1]))
    rows = tape["rows"]
    with open(sys.argv[2], "w") as out:
        prev_seg = None
        for r in rows:
            reset = 1 if r["seg"] != prev_seg else 0
            prev_seg = r["seg"]
            quat = r["quat_wxyz"]
            gyro = r["ang_vel_body"]
            cmd = r["cmd"]
            q = r["q"]
            dq = r["dq"]
            obs = r["obs"]
            raw = r["raw_action"]
            leg_q = r["leg_target"][:12]
            wheel_dq = r["wheel_target"][12:]
            assert len(quat) == 4 and len(gyro) == 3 and len(cmd) == 3
            assert len(q) == 16 and len(dq) == 16
            assert len(obs) == 342 and len(raw) == 16
            assert len(leg_q) == 12 and len(wheel_dq) == 4
            vals = [reset] + list(quat) + list(gyro) + list(cmd) + list(q) \
                + list(dq) + list(obs) + list(raw) + list(leg_q) + list(wheel_dq)
            out.write(" ".join(f"{float(v):.9g}" for v in vals) + "\n")
    print(f"HIMSTRICT_FIXTURE rows={len(rows)} -> {sys.argv[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
