#!/usr/bin/env python3
"""Generate the C++ replay fixture for the STAIR20 controller.

Reads the delivered replay/tape_contract.json (180 frames: 60 settle at
cmd 0.0 + 120 climb at cmd 0.4) and renders a whitespace CSV fixture consumed
by deploy/robots/as2w/stair20/stair20_replay.cpp:

  reset(1) quat_wxyz(4) gyro_body(3) cmd(3) q16(16) dq16(16)
  expected_obs(342) expected_raw(16) leg_target(12) wheel_dq(4)

The STAIR20 controller has no hidden filter state, so the replay drives the
real step() path with no state injection; the expected columns are compared
against the C++ output inside the replay binary.

reset = 1 on the FIRST row only. The delivered tape is ONE episode: its
observation history starts at row 0 and CONTINUES across the settle -> climb
command step (runtime/verify_offline.py pushes history at every row and never
re-initialises it at the segment boundary), so the replay must not re-arm there
either.

Usage:  python stair20_cpp_parity.py <tape_contract.json> <out_fixture.csv>
"""
import json
import sys


def main() -> int:
    if len(sys.argv) != 3:
        print(__doc__)
        return 2
    tape = json.load(open(sys.argv[1], encoding="utf-8"))
    rows = tape["rows"]
    with open(sys.argv[2], "w", encoding="utf-8") as out:
        for i, r in enumerate(rows):
            reset = 1 if i == 0 else 0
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
    print(f"STAIR20_FIXTURE rows={len(rows)} -> {sys.argv[2]}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
