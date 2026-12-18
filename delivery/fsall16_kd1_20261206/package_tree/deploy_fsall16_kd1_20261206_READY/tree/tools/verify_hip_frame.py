#!/usr/bin/env python3
"""Hip-frame verification for the 2026-11-23 r152_measured.map change.

Two independent facts are checked, both derived only from the map files:

1. Physical pose invariance. The stored pose constants in
   deploy/robots/as2w/common/as2w_publish.cpp were measured in the historical
   frame (hip sign -1). When the map declares hip sign +1 the publisher
   negates those four entries (pose_in_map_frame), so the DDS target for the
   same physical pose must be identical under both maps. Checked here on the
   measured factory ai_stand_up pose (the pose the A/FixStand rise lands on;
   the same rule covers t1 / t2-cal / prone / the rise tapes).

2. Policy-loop flip. For the SAME raw DDS angle, the 65-D observation hip
   value and the r4000 hip position target must both change sign, which is
   exactly the "policy hip command -> real hip motion" inversion being fixed.

Never touches DDS or the robot. Usage:
    verify_hip_frame.py [--new config/r152_measured.map]
                        [--old config/archive/r152_measured_hipsign_neg1_20261109.map]
"""
import argparse
import sys
from pathlib import Path


def read_map(path):
    rows = {}
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        f = line.split()
        if not f:
            continue
        if len(f) != 4:
            raise ValueError(f"{path}: bad row {line!r}")
        name, slot, sign, zero = f[0], int(f[1]), int(f[2]), float(f[3])
        if sign not in (-1, 1):
            raise ValueError(f"{path}: sign must be +-1")
        rows[name] = (slot, sign, zero)
    if len(rows) != 16:
        raise ValueError(f"{path}: expected 16 axes, got {len(rows)}")
    return rows


# Measured factory ai_stand_up stand pose, historical frame, BY-TYPE order
# (mirror of make_stand_t2 / models/factorystand/stand_trajectory_official.csv).
FACTORY_POSE = {
    "FL_hip": .15, "FR_hip": -.15, "RL_hip": .15, "RR_hip": -.15,
    "FL_thigh": .60, "FR_thigh": .60, "RL_thigh": .60, "RR_thigh": .60,
    "FL_calf": -1.20, "FR_calf": -1.20, "RL_calf": -1.20, "RR_calf": -1.20,
}


def hip_sign(m):
    return m["FL_hip"][1]


def converted(q, m):
    """pose_in_map_frame: stored (hip -1) frame -> the map's frame."""
    if hip_sign(m) > 0:
        return {k: (-v if k.endswith("_hip") else v) for k, v in q.items()}
    return dict(q)


def raw_cmd(q, m):
    """fill_targets: q_model -> DDS q (sign * q + zero)."""
    return {k: m[k][1] * v + m[k][2] for k, v in q.items()}


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--new", default="config/r152_measured.map")
    p.add_argument("--old", default="config/archive/r152_measured_hipsign_neg1_20261109.map")
    a = p.parse_args()

    new, old = read_map(a.new), read_map(a.old)
    print(f"new map {a.new}: hip sign {hip_sign(new):+d}")
    print(f"old map {a.old}: hip sign {hip_sign(old):+d}")

    # 1. Physical pose invariance.
    raw_new = raw_cmd(converted(FACTORY_POSE, new), new)
    raw_old = raw_cmd(converted(FACTORY_POSE, old), old)
    worst = max((abs(raw_new[k] - raw_old[k]), k) for k in FACTORY_POSE)
    print("\nDDS target for the factory stand (rad):")
    for k in ("FL_hip", "FR_hip", "RL_hip", "RR_hip", "FL_thigh", "FL_calf"):
        print(f"  {k:<9} old {raw_old[k]:+.4f}  new {raw_new[k]:+.4f}")
    if worst[0] > 1e-9:
        print(f"FAIL pose frame: {worst[1]} differs by {worst[0]:.3e}")
        return 1
    print(f"PASS pose frame invariant (max |delta| {worst[0]:.1e})")

    # 2. Policy-loop flip (same raw DDS angle / same policy action).
    raw_q = .10
    obs_old = old["FL_hip"][1] * (raw_q - old["FL_hip"][2])
    obs_new = new["FL_hip"][1] * (raw_q - new["FL_hip"][2])
    action = 1.0                       # r4000: q_model = Defaults(0) + 0.35 * a
    q_model = .35 * action
    tgt_old = old["FL_hip"][1] * q_model + old["FL_hip"][2]
    tgt_new = new["FL_hip"][1] * q_model + new["FL_hip"][2]
    print(f"\nraw FL_hip q={raw_q:+.3f} -> obs old {obs_old:+.3f} / new {obs_new:+.3f}")
    print(f"policy a={action:+.1f} -> DDS target old {tgt_old:+.3f} / new {tgt_new:+.3f}")
    if abs(obs_new + obs_old) > 1e-9 or abs(tgt_new + tgt_old) > 1e-9:
        print("FAIL policy-loop flip")
        return 1
    print("PASS observation and hip command both flip sign")
    return 0


if __name__ == "__main__":
    sys.exit(main())
