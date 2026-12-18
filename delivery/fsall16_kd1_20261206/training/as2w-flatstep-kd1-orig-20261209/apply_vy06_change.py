#!/usr/bin/env python3
"""The ONE change of the vy06 lane: lin_vel_y (-0.9, 0.9) -> (-0.6, 0.6).

Saves the pre-edit file into the lane's own output dir (so no new backup file is
created inside the shared config directory, and nothing is deleted). Fails closed
if the expected single occurrence is not found.
"""
from __future__ import annotations

import hashlib
import shutil
from pathlib import Path

CFG = Path(
    "/root/robotlab-refs/robot_lab/source/robot_lab/robot_lab/tasks/manager_based/"
    "locomotion/velocity/config/wheeled/unitree_as2w/flat_env_cfg.py"
)
RUN = Path("/root/gpufree-data/as2w-vy06-20261204")
OLD = "self.commands.base_velocity.ranges.lin_vel_y = (-0.9, 0.9)"
NEW = "self.commands.base_velocity.ranges.lin_vel_y = (-0.6, 0.6)"

src = CFG.read_text()
backup = RUN / "flat_env_cfg.py.pre_vy06"
shutil.copy2(CFG, backup)
print("BACKUP", backup, hashlib.sha256(backup.read_bytes()).hexdigest())

n_old = src.count(OLD)
n_new = src.count(NEW)
if n_old != 1 or n_new != 0:
    raise SystemExit(f"REFUSE: expected exactly one OLD and zero NEW, got old={n_old} new={n_new}")

CFG.write_text(src.replace(OLD, NEW))
after = CFG.read_text()
lines = [i for i, line in enumerate(after.splitlines(), 1) if "ranges.lin_vel_y" in line]
print("PATCH OK: lin_vel_y (-0.9, 0.9) -> (-0.6, 0.6)")
print("sha256_after", hashlib.sha256(after.encode()).hexdigest())
for i in lines:
    print(f"  line {i}: {after.splitlines()[i-1].strip()}")
