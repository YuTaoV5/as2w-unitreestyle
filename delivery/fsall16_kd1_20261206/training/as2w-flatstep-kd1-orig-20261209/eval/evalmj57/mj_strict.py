"""Minimal 57-dim single-frame adapter around the [d16] flatstep MuJoCo runner.

WHY: the kd1 flat policy (fsall16_kd1 / model_6800.pt) consumes ONE 57-dim frame
and the shipped contract is obs57 -> act16.  The Track2 HIM harness in
mj_strict_flatstep.py is the 342 = 6x57 history version.  This file only changes
the observation assembly (single frame, no history) and forces the wheel-dq
observation ON, because the kd1 contract obs[25:41] is "joint_vel * 0.05 (wheels
included)".

Everything else (PD/servo contract, gains, default pose, scene, mesh, physics)
inherits verbatim from mj_strict_flatstep.py (sha recorded by the runner).
DO NOT use this for a 342-input policy.
"""
import numpy as np

import mj_strict_flatstep as _base

ACTION_ORDER = _base.ACTION_ORDER
WHEELS = _base.WHEELS


class StrictMujoco(_base.StrictMujoco):
    def __init__(self, xml, policy_onnx=None, seed=0, order=None, servo=False):
        super().__init__(xml, policy_onnx, seed=seed, order=order, servo=servo)
        # kd1 obs57: joint_vel over all 16 joints (wheels included), signed
        self.wheel_feedback = True

    def build_obs(self, cmd):
        # ONE frame, no history: the shipped fsall16_kd1 ONNX input is (N, 57)
        return np.ascontiguousarray(self.frame(cmd)[None], dtype=np.float32)

    def reset_history(self):
        return None
