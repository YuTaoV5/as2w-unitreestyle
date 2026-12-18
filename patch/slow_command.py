# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Command generator for the slow lane: removes the hard-coded 0.2 m/s dead zone.

``UniformThresholdVelocityCommand._resample_command`` ends with

    self.vel_command_b[env_ids, :2] *= (norm(vel_command_b[env_ids, :2]) > 0.2)

i.e. **every linear command whose norm is at most 0.2 m/s is zeroed**.  That is
sensible for a +-0.8 m/s envelope, but it silently turns a slow lane into a
"stand still" lane: with ``lin_vel_x = +-0.20`` and ``lin_vel_y = +-0.08`` almost
no sample survives, so the policy never sees a slow command and never learns to
track one (measured on ``slow_v1``/``slow_v2``: forward tracking collapsed to
0.08 m/s and yaw stayed exactly 0.00).

This subclass skips that line and applies a much smaller dead zone (default
0.03 m/s) instead.  ``_update_command`` is inherited unchanged, so heading
control, standing environments and the pit-terrain logic all still apply.
"""

from __future__ import annotations

import torch

from robot_lab.tasks.manager_based.locomotion.velocity import mdp as _mdp
from robot_lab.tasks.manager_based.locomotion.velocity.mdp import commands as _cmds


class SlowThresholdVelocityCommand(_cmds.UniformThresholdVelocityCommand):
    """``UniformThresholdVelocityCommand`` with a configurable linear dead zone."""

    def _resample_command(self, env_ids) -> None:
        # call the *grandparent* to bypass the hard-coded 0.2 m/s zeroing
        _mdp.UniformVelocityCommand._resample_command(self, env_ids)
        thr = float(getattr(self.cfg, "slow_lin_threshold", 0.03))
        self.vel_command_b[env_ids, :2] *= (
            torch.norm(self.vel_command_b[env_ids, :2], dim=1) > thr
        ).unsqueeze(1)
