# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **quiet-impact-only** flat task (只保留冲击项，平滑项回到基线).

Causal chain (four 500-it continuation runs, all measured with ``eval/quiet_audit.py``
and the project's ``flat_multicmd_kd1.py`` gate):

  v1 quiet        full quiet set                                   lateral vy 0.30, combo 0.081
  v2 quiet        wheel_scrub dq_ref 1.0 -> 2.0 (1 variable)       lateral vy 0.31  -> scrub ruled out
  v3 balanced     impact_speed -2.5 -> -1.2, force -0.4 -> -0.25   lateral vy 0.30  -> impact terms ruled out
  v4 balancedlift lift target 10 -> 16 mm, ceiling 12 -> 18 mm     lateral vy 0.20  -> lift cap ruled out
                  feet_air_time +2 -> +4                           (and feet_air_time)

Every quiet run also raised the smoothing group.  That is the only remaining
difference, and it is the one that costs the most: lateral motion on wheels is a
fast lift-slide-plant cycle with a measured action-step RMS of 0.77 (vs 0.0008
forward), i.e. exactly what an action-rate penalty damps.

This preset therefore keeps **only** the quiet lane's impact/lift shaping and puts
the smoothing terms back at their baseline values:

    action_rate_l2    -0.10 -> -0.05
    hip_action_rate   -0.6  -> -0.3
    wheel_action_rate -0.8  -> -0.5
    joint_acc_l2      -8e-7 -> -2.5e-7

Unchanged from the quiet lane: lift target 10 mm, ceiling 12 mm @ -6.0,
``wheel_impact_speed`` -2.5, ``wheel_impact_force`` -0.4, ``wheel_scrub`` -0.2 @
dq_ref 2.0, ``airborne`` -2.0, ``feet_air_time`` +2.0, ``contact_forces`` -2.5e-4,
tracking, DR, command envelope.

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietImpact-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.utils import configclass

from .quiet_env_cfg import UnitreeAS2WQuietFlatEnvCfg


@configclass
class UnitreeAS2WQuietImpactEnvCfg(UnitreeAS2WQuietFlatEnvCfg):
    """Impact/lift shaping only; servo smoothness left at the baseline weights."""

    def __post_init__(self):
        super().__post_init__()

        # put the smoothing group back to flat_env_cfg.py values
        self.rewards.action_rate_l2.weight = -0.05
        self.rewards.hip_action_rate.weight = -0.3
        self.rewards.wheel_action_rate.weight = -0.5
        self.rewards.joint_acc_l2.weight = -2.5e-7

        if self.__class__.__name__ == "UnitreeAS2WQuietImpactEnvCfg":
            self.disable_zero_weight_rewards()
