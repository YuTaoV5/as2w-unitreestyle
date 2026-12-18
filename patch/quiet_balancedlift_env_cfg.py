# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **quiet-balanced-lift** flat task (放松抬腿限制的折中档).

Why this preset exists (the causal chain, all measured)
-------------------------------------------------------
Three 500-it continuation runs isolate what actually costs lateral authority:

  v1 quiet          impact_speed -2.5, scrub dq_ref 1.0, window 3 s  -> lateral vy 0.30, F p95 295 N
  v2 quiet          scrub dq_ref 1.0 -> 2.0 (single variable)          -> lateral vy 0.31, F p95 303 N
  v3 balanced       impact -1.2, force -0.25, window 2 s, air 4.0     -> lateral vy 0.30, F p95 398 N

v2 rules out ``wheel_scrub``; v3 rules out the impact terms (relaxing them *raised*
the force and did not move ``vy`` at all).  What all three share is the **lift
restriction**: ``feet_height_body`` target 10 mm and the 12 mm ceiling at -6.0.
Moving sideways on wheels needs a real lift-and-plant shuffle, so that is the knob.

This preset therefore keeps the impact/smoothness terms of the quiet lane (so the
landing is still charged) and relaxes only the lift restriction:

    feet_height_body target   10  -> 16 mm
    wheel_lift_ceiling cap    12  -> 18 mm, weight -6.0 -> -4.0
    gate lift_target          10  -> 16 mm
    gate lift_target_min       8  -> 10 mm
    gate clearance_m           6  ->  8 mm
    gate step_window_s         3  ->  2 s
    feet_air_time             +2  -> +4.0

Unchanged: ``wheel_impact_speed`` -2.5, ``wheel_impact_force`` -0.4,
``wheel_scrub`` -0.2 @ dq_ref 2.0, ``airborne`` -2.0, action/joint smoothing,
tracking, DR, command envelope.

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietBalancedLift-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.utils import configclass

from . import quiet
from .quiet_env_cfg import LIFT_TARGET_M, UnitreeAS2WQuietFlatEnvCfg, _inject_quiet_gate

LIFT_TARGET_LIFT_M = 0.016
LIFT_CEILING_LIFT_M = 0.018

#: Same gate as the quiet lane, with the lift restriction relaxed and the step
#: window back to the original 2 s.
BALANCED_LIFT_GATE = dict(quiet.QUIET_GATE)
BALANCED_LIFT_GATE.update(
    lift_target=LIFT_TARGET_LIFT_M,
    lift_target_min=0.010,
    clearance_m=0.008,
    step_window_s=2.0,
)


@configclass
class UnitreeAS2WQuietBalancedLiftEnvCfg(UnitreeAS2WQuietFlatEnvCfg):
    """Quiet landings, but with the lift height lateral motion needs."""

    def __post_init__(self):
        super().__post_init__()

        # --- the one mechanism that costs lateral authority: the lift cap ---
        self.rewards.feet_height_body.params["lift_target"] = LIFT_TARGET_LIFT_M
        self.rewards.wheel_lift_ceiling.weight = -4.0
        self.rewards.wheel_lift_ceiling.params["cap_m"] = LIFT_CEILING_LIFT_M
        # keep a bit more incentive to take a real step
        self.rewards.feet_air_time.weight = 4.0

        # re-inject the gate (the parent injected QUIET_GATE with the 10 mm target)
        n_gate = _inject_quiet_gate(self.rewards, gate=BALANCED_LIFT_GATE)
        if n_gate < 6:
            raise RuntimeError(f"balanced-lift gate injection covered only {n_gate} terms; expected >= 6")

        if self.__class__.__name__ == "UnitreeAS2WQuietBalancedLiftEnvCfg":
            self.disable_zero_weight_rewards()
