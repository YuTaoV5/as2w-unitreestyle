# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **no-lift** flat task (不抬腿：四轮常压地，轮差速转向 + 腿姿挪动位移).

Why this is a different lane and not a "quieter quiet lane"
-----------------------------------------------------------
The quiet lane (``quiet_env_cfg.py``) kept the stepping gait and made each landing
softer.  The instructions here are the opposite: **no wheel may leave the ground**.
Turning is done with left/right **wheel differential**, and translation comes from
the wheels rolling plus the legs shifting the body over the planted wheels ("挪腿").

That deletes the entire impact class of noise by construction (no flight phase ->
no touchdown -> no 564 N spikes), so the reward structure has to be rebuilt rather
than retuned:

removed (they *pay* for lifting)
    ``feet_air_time``            +8.0 -> 0
    ``feet_air_time_variance``   -3.0 -> 0   (meaningless with no flight phase)
    ``feet_height_body``         -5.0 -> 0   (its target is a lift height)
    ``step_clearance``           -2.0 -> 0   (charges for "a step is overdue")
    ``wheel_scrub``              -0.2 -> 0   (dq changes ARE the differential steering)

added
    ``wheel_no_ground``        NEW, -4.0   per unloaded wheel (0..4)
    ``wheel_lift_small``       NEW, -4.0   FK retraction above a 4 mm deadband
    ``airborne``               -8.0        (was -2.0) all four wheels off the ground
    ``grounded_track_lin``     NEW, +1.5   tracking credit while all wheels are loaded
    ``grounded_track_ang``     NEW, +1.0   same for yaw (wheel differential)

relaxed (they block the leg motion "挪腿" needs)
    ``posture_hold``           -0.5  -> -0.2   (max joint deviation from the stance)
    ``joint_pos_penalty``      -1.0  -> -0.3   (L2 deviation while moving)

kept from the quiet lane (safety nets; with no flight phase they should sit at ~0)
    ``wheel_impact_speed`` -2.5, ``wheel_impact_force`` -0.4, ``contact_forces`` -2.5e-4,
    ``action_rate_l2`` -0.10, ``hip_action_rate`` -0.6, ``wheel_action_rate`` -0.8,
    ``joint_acc_l2`` -8e-7, lift target 10 mm / gate as the quiet lane.

Known provenance caveat: the Dec-8 P3 source tree this lane runs on has **no
``calf_hold`` / ``hip_hold``** terms (the Dec-6 ``env.yaml`` of the starting
checkpoint had -8.0 / -12.0).  That makes the legs *less* posture-constrained here,
which is what "挪腿" needs, but it means this is not a bit-exact continuation of
the original MDP -- only of the weights.

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietNoLift-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from . import quiet
from .quiet_env_cfg import UnitreeAS2WQuietFlatEnvCfg, _inject_quiet_gate, _wheel_sensor_cfg, WHEELS


@configclass
class UnitreeAS2WQuietNoLiftEnvCfg(UnitreeAS2WQuietFlatEnvCfg):
    """Four wheels stay loaded: differential steering + leg-shift translation."""

    def __post_init__(self):
        super().__post_init__()

        # ---------------- 1. delete every incentive to lift ----------------
        self.rewards.feet_air_time.weight = 0.0
        self.rewards.feet_air_time_variance.weight = 0.0
        self.rewards.feet_height_body.weight = 0.0
        self.rewards.step_clearance.weight = 0.0
        self.rewards.wheel_scrub.weight = 0.0

        # ---------------- 2. charge for leaving the ground ---------------
        self.rewards.wheel_no_ground = RewTerm(
            func=quiet.wheel_no_ground,
            weight=-4.0,
            params={"sensor_cfg": _wheel_sensor_cfg()},
        )
        self.rewards.wheel_lift_small = RewTerm(
            func=quiet.wheel_lift_small,
            weight=-4.0,
            params={"asset_cfg": SceneEntityCfg("robot"), "deadband_m": 0.004, "ref_m": 0.004},
        )
        self.rewards.airborne.weight = -8.0

        # ---------------- 3. pay for tracking while grounded --------------
        self.rewards.grounded_track_lin = RewTerm(
            func=quiet.grounded_track_lin,
            weight=1.5,
            params={
                "command_name": "base_velocity",
                "sensor_cfg": _wheel_sensor_cfg(),
                "std": 0.5,
                "gate_frac": 0.5,
            },
        )
        self.rewards.grounded_track_ang = RewTerm(
            func=quiet.grounded_track_ang,
            weight=1.0,
            params={
                "command_name": "base_velocity",
                "sensor_cfg": _wheel_sensor_cfg(),
                "std": 0.5,
                "gate_frac": 0.5,
            },
        )

        # ---------------- 4. let the legs move (挪腿) ---------------------
        self.rewards.posture_hold.weight = -0.2
        self.rewards.joint_pos_penalty.weight = -0.3

        # gate must not inject the quiet "lifted" bookkeeping into anything that
        # still reads it (posture_hold / stand_still / joint_pos_penalty use A only)
        n_gate = _inject_quiet_gate(self.rewards)
        if n_gate < 3:
            raise RuntimeError(f"no-lift gate injection covered only {n_gate} terms; expected >= 3")

        if self.__class__.__name__ == "UnitreeAS2WQuietNoLiftEnvCfg":
            self.disable_zero_weight_rewards()
