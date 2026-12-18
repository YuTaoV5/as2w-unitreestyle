# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **acoustic** flat task (仿真声学：电机 + 关节碰撞 + 轮地接触).

This lane optimises a *simulated* acoustic power (``acoustic.py``) instead of the
hand-weighted impact terms of the quiet lane:

    P_ac = 0.30 * motor + 1.00 * contact + 2.00 * self_collision        [au]

with three reward terms so the training log shows which channel dominates.  A hard
tracking hinge (``track_error_hinge``) is added because otherwise the cheapest way to
be quiet is to stand still -- measured on the first attempt (report Sec. 14.2).  The same
coefficients are re-implemented in ``eval/acoustic_eval.py`` for acceptance, so the
optimised quantity and the accepted quantity are the same number.

Priority: quiet first, speed second
-----------------------------------
Two stages, identical except for the commanded envelope, so the speed axis is the
only thing that changes:

  ``UnitreeAS2WAcousticQuietEnvCfg``   (stage A)  vx +-0.40 / vy +-0.30 / wz +-0.50
  ``UnitreeAS2WAcousticSpeedEnvCfg``   (stage B)  vx +-0.80 / vy +-0.45 / wz +-0.80

Stage A is trained first (a quiet gait at a moderate envelope), then stage B
continues from it while pushing the envelope back out.

Both stages replace the stock command class with ``SlowThresholdVelocityCommand``
(0.05 m/s dead zone): the stock one zeroes every linear command with norm <= 0.2 m/s,
which is what created the measured "vy = 0.15 -> 0.00" dead zone in the earlier lanes.

Base: the quiet lane (lift target 10 mm, 12 mm ceiling, impact + scrub terms), so this
lane adds the acoustic objective on top of an already-soft gait rather than starting
from the noisy baseline.
"""

from __future__ import annotations

import os

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from . import acoustic
from .quiet_env_cfg import UnitreeAS2WQuietFlatEnvCfg, _inject_quiet_gate, _wheel_sensor_cfg
from .slow_command import SlowThresholdVelocityCommand

#: common multiplier on the three channel weights (0.30 / 1.00 / 2.00 inside
#: ``acoustic.ACOUSTIC_WEIGHTS``) -- i.e. effective weights -0.6 / -2.0 / -4.0.
ACOUSTIC_SCALE = 2.0

STAGE_A = dict(vx=0.40, vy=0.30, wz=0.50)
STAGE_B = dict(vx=0.80, vy=0.45, wz=0.80)


TRACK_HINGE_WEIGHT = -1.0


def _apply_hinge_env(rewards) -> None:
    """Per-axis hinge-tolerance override from the environment (last writer wins).

    Called at the END of every preset's __post_init__ so that a subclass which pins a
    tolerance (e.g. the lateral lane's vy=0.07) cannot silently override a run-time
    override -- that is exactly what happened on the first R2 launch (the env asked for
    0.05, the saved env.yaml showed 0.07).
    """
    for key, env in (("tol_vx", "AS2W_AC_TOL_VX"), ("tol_vy", "AS2W_AC_TOL_VY"),
                     ("tol_wz", "AS2W_AC_TOL_WZ")):
        if env in os.environ:
            rewards.track_error_hinge.params[key] = float(os.environ[env])


def _add_acoustic_terms(rewards) -> None:
    rewards.track_error_hinge = RewTerm(
        func=acoustic.track_error_hinge,
        weight=TRACK_HINGE_WEIGHT,
        params={"command_name": "base_velocity"},
    )
    rewards.motor_noise = RewTerm(
        func=acoustic.motor_acoustic,
        weight=-ACOUSTIC_SCALE * acoustic.ACOUSTIC_WEIGHTS["motor"],
        params={"asset_cfg": SceneEntityCfg("robot", joint_names=list(acoustic.ALL_NAMES),
                                            preserve_order=True)},
    )
    rewards.contact_noise = RewTerm(
        func=acoustic.contact_acoustic,
        weight=-ACOUSTIC_SCALE * acoustic.ACOUSTIC_WEIGHTS["contact"],
        params={"sensor_cfg": _wheel_sensor_cfg()},
    )
    rewards.self_collision_noise = RewTerm(
        func=acoustic.self_collision_acoustic,
        weight=-ACOUSTIC_SCALE * acoustic.ACOUSTIC_WEIGHTS["self_collision"],
        params={"sensor_cfg": acoustic.self_sensor_cfg()},
    )


@configclass
class UnitreeAS2WAcousticQuietEnvCfg(UnitreeAS2WQuietFlatEnvCfg):
    """Stage A: acoustics-first, moderate envelope."""

    def __post_init__(self):
        super().__post_init__()

        # remove the 0.2 m/s linear dead zone and shrink the envelope
        self.commands.base_velocity.class_type = SlowThresholdVelocityCommand
        self.commands.base_velocity.slow_lin_threshold = 0.05
        self.commands.base_velocity.ranges.lin_vel_x = (-STAGE_A["vx"], STAGE_A["vx"])
        self.commands.base_velocity.ranges.lin_vel_y = (-STAGE_A["vy"], STAGE_A["vy"])
        self.commands.base_velocity.ranges.ang_vel_z = (-STAGE_A["wz"], STAGE_A["wz"])

        _add_acoustic_terms(self.rewards)
        n_gate = _inject_quiet_gate(self.rewards)
        if n_gate < 3:
            raise RuntimeError(f"acoustic gate injection covered only {n_gate} terms")

        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WAcousticQuietEnvCfg":
            self.disable_zero_weight_rewards()


@configclass
class UnitreeAS2WAcousticSpeedEnvCfg(UnitreeAS2WAcousticQuietEnvCfg):
    """Stage B: same acoustic pressure, full speed envelope."""

    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.ranges.lin_vel_x = (-STAGE_B["vx"], STAGE_B["vx"])
        self.commands.base_velocity.ranges.lin_vel_y = (-STAGE_B["vy"], STAGE_B["vy"])
        self.commands.base_velocity.ranges.ang_vel_z = (-STAGE_B["wz"], STAGE_B["wz"])

        _apply_hinge_env(self.rewards)

        if self.__class__.__name__ == "UnitreeAS2WAcousticSpeedEnvCfg":
            self.disable_zero_weight_rewards()


@configclass
class UnitreeAS2WAcousticTrackEnvCfg(UnitreeAS2WAcousticSpeedEnvCfg):
    """Stage C: same physics/objective as B, tighter tracking tolerance.

    Why: stage B met the acoustic gates but measured lateral 0.28 m/s (gate 0.30) and a
    dead zone for small lateral commands (vy 0.15 -> 0.00).  Both come from the hinge
    tolerance (0.12 m/s): an error of 0.1 is *inside* the dead band, so standing still
    costs nothing.  Stage C is a single-variable change of that tolerance, 0.12 -> 0.07
    (yaw 0.10 -> 0.07), so small errors are no longer free.
    """

    def __post_init__(self):
        super().__post_init__()
        # keep stage C reproducible: it tightened all three bands
        self.rewards.track_error_hinge.params["tol_vx"] = 0.07
        self.rewards.track_error_hinge.params["tol_vy"] = 0.07
        self.rewards.track_error_hinge.params["tol_wz"] = 0.07

        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WAcousticTrackEnvCfg":
            self.disable_zero_weight_rewards()


@configclass
class UnitreeAS2WAcousticFastEnvCfg(UnitreeAS2WAcousticSpeedEnvCfg):
    """Stage D: widen ONLY the forward axis to +-1.2 m/s.

    Measured before training: the stage-B weight already runs at 1.0-1.2 m/s with
    **zero wheel impacts** (the contact channel is exactly 0) and acoustic power equal
    to the baseline's (the rolling motor noise is speed-driven, not gait-driven), but
    its forward tracking decays to ~85 % there because stage B never saw those commands.
    This stage is a pure speed-capability top-up: vx +-0.8 -> +-1.2, everything else
    (vy/wz envelope, hinge tolerance 0.12, acoustic weights) unchanged.
    """

    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.ranges.lin_vel_x = (-1.2, 1.2)

        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WAcousticFastEnvCfg":
            self.disable_zero_weight_rewards()


@configclass
class UnitreeAS2WAcousticLatEnvCfg(UnitreeAS2WAcousticSpeedEnvCfg):
    """Stage E: tighten ONLY the lateral band (vy 0.12 -> 0.07), keep vx/wz at B.

    Hypothesis from stage C: its turn-noise regression (-1.8 -> -1.0 dB) came from
    tightening the *yaw* tolerance, not from the lateral one.  If true, this lane buys
    C's lateral speed (0.28 -> ~0.31) without paying C's turn cost.
    """

    def __post_init__(self):
        super().__post_init__()
        self.rewards.track_error_hinge.params["tol_vy"] = 0.07

        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WAcousticLatEnvCfg":
            self.disable_zero_weight_rewards()


@configclass
class UnitreeAS2WAcousticLatFastEnvCfg(UnitreeAS2WAcousticLatEnvCfg):
    """Stage F: stage E (tight lateral band) plus the stage-D forward widening.

    Stage E bought lateral capability (0.28 -> 0.33 m/s, lowest lateral impact force of
    all lanes) but its forward tracking dropped to 0.46 at a 0.5 command.  Stage D had
    shown that widening the forward command range restores it without adding impacts
    (the contact channel stays exactly 0 in pure forward).  This stage combines the two.
    """

    def __post_init__(self):
        super().__post_init__()
        self.commands.base_velocity.ranges.lin_vel_x = (-1.2, 1.2)

        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WAcousticLatFastEnvCfg":
            self.disable_zero_weight_rewards()
