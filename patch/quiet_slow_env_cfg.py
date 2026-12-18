# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **slow / no-lift** flat task (低速不抬腿：轮差速转向 + 腿姿挪动).

Why low speed changes the answer
--------------------------------
The first no-lift attempt (``quiet_nolift_env_cfg.py``, 0.5 m/s / 0.45 vy / 0.8 wz)
froze: every turning strategy the starting policy knew needed a lift, and the only
no-lift routes in that envelope were infeasible.  An open-loop physics sweep
(``eval/nolift_feasibility.json``) shows the answer is speed-dependent:

  maneuver (mu 0.55)                  yaw rate    v_fwd    tilt    result
  roll 1 rad/s only                   0           0.080    1.2 deg  quiet, stable
  differential 2.0/1.5 rad/s         -0.016       0.141    2.6 deg  stable
  differential 2.5/1.0 rad/s         -0.059       0.122    9.6 deg  stable
  differential 3.5/1.0 rad/s         -0.124       0.165   19.2 deg  stable
  in-place +-0.4 rad/s (2.5 s ramp)  -0.012       0.000    2.0 deg  stable
  in-place +-2..10 rad/s             -             -        >99 deg  **tips over**

So with the commands pulled down to a slow envelope, **all four wheels can stay on
the ground**: 0.12 rad/s yaw and 0.16 m/s forward are reachable by wheel
differential alone, and in-place turns are stable as long as the differential stays
small and ramps gently.

Design
------
Command envelope (the one substantive change vs every other lane):

    lin_vel_x  +-0.8  -> +-0.20 m/s
    lin_vel_y  +-0.45 -> +-0.08 m/s
    ang_vel_z  +-0.8  -> +-0.15 rad/s
    rel_standing_envs    0.20 -> 0.30

Reward: the no-lift set of ``quiet_nolift_env_cfg.py`` with the lift penalties
softened, because here lifting is *not needed* rather than *forbidden* -- a policy
that can turn without lifting should, but one that is denied every escape route
freezes (measured).  ``grounded_track_ang`` is doubled because wheel differential is
the intended turning mechanism and needs a direct gradient.

    wheel_no_ground        -3.0   (per unloaded wheel)
    wheel_lift_small       -2.0   (FK retraction > 4 mm)
    airborne               -6.0
    grounded_track_lin     +1.5
    grounded_track_ang     +1.5   (was +1.0)
    feet_air_time           0     (no pay for air time)
    feet_height_body        0     (no lift target)
    step_clearance          0
    posture_hold         -0.2,  joint_pos_penalty -0.3  (let the legs shift)
    impact nets kept: wheel_impact_speed -2.5, wheel_impact_force -0.4

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietSlow-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from .quiet_env_cfg import _inject_quiet_gate, _wheel_sensor_cfg
from .quiet_nolift_env_cfg import UnitreeAS2WQuietNoLiftEnvCfg
from .slow_command import SlowThresholdVelocityCommand

#: The slow envelope the physics sweep supports without lifting.
SLOW_VX = 0.18
SLOW_VY = 0.05
SLOW_WZ = 0.08

#: Tracking-kernel width for the slow lane.  The stock value is 0.5 (variance 0.25),
#: which is sized for a +-0.8 m/s envelope.  At a +-0.15 command a *standing* robot
#: already scores exp(-0.15^2/0.25) = 0.914 of the tracking reward, so there is almost
#: no gradient to move -- measured: the first slow run (``slow_v1``) stood still and
#: got 0.00 yaw for a 0.12 rad/s command.  With std = 0.10 the same standing robot
#: scores 0.105 and err = 0.05 scores 0.78, i.e. the kernel is scaled to the envelope.
SLOW_TRACK_STD = 0.10


@configclass
class UnitreeAS2WQuietSlowEnvCfg(UnitreeAS2WQuietNoLiftEnvCfg):
    """Low-speed, four-wheels-down flat task: differential yaw + leg-shift."""

    def __post_init__(self):
        super().__post_init__()

        # ---------------- 1. slow command envelope ------------------------
        # IMPORTANT: the stock command class zeroes every linear command with
        # norm <= 0.2 m/s, which would turn this whole lane into "stand still"
        # (measured: slow_v1/slow_v2 never learned to track).  Swap in the
        # subclass with a 0.03 m/s dead zone.
        self.commands.base_velocity.class_type = SlowThresholdVelocityCommand
        self.commands.base_velocity.slow_lin_threshold = 0.03
        self.commands.base_velocity.ranges.lin_vel_x = (-SLOW_VX, SLOW_VX)
        self.commands.base_velocity.ranges.lin_vel_y = (-SLOW_VY, SLOW_VY)
        self.commands.base_velocity.ranges.ang_vel_z = (-SLOW_WZ, SLOW_WZ)
        self.commands.base_velocity.rel_standing_envs = 0.30

        # ---------------- 2. scale the tracking kernel to the envelope -----
        # (see SLOW_TRACK_STD: with std=0.5 the standing-still reward is ~1.0 here)
        self.rewards.track_lin_vel_xy_exp.params["std"] = SLOW_TRACK_STD
        self.rewards.track_ang_vel_z_exp.params["std"] = SLOW_TRACK_STD
        self.rewards.grounded_track_lin.params["std"] = SLOW_TRACK_STD
        self.rewards.grounded_track_ang.params["std"] = SLOW_TRACK_STD

        # ---------------- 3. soften the no-lift constraint ----------------
        # lifting is unnecessary here, not illegal: a hard wall freezes the
        # policy (measured in nolift_v1), a soft one lets it trade.
        self.rewards.wheel_no_ground.weight = -3.0
        self.rewards.wheel_lift_small.weight = -2.0
        self.rewards.airborne.weight = -6.0

        # ---------------- 4. differential is the turning mechanism --------
        self.rewards.grounded_track_ang.weight = 1.5
        self.rewards.grounded_track_lin.weight = 1.5

        # ---------------- 5. re-inject the gate ---------------------------
        n_gate = _inject_quiet_gate(self.rewards)
        if n_gate < 3:
            raise RuntimeError(f"slow gate injection covered only {n_gate} terms; expected >= 3")

        if self.__class__.__name__ == "UnitreeAS2WQuietSlowEnvCfg":
            self.disable_zero_weight_rewards()
