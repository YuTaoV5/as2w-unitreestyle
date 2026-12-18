# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **floor-acoustic + S-curve** flat task (地板随载重发声 + 关节 jerk 受限).

Three changes vs the acoustic lane (``quiet_acoustic_env_cfg``):

1. **Floor channel** (``floor_load_variation``): the floor radiates when the load on it
   *changes* -- squared per-step normal-force change summed over the four wheels.  This
   is the channel the earlier model was missing: it catches rolling load transfer as well
   as landings, which is what "地板随载重变化会发出声音" means physically.
2. **S-curve shaping** (``action_jerk_l2``): penalise the second difference of the leg
   commands, i.e. the step in acceleration.  The deployment feeds actions straight to the
   position servo, so this is the reward-level way to obtain jerk-limited (S-curve)
   joint acceleration without changing the control path.
3. **Smaller joint action changes**: ``action_rate_l2`` and ``hip_action_rate`` are
   tightened, ``action_jerk_l2`` is added.

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietFloor-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from . import acoustic
from .quiet_acoustic_env_cfg import UnitreeAS2WAcousticLatEnvCfg, _apply_hinge_env, _inject_quiet_gate
from .quiet_env_cfg import _wheel_sensor_cfg

FLOOR_SCALE = 2.0       # effective weight -2.0 on the load-variation channel
JERK_WEIGHT = -0.35


@configclass
class UnitreeAS2WQuietFloorEnvCfg(UnitreeAS2WAcousticLatEnvCfg):
    def __post_init__(self):
        super().__post_init__()

        self.rewards.floor_load = RewTerm(
            func=acoustic.floor_load_variation,
            weight=-FLOOR_SCALE,
            params={"sensor_cfg": _wheel_sensor_cfg()},
        )
        self.rewards.action_jerk = RewTerm(
            func=acoustic.action_jerk_l2,
            weight=JERK_WEIGHT,
            params={"asset_cfg": SceneEntityCfg("robot")},
        )
        # smaller joint action changes
        self.rewards.action_rate_l2.weight = -0.15
        self.rewards.hip_action_rate.weight = -0.8

        _inject_quiet_gate(self.rewards)
        _apply_hinge_env(self.rewards)
        if self.__class__.__name__ == "UnitreeAS2WQuietFloorEnvCfg":
            self.disable_zero_weight_rewards()
