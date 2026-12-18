# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **quiet-balanced** flat task (静音/横向能力折中档).

Same lane as :class:`UnitreeAS2WQuietFlatEnvCfg`, with the two impact terms and
the gait bias relaxed and the step gate back to the original 2 s window.  It
exists because the quiet lane's price is lateral authority (measured: lateral
``mean_vy`` 0.38 -> 0.30 m/s, combo vy 0.171 -> 0.081) and the cause is intrinsic
-- moving sideways on wheels *requires* the lift-and-plant cycle that the impact
terms make expensive.  ``wheel_scrub`` was ruled out as the cause by the
single-variable v2 run (dq_ref 1.0 -> 2.0 moved lateral only 0.30 -> 0.31).

What changes vs the quiet lane (4 knobs, all in the same direction):

    wheel_impact_speed   -2.5  -> -1.2
    wheel_impact_force   -0.4  -> -0.25
    feet_air_time        +2.0  -> +4.0
    gate.step_window_s    3.0  ->  2.0

Everything else (lift target 10 mm, lift ceiling 12 mm @ -6.0, scrub -0.2 @
dq_ref 2.0, airborne -2.0, smoothing terms, tracking, DR, command envelope) is
inherited unchanged.

Task id: ``RobotLab-Isaac-Velocity-Flat-QuietBalanced-Unitree-AS2W-v0``.
"""

from __future__ import annotations

from isaaclab.utils import configclass

from . import quiet
from .quiet_env_cfg import UnitreeAS2WQuietFlatEnvCfg, _inject_quiet_gate

#: Same gate as the quiet lane, but the "a step is overdue" window goes back to
#: the original 2 s, so lateral/turning commands are asked for a lift sooner.
BALANCED_GATE = dict(quiet.QUIET_GATE)
BALANCED_GATE["step_window_s"] = 2.0


@configclass
class UnitreeAS2WQuietBalancedEnvCfg(UnitreeAS2WQuietFlatEnvCfg):
    """Quiet flat task with the lateral-authority cost traded back in."""

    def __post_init__(self):
        super().__post_init__()

        # relax the impact penalties (the term that costs lateral authority)
        self.rewards.wheel_impact_speed.weight = -1.2
        self.rewards.wheel_impact_force.weight = -0.25
        # keep a bit more incentive to take a real step
        self.rewards.feet_air_time.weight = 4.0

        # re-inject the gate: the parent injected QUIET_GATE (3 s window)
        n_gate = _inject_quiet_gate(self.rewards, gate=BALANCED_GATE)
        if n_gate < 6:
            raise RuntimeError(f"balanced gate injection covered only {n_gate} terms; expected >= 6")

        if self.__class__.__name__ == "UnitreeAS2WQuietBalancedEnvCfg":
            self.disable_zero_weight_rewards()
