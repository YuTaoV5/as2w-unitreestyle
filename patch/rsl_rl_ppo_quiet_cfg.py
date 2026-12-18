# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""rsl_rl runner configuration for the quiet-flat lane.

Identical network / optimiser / seed handling to ``UnitreeAS2WFlatPPORunnerCfg``
(so the ``model_6800.pt`` checkpoint loads strict), with two lane-local settings:

* ``save_interval = 50`` -- the lane is short (a few hundred iterations of
  continuation), so checkpoints must be dense enough to pick by behaviour.
* ``experiment_name = "unitree_as2w_flat_quiet"`` -- keeps TensorBoard and the
  run directory out of the original flat lane.
"""

from isaaclab.utils import configclass

from .rsl_rl_ppo_cfg import UnitreeAS2WFlatPPORunnerCfg


@configclass
class UnitreeAS2WQuietFlatPPORunnerCfg(UnitreeAS2WFlatPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "unitree_as2w_flat_quiet"
        self.save_interval = 50
        self.max_iterations = 5000
