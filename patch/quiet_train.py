#!/usr/bin/env python
"""Entry point for the quiet-flat lane.

Why this wrapper exists
----------------------
``robot_lab`` is not pip-installed in the IsaacLab venv on P3 (the source tree is a
plain checkout at ``/home/robot/robotlab-p3-20261208/source/robot_lab``).  Isaac
Lab's unified ``train.py`` only auto-discovers tasks through the
``isaaclab.tasks`` *entry points* of an installed package, so a bare
``PYTHONPATH=<checkout> train.py --task RobotLab-...`` finds no spec.

This wrapper imports the task package (which registers every ``RobotLab-*`` gym
id) and then hands the rest of the CLI to the same ``run_train_cli`` that
``scripts/reinforcement_learning/train.py`` uses, so behaviour is identical to
the documented entry point -- it just does the registration step explicitly.

Usage
-----
    PYTHONPATH=<robot_lab checkout> python quiet_train.py --rl_library rsl_rl \\
        --task RobotLab-Isaac-Velocity-Flat-Unitree-AS2W-v0 ...
"""

import sys

# Warp captures ``enable_backward`` when a module is created, which happens at
# import time, so it has to be set before importing anything that defines Warp
# kernels (same reason as Isaac Lab's own train.py).
import warp as wp

wp.config.enable_backward = False

import robot_lab.tasks  # noqa: E402,F401  -- registers RobotLab-* gym ids


def main() -> int:
    from isaaclab_rl.entrypoints import run_train_cli

    return run_train_cli(sys.argv[1:])


if __name__ == "__main__":
    from torch.distributed.elastic.multiprocessing.errors import record

    raise SystemExit(record(main)())
