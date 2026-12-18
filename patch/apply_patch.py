#!/usr/bin/env python3
"""Install the quiet-flat lane into the private robot_lab clone.

Copies ``quiet.py`` / ``quiet_env_cfg.py`` into the AS2-W config package, the
runner cfg into ``agents/``, and appends the gym registration to the package
``__init__.py``.  Fails closed if the expected anchor is missing or if the
registration already exists (so it can be re-run safely).

Everything it writes is recorded with a sha256 in ``PATCH_MANIFEST.json``.
"""

from __future__ import annotations

import hashlib
import json
import shutil
from pathlib import Path

HERE = Path(__file__).resolve().parent
CLONE = Path("/home/robot/as2w-quiet-flat-20261210/robot_lab_quiet")
PKG = CLONE / "robot_lab/tasks/manager_based/locomotion/velocity/config/wheeled/unitree_as2w"

TASK_ID = "RobotLab-Isaac-Velocity-Flat-Quiet-Unitree-AS2W-v0"
TASK_ID_BAL = "RobotLab-Isaac-Velocity-Flat-QuietBalanced-Unitree-AS2W-v0"
TASK_ID_LIFT = "RobotLab-Isaac-Velocity-Flat-QuietBalancedLift-Unitree-AS2W-v0"
TASK_ID_IMPACT = "RobotLab-Isaac-Velocity-Flat-QuietImpact-Unitree-AS2W-v0"
TASK_ID_NOLIFT = "RobotLab-Isaac-Velocity-Flat-QuietNoLift-Unitree-AS2W-v0"
TASK_ID_SLOW = "RobotLab-Isaac-Velocity-Flat-QuietSlow-Unitree-AS2W-v0"
TASK_ID_ACQ = "RobotLab-Isaac-Velocity-Flat-AcousticQuiet-Unitree-AS2W-v0"
TASK_ID_ACS = "RobotLab-Isaac-Velocity-Flat-AcousticSpeed-Unitree-AS2W-v0"
TASK_ID_ACT = "RobotLab-Isaac-Velocity-Flat-AcousticTrack-Unitree-AS2W-v0"
TASK_ID_ACF = "RobotLab-Isaac-Velocity-Flat-AcousticFast-Unitree-AS2W-v0"
TASK_ID_ACL = "RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0"
TASK_ID_ALF = "RobotLab-Isaac-Velocity-Flat-AcousticLatFast-Unitree-AS2W-v0"
TASK_ID_QFL = "RobotLab-Isaac-Velocity-Flat-QuietFloor-Unitree-AS2W-v0"

REGISTRATION = '''

# ---------------------------------------------------------------------------
# Quiet-flat lane (2026-12-10).  Additive: the flat/rough/obstacle/spin tasks
# above are untouched.  See quiet_env_cfg.py for the 12 reward-only deltas.
# ---------------------------------------------------------------------------
gym.register(
    id="RobotLab-Isaac-Velocity-Flat-Quiet-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_env_cfg:UnitreeAS2WQuietFlatEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietBalanced-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_balanced_env_cfg:UnitreeAS2WQuietBalancedEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietBalancedLift-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_balancedlift_env_cfg:UnitreeAS2WQuietBalancedLiftEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietImpact-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_impact_env_cfg:UnitreeAS2WQuietImpactEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietNoLift-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_nolift_env_cfg:UnitreeAS2WQuietNoLiftEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietSlow-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_slow_env_cfg:UnitreeAS2WQuietSlowEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticQuiet-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticQuietEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticSpeed-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticSpeedEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticTrack-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticTrackEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticFast-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticFastEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticLatEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-AcousticLatFast-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_acoustic_env_cfg:UnitreeAS2WAcousticLatFastEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)

gym.register(
    id="RobotLab-Isaac-Velocity-Flat-QuietFloor-Unitree-AS2W-v0",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.quiet_floor_env_cfg:UnitreeAS2WQuietFloorEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}.rsl_rl_ppo_quiet_cfg:UnitreeAS2WQuietFlatPPORunnerCfg",
    },
)
'''


def sha(path: Path) -> str:
    h = hashlib.sha256()
    h.update(path.read_bytes())
    return h.hexdigest()


def install(src: Path, dst: Path) -> dict:
    shutil.copy2(src, dst)
    return {"path": str(dst), "bytes": dst.stat().st_size, "sha256": sha(dst)}


def main() -> int:
    for name in ("quiet.py", "quiet_env_cfg.py", "quiet_balanced_env_cfg.py",
                 "quiet_balancedlift_env_cfg.py", "quiet_impact_env_cfg.py",
                 "quiet_nolift_env_cfg.py", "quiet_slow_env_cfg.py", "slow_command.py",
                 "acoustic.py", "quiet_acoustic_env_cfg.py", "quiet_floor_env_cfg.py"):
        if not (HERE / name).is_file():
            raise SystemExit(f"REFUSE: missing patch source {HERE / name}")

    files = []
    files.append(install(HERE / "quiet.py", PKG / "quiet.py"))
    files.append(install(HERE / "quiet_env_cfg.py", PKG / "quiet_env_cfg.py"))
    files.append(install(HERE / "quiet_balanced_env_cfg.py", PKG / "quiet_balanced_env_cfg.py"))
    files.append(install(HERE / "quiet_balancedlift_env_cfg.py", PKG / "quiet_balancedlift_env_cfg.py"))
    files.append(install(HERE / "quiet_impact_env_cfg.py", PKG / "quiet_impact_env_cfg.py"))
    files.append(install(HERE / "quiet_nolift_env_cfg.py", PKG / "quiet_nolift_env_cfg.py"))
    files.append(install(HERE / "quiet_slow_env_cfg.py", PKG / "quiet_slow_env_cfg.py"))
    files.append(install(HERE / "slow_command.py", PKG / "slow_command.py"))
    files.append(install(HERE / "acoustic.py", PKG / "acoustic.py"))
    files.append(install(HERE / "quiet_acoustic_env_cfg.py", PKG / "quiet_acoustic_env_cfg.py"))
    files.append(install(HERE / "quiet_floor_env_cfg.py", PKG / "quiet_floor_env_cfg.py"))
    files.append(install(HERE / "rsl_rl_ppo_quiet_cfg.py", PKG / "agents/rsl_rl_ppo_quiet_cfg.py"))

    init = PKG / "__init__.py"
    src = init.read_text()
    anchor = 'id="RobotLab-Isaac-Velocity-Flat-Unitree-AS2W-Spin-v0"'
    if all(t in src for t in (TASK_ID, TASK_ID_BAL, TASK_ID_LIFT, TASK_ID_IMPACT,
                              TASK_ID_NOLIFT, TASK_ID_SLOW, TASK_ID_ACQ, TASK_ID_ACS,
                              TASK_ID_ACT, TASK_ID_ACF, TASK_ID_ACL, TASK_ID_ALF, TASK_ID_QFL)):
        status = "already_registered"
    else:
        if anchor not in src:
            raise SystemExit(f"REFUSE: anchor {anchor!r} not found in {init}")
        init.write_text(src.rstrip() + "\n" + REGISTRATION)
        status = "registered"
    files.append({"path": str(init), "bytes": init.stat().st_size, "sha256": sha(init), "status": status})

    # the clone must stay isolated from the shared checkout
    data_link = CLONE / "robot_lab/assets/data"
    manifest = {
        "clone_root": str(CLONE),
        "assets_data": {
            "symlink": str(data_link),
            "target": str(data_link.resolve()),
            "is_symlink": data_link.is_symlink(),
        },
        "task_id": TASK_ID,
        "files": files,
    }
    (HERE / "PATCH_MANIFEST.json").write_text(json.dumps(manifest, indent=2))
    print(json.dumps(manifest, indent=2))
    print("PATCH_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
