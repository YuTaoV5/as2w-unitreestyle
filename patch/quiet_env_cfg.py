# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""AS2-W **quiet flat** locomotion task (低噪声平地策略).

This is a *continuation* config: it subclasses :class:`UnitreeAS2WFlatEnvCfg` and

* keeps obs 57 / act 16 / the action scale / the PD contract / the command
  envelope byte-identical to the checkpoint family it resumes from, and
* changes **only reward weights / reward targets** (no observation, no action
  mapping, no termination, no event, no physics change).

Task id: ``RobotLab-Isaac-Velocity-Flat-Quiet-Unitree-AS2W-v0``.

Design rationale and the measured before/after numbers are in
``/home/robot/as2w-quiet-flat-20261210/docs/静音平地策略-奖励设计与续训方案.md``.

Lane deltas vs ``UnitreeAS2WFlatEnvCfg`` (all 12 of them: 5 new terms, 7 retuned)
---------------------------------------------------------
lift shaping
    ``feet_height_body`` target 25 mm -> **10 mm** (plus the shared gate).
    ``wheel_lift_ceiling``  NEW, -6.0, cap **12 mm** (measured turn p95 7.0 mm,
                            lateral p95 12.9 mm -> trims the tall lateral lifts).
impact  (the measured noise source: lateral touchdowns are 0.87 m/s / 564 N)
    ``wheel_impact_speed``  NEW, -2.5 (v_allow 0.12 m/s, v_ref 0.25).
    ``wheel_impact_force``  NEW, -0.4 (f_allow 150 N, f_ref 150).
    ``contact_forces``      -1.5e-4 -> -2.5e-4 (same threshold 100 N).
evasion
    ``wheel_scrub``         NEW, -0.2 (dq step while in contact, dq_ref 2 rad/s).
    ``airborne``            NEW, -2.0 (all four wheels off the ground; safety net,
                            measured 0.0 on every baseline scenario).
servo smoothness  (measured action-step RMS: 0.001 forward vs 0.47 turn / 0.77 lateral)
    ``action_rate_l2``      -0.05 -> -0.10.
    ``wheel_action_rate``   -0.5  -> -0.8.
    ``hip_action_rate``     -0.3  -> -0.6.
    ``joint_acc_l2``        -2.5e-7 -> -8e-7.
gait bias
    ``feet_air_time``        8.0 -> 2.0.

Nothing else is touched: tracking (3.0 / 2.0), tilt/roll, posture, base height,
``step_clearance``, domain randomisation and the command envelope are inherited.
"""

from __future__ import annotations

import inspect

from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.utils import configclass

from robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_as2w import stepping
from robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_as2w import quiet

from .flat_env_cfg import UnitreeAS2WFlatEnvCfg

# ---------------------------------------------------------------------------
# tuning constants (one place, so the report and the code cannot drift apart)
# ---------------------------------------------------------------------------
LIFT_TARGET_M = 0.010        # was 0.025 in flat_env_cfg.py
LIFT_CEILING_M = 0.012       # measured lift p95: 7.0 mm (turn) / 12.9 mm (lateral)
IMPACT_V_ALLOW = 0.12        # m/s downward wheel speed that is still "soft"
IMPACT_V_REF = 0.25          # normalisation: a 0.37 m/s landing -> 1.0
IMPACT_F_ALLOW = 150.0       # N; static share is 63.8 N, so 2.35x
IMPACT_F_REF = 150.0
WHEEL_DQ_REF = 2.0           # rad/s per policy step (~34 % of 5.8 rad/s rolling)
#                             v1 used 1.0; at 1.0 the term took 5.4 % of the whole reward
#                             (largest penalty of the lane) and cost lateral authority
#                             (combo vy 0.171 -> 0.081). v2 doubles the reference so the
#                             share lands ~1.4 % while the chirp is still charged.

WHEELS = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]


def _wheel_sensor_cfg() -> SceneEntityCfg:
    return SceneEntityCfg("contact_forces", body_names=list(WHEELS), preserve_order=True)


def _wheel_body_cfg() -> SceneEntityCfg:
    return SceneEntityCfg("robot", body_names=list(WHEELS), preserve_order=True)


def _wheel_joint_cfg() -> SceneEntityCfg:
    return SceneEntityCfg("robot", joint_names=list(WHEELS), preserve_order=True)


def _inject_quiet_gate(rewards, gate=None) -> int:
    """Give **every** gate-aware reward term the same ``QUIET_GATE``.

    ``stepping.gate_state`` caches one gate state per env step (keyed only on the
    step counter), so the first term to run fixes the thresholds for all others.
    Passing a per-term dict would therefore be fragile: whichever term happens to
    be evaluated first would win and the rest would silently read a state built
    with the *other* thresholds.  Injecting the same dict into every term that
    accepts ``gate`` makes the lane consistent by construction.

    Returns the number of terms patched (asserted by the caller).
    """
    patched = 0
    for name, term in vars(rewards).items():
        if not isinstance(term, RewTerm) or term.func is None:
            continue
        try:
            params = inspect.signature(term.func).parameters
        except (TypeError, ValueError):
            continue
        if "gate" not in params:
            continue
        term.params = dict(term.params or {})
        term.params["gate"] = quiet.QUIET_GATE if gate is None else gate
        patched += 1
    return patched


@configclass
class UnitreeAS2WQuietFlatEnvCfg(UnitreeAS2WFlatEnvCfg):
    """Flat AS2-W task tuned for minimum acoustic signature."""

    def __post_init__(self):
        super().__post_init__()

        # ---------------- 1. lift height: 25 mm -> 10 mm -------------------
        self.rewards.feet_height_body.params["lift_target"] = LIFT_TARGET_M

        # The stepping gate must ask for the *new* lift, otherwise it keeps
        # reporting "no step happened" and step_clearance fights the low lift.
        n_gate = _inject_quiet_gate(self.rewards)
        if n_gate < 6:
            raise RuntimeError(
                f"quiet gate injection covered only {n_gate} terms; expected >= 6 "
                "(stepping.py API changed? check the reward term signatures)"
            )

        # ---------------- 2. new quiet terms ------------------------------
        self.rewards.wheel_lift_ceiling = RewTerm(
            func=quiet.wheel_lift_ceiling,
            weight=-6.0,
            params={
                "asset_cfg": SceneEntityCfg("robot"),
                "cap_m": LIFT_CEILING_M,
                "gate": quiet.QUIET_GATE,
            },
        )
        self.rewards.wheel_impact_speed = RewTerm(
            func=quiet.wheel_impact_speed,
            weight=-2.5,
            params={
                "sensor_cfg": _wheel_sensor_cfg(),
                "asset_cfg": _wheel_body_cfg(),
                "v_allow": IMPACT_V_ALLOW,
                "v_ref": IMPACT_V_REF,
            },
        )
        self.rewards.wheel_impact_force = RewTerm(
            func=quiet.wheel_impact_force,
            weight=-0.4,
            params={
                "sensor_cfg": _wheel_sensor_cfg(),
                "f_allow": IMPACT_F_ALLOW,
                "f_ref": IMPACT_F_REF,
            },
        )
        self.rewards.wheel_scrub = RewTerm(
            func=quiet.wheel_scrub,
            weight=-0.2,
            params={
                "sensor_cfg": _wheel_sensor_cfg(),
                "asset_cfg": _wheel_joint_cfg(),
                "dq_ref": WHEEL_DQ_REF,
            },
        )
        self.rewards.airborne = RewTerm(
            func=quiet.airborne,
            weight=-2.0,
            params={"sensor_cfg": _wheel_sensor_cfg()},
        )

        # ---------------- 3. retuned existing terms -----------------------
        self.rewards.feet_air_time.weight = 2.0
        self.rewards.action_rate_l2.weight = -0.10
        self.rewards.wheel_action_rate.weight = -0.8
        self.rewards.hip_action_rate.weight = -0.6
        self.rewards.joint_acc_l2.weight = -8.0e-7
        self.rewards.contact_forces.weight = -2.5e-4

        # ---------------- 4. finishing housekeeping -----------------------
        # The base class only prunes zero-weight terms when it is instantiated
        # directly, so a subclass has to do it after its own edits.
        if self.__class__.__name__ == "UnitreeAS2WQuietFlatEnvCfg":
            self.disable_zero_weight_rewards()
