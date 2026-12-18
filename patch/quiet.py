# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Quietness (低噪声) reward terms for the AS2-W **flat** policy.

Scope
-----
Reward-side only.  The observation contract (57) and the action contract (16) are
untouched, so a checkpoint trained with :class:`UnitreeAS2WFlatEnvCfg` can be
resumed without any warm-start surgery -- this is a genuine continuation, not a
re-mapping.

Measured target (MuJoCo strict asset, baseline ``model_6800``, 3 seeds/scenario)
-------------------------------------------------------------------------------
================  ==========  ==============  ==============  =========
scenario          lift p95    touchdown vz    peak normal F   airborne
================  ==========  ==============  ==============  =========
stand             -           -               -               0 %
fwd 0.3/0.5 m/s   -           -               -               0 %
turn wz 0.5       7.0 mm      0.21 m/s        189 N           26 %
lateral vy 0.4    12.9 mm     0.87 m/s        564 N           48 %
================  ==========  ==============  ==============  =========

Straight-line driving is already silent: the wheels never leave the ground, so
there is no impact at all.  **All of the noise is lateral/turning gait**, where the
policy lifts a wheel 7-14 mm and then drives it down at up to 1.7x free-fall speed
(sqrt(2 g h) = 0.52 m/s at 13.8 mm) into the floor -- that active punch-down, not
the height itself, is what produces the 564 N spike.  The terms below are aimed at
that tail, not at the average.

Term -> physical quantity (all deployment-observable except the contact ones)
============================================================================
===========================  ==============================================
term                         quantity
===========================  ==============================================
``wheel_lift_ceiling``       kinematic wheel retraction (FK of q, 3 s EMA high-pass)
``wheel_impact_speed``       \\|vz\\| of the wheel link on contact frames
``wheel_impact_force``       net normal contact force above the static share
``wheel_scrub``              wheel-speed step (dq jump) while in contact
``airborne``                 all four wheels off the ground at once
===========================  ==============================================

Static reference: 26 kg -> 63.8 N per wheel at the official stance, so
``F_ALLOW = 150 N`` (2.35x static) separates a *hit* from a load transfer.
"""

from __future__ import annotations

import torch

from isaaclab.managers import SceneEntityCfg

from robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_as2w import stepping

WHEEL_NAMES = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]

#: Gate parameters used by **every** ``stepping``/``quiet`` term in the quiet lane.
#:
#: ``lift_target`` 25 mm -> 10 mm is the "抬腿高度减小" lever; the lift threshold
#: that decides whether a wheel counts as *stepped* (``clearance_m``) has to come
#: down with it, otherwise the gate keeps reporting "no step happened" while the
#: policy is already stepping at the new, lower target.
#:
#: ``step_window_s`` 2.0 -> 3.0 s: the gate demands a step when a wheel has not
#: been lifted for ``step_window_s``.  A quiet policy should need fewer mandatory
#: lifts, so the window is stretched -- but not removed, because lateral/turning
#: commands really do need the wheel off the ground to change direction.
QUIET_GATE = dict(stepping.DEFAULT_GATE)
QUIET_GATE.update(
    lift_target=0.010,
    lift_target_min=0.008,
    clearance_m=0.006,
    step_window_s=3.0,
)


##
# helpers
##


def _normal_z(env, sensor_cfg: SceneEntityCfg) -> torch.Tensor:
    """Vertical (normal) contact force per wheel, (num_envs, 4) [N].

    The ground is flat, so the world +z component of the net normal force IS the
    load.  ``net_normal_forces_w`` exists on Newton/OVPhysX/PhysX>=6.2; fall back
    to the total force (normal dominates on a rolling wheel) when absent.
    """
    sensor = env.scene.sensors[sensor_cfg.name]
    forces = getattr(sensor.data, "net_normal_forces_w", None)
    if forces is None:
        forces = sensor.data.net_forces_w
    return forces.torch[:, sensor_cfg.body_ids, 2]


def _wheel_vel_w(env, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    robot = env.scene[asset_cfg.name]
    return robot.data.body_lin_vel_w.torch[:, asset_cfg.body_ids, :]


##
# penalties
##


def wheel_lift_ceiling(
    env,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    cap_m: float = 0.012,
    gate: dict = QUIET_GATE,
) -> torch.Tensor:
    """Per-wheel hinge on the kinematic lift height: ``relu(z - cap)^2 / cap^2``.

    One-sided on purpose.  ``feet_height_body_3d`` is a two-sided squared error to
    ``lift_target``, so alone it would *reward* reaching a 25 mm target as much as
    it punishes 40 mm.  This term is the hard ceiling that makes "tall" lifts
    strictly cost more, and it scales with the square of the excess -- the same
    m g h scaling as the impact energy.

    ``cap = 12 mm`` sits above the measured turn p95 (7.0 mm) and just under the
    lateral p95 (12.9 mm), so it trims the tall lateral lifts without touching the
    small ones turning actually needs.
    """
    st = stepping.gate_state(env, gate)
    excess = (st["z_height"] - cap_m).clamp(min=0.0) / cap_m
    return excess.square().sum(dim=1)


def wheel_impact_speed(
    env,
    sensor_cfg: SceneEntityCfg,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    v_allow: float = 0.12,
    v_ref: float = 0.25,
    v_max: float = 4.0,
) -> torch.Tensor:
    """Downward wheel speed on contact frames, above ``v_allow``, squared.

    Gating on contact (not on a lift edge) is deliberate: the term needs no state,
    no episode-reset bookkeeping and no knowledge of when the lift started, and it
    stops by itself once the impact is over and the wheel is rolling again.

    ``v_allow = 0.12 m/s`` is far below the 0.44-0.52 m/s a free fall from the
    10-14 mm lifts already reaches, so *any* uncontrolled landing is charged -- but
    a wheel planted by a leg that is already extending into the ground lands well
    below it.  Measured baseline: p95 = 0.21 m/s (turn), 0.87 m/s (lateral).
    """
    contact = (_normal_z(env, sensor_cfg) > 1.0).float()
    vz = _wheel_vel_w(env, asset_cfg)[..., 2]
    excess = ((-vz) - v_allow).clamp(min=0.0) / v_ref
    return (contact * excess.clamp(max=v_max).square()).sum(dim=1)


def wheel_impact_force(
    env,
    sensor_cfg: SceneEntityCfg,
    f_allow: float = 150.0,
    f_ref: float = 150.0,
    f_max: float = 4.0,
) -> torch.Tensor:
    """Contact-force hinge: ``relu(Fz - f_allow)^2 / f_ref^2`` per wheel.

    ``f_allow = 150 N`` is 2.35x the 63.8 N static share of one wheel; the measured
    peak per-wheel load while rolling straight stays around 99 N, while a lateral
    wheel drop reaches p95 = 564 N.  This is the direct acoustic proxy: radiated
    sound scales with the force impulse, not with the joint trajectory.
    """
    fz = _normal_z(env, sensor_cfg)
    excess = (fz - f_allow).clamp(min=0.0) / f_ref
    return excess.clamp(max=f_max).square().sum(dim=1)


def wheel_scrub(
    env,
    sensor_cfg: SceneEntityCfg,
    asset_cfg: SceneEntityCfg,
    dq_ref: float = 1.0,
    dq_max: float = 4.0,
) -> torch.Tensor:
    """Step change of wheel speed while in contact -- the tyre "chirp".

    A wheel that arrives at the ground with the wrong surface speed is dragged
    until rolling is re-established; that scrub is the second-loudest event after
    the impact itself.  ``dq_ref = 1 rad/s`` is ~11 % of the 5.8 rad/s rolling speed
    at 0.5 m/s, and the measured in-contact dq RMS is 0.23-0.34 rad/s on the
    turn/lateral examples, so the term is quiet for pure rolling and bites on a
    landing that lands "sideways".  It is sign-free (a difference, not a slip
    model), so the wheel joint sign convention cannot fool it.
    """
    robot = env.scene[asset_cfg.name]
    dq = robot.data.joint_vel.torch[:, asset_cfg.joint_ids]
    prev = getattr(env, "_quiet_prev_wheel_dq", None)
    if prev is None or prev.shape != dq.shape:
        prev = dq.clone()
    prev = torch.where((env.episode_length_buf == 0)[:, None], dq, prev)
    env._quiet_prev_wheel_dq = dq.clone()
    contact = (_normal_z(env, sensor_cfg) > 1.0).float()
    step = ((dq - prev).abs() / dq_ref).clamp(max=dq_max)
    return (contact * step.square()).sum(dim=1)


def airborne(env, sensor_cfg: SceneEntityCfg, min_force: float = 1.0) -> torch.Tensor:
    """1.0 while **all four** wheels are off the ground.

    A four-wheel hop is the loudest possible event and config decisions say it is
    never needed on flat ground ("不许 2+ 轮腾空" for stairs; on flat there is no
    reason at all).  Three-wheel contact is still allowed: that is a legitimate
    step.  Measured baseline: 0.0 on every scenario -- kept as a safety net, not as
    a shaping term.
    """
    loaded = (_normal_z(env, sensor_cfg) > min_force).any(dim=1)
    return (~loaded).float()


##
# no-lift lane (不抬腿：四轮常压地，转向靠轮差速，位移靠腿姿挪动)
##


def wheel_no_ground(
    env,
    sensor_cfg: SceneEntityCfg,
    min_force: float = 1.0,
) -> torch.Tensor:
    """Number of wheels that are **not loaded**, 0..4.

    The no-lift lane's core constraint: a wheel leaving the ground is the event that
    produces every impact in the quiet lane, so it is charged directly and per wheel
    (an all-four hop therefore costs 4x plus ``airborne``).
    """
    loaded = _normal_z(env, sensor_cfg) > min_force
    return (~loaded).float().sum(dim=1)


def wheel_lift_small(
    env,
    asset_cfg: SceneEntityCfg = SceneEntityCfg("robot"),
    deadband_m: float = 0.004,
    ref_m: float = 0.004,
    gate: dict = QUIET_GATE,
) -> torch.Tensor:
    """Catch a *retraction* that is too small to lose contact, via FK ``z_height``.

    ``wheel_no_ground`` only sees a wheel that is fully unloaded.  A leg can also
    retract 2-5 mm while the wheel still carries a little load -- that is the
    beginning of a step and it is visible in the joint angles, so the deadband
    (4 mm) sits just above the +-1-2 mm kinematic ripple measured at a standstill.
    """
    st = stepping.gate_state(env, gate)
    excess = ((st["z_height"] - deadband_m).clamp(min=0.0) / ref_m).clamp(max=4.0)
    return excess.square().sum(dim=1)


def _lin_vel_track_bonus(env, command_name: str, std: float) -> torch.Tensor:
    robot = env.scene["robot"]
    err = (env.command_manager.get_command(command_name)[:, :2]
           - robot.data.root_lin_vel_b.torch[:, :2]).square().sum(dim=1)
    return torch.exp(-err / (std * std))


def _ang_vel_track_bonus(env, command_name: str, std: float) -> torch.Tensor:
    robot = env.scene["robot"]
    err = (env.command_manager.get_command(command_name)[:, 2]
           - robot.data.root_ang_vel_b.torch[:, 2]).square()
    return torch.exp(-err / (std * std))


def grounded_track_lin(
    env,
    command_name: str,
    sensor_cfg: SceneEntityCfg,
    std: float = 0.5,
    gate_frac: float = 0.5,
) -> torch.Tensor:
    """Velocity-tracking credit **only while all four wheels are on the ground**.

    This is the positive half of the no-lift design: it pays the same exponential
    tracking kernel as the stock term, but only for motion that is produced with the
    wheels loaded -- i.e. rolling + leg-shift ("挪腿"), not hopping.  ``gate_frac``
    scales the credit down when a wheel is up (0.5 = half credit), so the policy is
    never *forbidden* from moving while a wheel is momentarily light (that would
    make it freeze at the first hiccup), just paid less for it.
    """
    n_up = wheel_no_ground(env, sensor_cfg)
    w = torch.where(n_up > 0, torch.full_like(n_up, gate_frac), torch.ones_like(n_up))
    return w * _lin_vel_track_bonus(env, command_name, std)


def grounded_track_ang(
    env,
    command_name: str,
    sensor_cfg: SceneEntityCfg,
    std: float = 0.5,
    gate_frac: float = 0.5,
) -> torch.Tensor:
    """Yaw-tracking credit only while all four wheels are on the ground (differential)."""
    n_up = wheel_no_ground(env, sensor_cfg)
    w = torch.where(n_up > 0, torch.full_like(n_up, gate_frac), torch.ones_like(n_up))
    return w * _ang_vel_track_bonus(env, command_name, std)
