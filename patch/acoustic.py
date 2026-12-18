# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

"""Simulated acoustic model for the AS2-W (电机 / 关节碰撞 / 轮地接触 三通道).

Why a model and not "dB"
------------------------
There is no microphone in the loop, so an absolute dBA number would be fiction.  What
*can* be built honestly is a **relative acoustic power** proxy with three physically
distinct sources, each with a stated transfer assumption, and then used consistently
for optimisation and for relative acceptance (``ΔdB re baseline``).  The coefficients
below are assumptions to be calibrated against a real sound-level meter; until then
the model is only valid for *comparisons inside the same simulator*.

The three channels
------------------
1. **Motor / gear** (``motor_acoustic``)
   Radiated power from a geared servo scales with the transmitted force (torque) and
   with speed; the tonal content follows the torque ripple.  Per joint:

       a_j = (tau_j / TAU_REF)^2 + W_SPEED * (dq_j / DQ_REF)^2 + W_RIPPLE * (dtau_j / DTAU_REF)^2

   squared torque because sound power ~ force^2, and the ripple term because a steady
   torque is much quieter than a hammering one at the same mean.

2. **Wheel-ground contact** (``contact_acoustic``)
   The wheel is the only ground path, but *rolling* contact is quiet: a wheel carrying
   more than its static share while it stays on the ground is load transfer, not a
   strike.  Only the **touchdown** is an impact, so the channel is gated on the first
   contact of a flight phase and takes the peak force of that impact:

       a = 1[first contact] * max(F - F_STATIC, 0)^2 / F_REF^2 / WINDOW

   (divided by the window because the running peak is reported for ``WINDOW`` steps, so
   one impact is charged once in total).  Version 1 of this model did **not** gate on
   touchdown and therefore charged ordinary rolling load transfer -- measured effect:
   the soft-landing lane looked 3.4 dB *louder* in pure forward driving, where its
   wheels never leave the ground at all.  Fixed at v2.

3. **Joint / link collision** (``self_collision_acoustic``)
   Any contact between robot links that is not a wheel-on-ground contact (e.g. the
   calf-calf case that hit the real robot at 89 mm clearance).  These are loud and
   should be near-zero:

       a = sum_bodies (|F_body| / F_REF)^2

Each channel is a separate reward term so the training log shows which one dominates
(``eval/term_share.py``), and the same coefficients are shared with the MuJoCo-side
acceptance script (``eval/acoustic_eval.py``) so reward and acceptance cannot drift.

Units
-----
Everything is dimensionless ("acoustic units", au).  ``ACOUSTIC_WEIGHTS`` maps the
three normalised channels to one power number; ``10*log10`` of the ratio to a reference
run gives the relative estimate used in the report.
"""

from __future__ import annotations

import os

import torch

from isaaclab.managers import SceneEntityCfg

from robot_lab.tasks.manager_based.locomotion.velocity.config.wheeled.unitree_as2w import quiet

# ---- reference quantities (one place; also imported by the eval script) -------
TAU_REF = 30.0      # N*m   nominal leg-joint torque magnitude
DQ_REF = 10.0       # rad/s nominal joint speed
DTAU_REF = 2.0      # N*m per policy step, nominal torque ripple
def _envf(name: str, default: float) -> float:
    """Coefficient override for sensitivity runs (the shipped values are the defaults)."""
    try:
        return float(os.environ.get(name, default))
    except ValueError:
        return default


W_SPEED = _envf("AS2W_AC_W_SPEED", 0.30)   # speed term inside the motor channel
W_RIPPLE = _envf("AS2W_AC_W_RIPPLE", 0.50)  # torque-ripple term inside the motor channel
F_STATIC = 63.8     # N     one wheel's static share (26 kg / 4)
F_REF = 150.0       # N     normalisation for both contact channels

# ---- channel -> acoustic power mapping (shared with the eval side) -----------
ACOUSTIC_WEIGHTS = {
    "motor": _envf("AS2W_AC_W_MOTOR", 0.30),
    "contact": _envf("AS2W_AC_W_CONTACT", 1.00),
    "self_collision": _envf("AS2W_AC_W_SELF", 2.00),
}

WHEEL_NAMES = ["FL_foot", "FR_foot", "RL_foot", "RR_foot"]
ALL_NAMES = [f"{leg}_{p}" for leg in ("FL", "FR", "RL", "RR") for p in ("hip", "thigh", "calf", "foot")]


def self_sensor_cfg() -> SceneEntityCfg:
    """Contact sensor filtered to the non-wheel bodies (the self-collision channel)."""
    return SceneEntityCfg("contact_forces", body_names=["^(?!.*_foot).*"])


##
# channels
##


def motor_acoustic(
    env,
    asset_cfg: SceneEntityCfg,
    tau_ref: float = TAU_REF,
    dq_ref: float = DQ_REF,
    dtau_ref: float = DTAU_REF,
    w_speed: float = W_SPEED,
    w_ripple: float = W_RIPPLE,
) -> torch.Tensor:
    """Motor/gear acoustic channel, mean over the selected joints."""
    robot = env.scene[asset_cfg.name]
    tau = robot.data.applied_torque.torch[:, asset_cfg.joint_ids]
    dq = robot.data.joint_vel.torch[:, asset_cfg.joint_ids]
    prev = getattr(env, "_ac_prev_tau", None)
    if prev is None or prev.shape != tau.shape:
        prev = tau.clone()
    prev = torch.where((env.episode_length_buf == 0)[:, None], tau, prev)
    env._ac_prev_tau = tau.clone()
    a = (tau / tau_ref).square() + w_speed * (dq / dq_ref).square() + w_ripple * ((tau - prev) / dtau_ref).square()
    return a.mean(dim=1)


def contact_acoustic(
    env,
    sensor_cfg: SceneEntityCfg,
    f_static: float = F_STATIC,
    f_ref: float = F_REF,
    window: int = 3,
) -> torch.Tensor:
    """Wheel-ground **impact** channel: peak force of each touchdown, once per event.

    Gated on the first contact of a flight phase (``compute_first_contact``), then a
    running peak over ``window`` policy steps, divided by ``window`` so a single impact
    contributes its peak value once in total.
    """
    sensor = env.scene.sensors[sensor_cfg.name]
    first = sensor.compute_first_contact(env.step_dt).torch[:, sensor_cfg.body_ids] > 0.0
    fz = quiet._normal_z(env, sensor_cfg)

    left = getattr(env, "_ac_win_left", None)
    peak = getattr(env, "_ac_peak", None)
    if left is None or left.shape != fz.shape:
        left = torch.zeros_like(fz)
        peak = fz.clone()
    left = torch.where(first, torch.full_like(left, float(window)), (left - 1.0).clamp(min=0.0))
    peak = torch.where(first, fz, torch.where(left > 0.0, torch.maximum(peak, fz), torch.zeros_like(peak)))
    env._ac_win_left, env._ac_peak = left, peak

    excess = ((peak - f_static).clamp(min=0.0) / f_ref).square() / float(window)
    return (excess * (left > 0.0).float()).sum(dim=1)


def self_collision_acoustic(
    env,
    sensor_cfg: SceneEntityCfg,
    f_ref: float = F_REF,
) -> torch.Tensor:
    """Link-link collision channel: squared net force on every non-wheel body."""
    sensor = env.scene.sensors[sensor_cfg.name]
    f = sensor.data.net_forces_w.torch[:, sensor_cfg.body_ids]
    return (f.norm(dim=-1) / f_ref).square().sum(dim=1)


##
# helpers for telemetry / the eval side
##


def acoustic_power(motor: torch.Tensor, contact: torch.Tensor, self_collision: torch.Tensor) -> torch.Tensor:
    """Combine the three normalised channels into one acoustic power (au)."""
    return (ACOUSTIC_WEIGHTS["motor"] * motor
            + ACOUSTIC_WEIGHTS["contact"] * contact
            + ACOUSTIC_WEIGHTS["self_collision"] * self_collision)


def relative_db(power: torch.Tensor, reference: torch.Tensor, eps: float = 1e-9) -> torch.Tensor:
    """10*log10(P/P_ref) -- the only dB statement this model supports."""
    return 10.0 * torch.log10((power + eps) / (reference + eps))


def track_error_hinge(
    env,
    command_name: str,
    tol_vx: float = 0.12,
    tol_vy: float = 0.12,
    tol_wz: float = 0.10,
    ref: float = 0.10,
) -> torch.Tensor:
    """Hard tracking constraint: ``(relu(err - tol) / ref)^2`` for xy and yaw.

    Without this the acoustic objective is satisfied by *not moving*: measured on the
    first acoustic attempt (``acq_a``), the policy cut lateral noise by 13 dB simply by
    dropping its lateral speed from 0.38 to 0.05 m/s.  The exponential tracking kernel
    does not prevent that, because at a +-0.8 envelope a standing robot still collects
    ``exp(-0.3^2/0.25) = 0.70`` of the tracking reward -- the same kernel-width issue
    that stalled the slow lane (report Sec. 12.1).

    This term makes "commanded but not achieved" strictly expensive *outside* a
    tolerance band, so the optimisation is forced to move and can then choose the
    quietest way to do it ("quiet subject to tracking", not "quiet instead of tracking").

    The three axes carry **separate** tolerances on purpose: stage C tightened all of
    them at once and bought lateral speed (0.28 -> 0.31 m/s) at the price of turn noise
    (-1.8 -> -1.0 dB), which is indistinguishable between "the tightening worked" and
    "the yaw tolerance was tightened by accident".  Splitting the bands lets a lane
    tighten only the axis it is paid for.
    """
    cmd = env.command_manager.get_command(command_name)
    robot = env.scene["robot"]
    vel = robot.data.root_lin_vel_b.torch
    err_vx = (cmd[:, 0] - vel[:, 0]).abs()
    err_vy = (cmd[:, 1] - vel[:, 1]).abs()
    err_wz = (cmd[:, 2] - robot.data.root_ang_vel_b.torch[:, 2]).abs()
    return (((err_vx - tol_vx).clamp(min=0.0) / ref).square()
            + ((err_vy - tol_vy).clamp(min=0.0) / ref).square()
            + ((err_wz - tol_wz).clamp(min=0.0) / ref).square())


##
# v3 channels: floor as a load-driven radiator, and jerk (S-curve) shaping
##


def floor_load_variation(
    env,
    sensor_cfg: SceneEntityCfg,
    f_ref: float = F_REF,
) -> torch.Tensor:
    """Floor radiated sound driven by **load variation**, not by static load.

    A floor slab is not a loudspeaker for a static weight; it radiates when the load on
    it *changes* (the classic structure-borne path: ΔF excites the slab, the slab
    radiates).  So this channel is the per-policy-step change of each wheel's normal
    force, squared and summed:

        a = sum_i ((F_i(t) - F_i(t-1)) / F_REF)^2

    It subsumes the touchdown impact (a landing is a large ΔF) **and** catches the
    quieter load-transfer events that the touchdown-gated channel deliberately ignores --
    which is what the earlier model missed (report Sec. 14.2 got a wrong sign for pure
    forward driving precisely because it had no load-variation term).
    """
    fz = quiet._normal_z(env, sensor_cfg)
    prev = getattr(env, "_ac_prev_fz", None)
    if prev is None or prev.shape != fz.shape:
        prev = fz.clone()
    prev = torch.where((env.episode_length_buf == 0)[:, None], fz, prev)
    env._ac_prev_fz = fz.clone()
    return ((fz - prev) / f_ref).square().sum(dim=1)


def action_jerk_l2(env, asset_cfg: SceneEntityCfg) -> torch.Tensor:
    """Jerk proxy on the leg command channels: second difference of the raw action.

    The deployment feeds the action straight to the position servo (no filter), so a
    piecewise-linear action means a **step in acceleration**.  Penalising the second
    difference is the reward-level equivalent of an S-curve (jerk-limited) reference:
    it does not change the control path, it makes the policy *choose* trajectories whose
    acceleration ramps instead of switching.
    """
    am = env.action_manager
    cur = getattr(am, "action", None)
    prev = getattr(am, "_prev_action", None)
    prev2 = getattr(env, "_ac_prev_action2", None)
    if cur is None or prev is None or not isinstance(cur, torch.Tensor):
        return torch.zeros(env.num_envs, device=env.device)
    if prev2 is None or prev2.shape != cur.shape:
        prev2 = prev.clone()
    prev2 = torch.where((env.episode_length_buf == 0)[:, None], prev, prev2)
    env._ac_prev_action2 = prev.clone()
    leg = cur[:, :12]
    jerk = leg - 2.0 * prev[:, :12] + prev2[:, :12]
    return jerk.square().sum(dim=1)
