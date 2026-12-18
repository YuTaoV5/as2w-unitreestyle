// AS2-W candidate-C control layer -- C++ port of runtime/hs_control.py.
// Line-for-line translation. Any change here is a new runtime version.
#include "hs_control.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace as2w_hs {
namespace {

inline double clipd(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// stance offsets: thigh -0.07, calf +0.14 on top of the default stance
inline std::array<double, 12> make_stance(const std::array<double, 12>& q12,
                                          const Config& c) {
    std::array<double, 12> q = q12;
    for (std::size_t i = 0; i < 12; ++i) {
        const std::size_t j = i % 3;
        if (j == 1) q[i] += c.hold_thigh_d;
        if (j == 2) q[i] += c.hold_calf_d;
    }
    return q;
}

}  // namespace

const char* mode_name(Mode m) {
    switch (m) {
        case Mode::kHold: return "HOLD";
        case Mode::kStart: return "START";
        case Mode::kRoll: return "ROLL";
        case Mode::kBrake: return "BRAKE";
        case Mode::kStop: return "STOP";
        case Mode::kSide: return "SIDE";
    }
    return "?";
}

HSControl::HSControl(const Config& cfg, const std::array<double, 12>& q_default12)
    : cfg_(cfg), q_default12_(q_default12) {
    reset(nullptr);
}

std::array<double, 12> HSControl::stance() const {
    return make_stance(q_default12_, cfg_);
}

void HSControl::reset(const std::array<double, 12>* q_now) {
    q_hold_ = stance();
    mode_ = Mode::kHold;
    k_leg_ = 1.0;
    k_wheel_ = 1.0;
    vx_ref_ = 0.0;
    vx_ref_prev_ = 0.0;
    cmd_peak_ = 0.0;
    vy_ref_ = 0.0;
    vy_int_ = 0.0;
    hold_timer_ = 0.0;
    err_t_ = 0.0;
    cooldown_ = 0.0;
    mode_t_ = 0.0;
    step_idx_ = 0;
    step_t_ = 0.0;
    have_prev_ = false;
    q_tgt_prev_.fill(0.0);
    dq_tgt_prev_.fill(0.0);
    last_cmd_.fill(0.0);
    info_ = Info{};
    info_.mode = Mode::kHold;
    if (q_now == nullptr) {
        q_start_ = q_hold_;
        stance_alpha_ = 1.0;
    } else {
        q_start_ = *q_now;
        stance_alpha_ = 0.0;
    }
}

double HSControl::rate_limit(double cur, double target, double dt, double rate) {
    const double d = target - cur;
    const double step = rate * dt;
    return cur + clipd(d, -step, step);
}

void HSControl::update_refs(const std::array<double, 3>& cmd, const Meas& meas, double dt) {
    const Config& c = cfg_;
    const double vx = cmd[0];
    const double vy = cmd[1];
    const double vy_meas = meas.vy;
    vx_ref_prev_ = vx_ref_;
    if (vx > vx_ref_) {
        double accel = c.start_accel;
        if (c.start_pitch_gain != 0.0) {
            accel *= clipd(1.0 + c.start_pitch_gain * meas.pitch, c.start_accel_floor, 1.0);
        }
        vx_ref_ = std::min(vx, vx_ref_ + accel * dt);
    } else {
        double decel = c.brake_decel;
        if (c.brake_pitch_gain != 0.0) {
            decel *= clipd(1.0 - c.brake_pitch_gain * meas.pitch, c.brake_decel_floor, 1.0);
        }
        vx_ref_ = std::max(vx, vx_ref_ - decel * dt);
    }
    if (std::fabs(vy) < 1e-3) {
        vy_ref_ = 0.0;
        vy_int_ *= std::max(0.0, 1.0 - dt / 0.3);
    } else {
        const double base = std::copysign(std::max(std::fabs(vy), c.vy_min_eff), vy);
        vy_int_ = clipd(vy_int_ + c.vy_corr_gain * (vy - vy_meas) * dt, -c.vy_corr_clip, c.vy_corr_clip);
        const double eff = base + vy_int_;
        const double s = std::copysign(1.0, eff);
        vy_ref_ = s * clipd(std::fabs(eff), c.vy_eff_min, c.vy_eff_max);
    }
}

Mode HSControl::pick_mode(const std::array<double, 3>& cmd, const Meas& meas, double dt) {
    const Config& c = cfg_;
    const double v = std::hypot(meas.vx, meas.vy);
    const double cmv = std::hypot(cmd[0], cmd[1]);
    const double cmw = std::fabs(cmd[2]);
    const bool quiet = cmv < c.hold_exit_v && cmw < c.hold_exit_w;
    const bool lateral_dominant = std::fabs(cmd[1]) > c.side_ratio * std::fabs(cmd[0]) && cmv > 0.05;

    Mode cand;
    if (quiet) {
        hold_timer_ += dt;
        if (v > c.brake_quiet_v) {
            cand = Mode::kBrake;
        } else if (v > c.stop_v) {
            cand = Mode::kStop;
        } else {
            cand = Mode::kHold;
        }
    } else {
        hold_timer_ = 0.0;
        const double e = cmv - v;
        err_t_ = (std::fabs(e) > c.start_cmd_margin) ? err_t_ + dt : 0.0;
        cooldown_ = std::max(0.0, cooldown_ - dt);
        if (cmv > cmd_peak_) {
            cmd_peak_ = cmv;
        } else if (mode_ != Mode::kBrake) {
            cmd_peak_ = std::max(cmv, cmd_peak_ - c.cmd_peak_decay * dt);
        }
        const bool dropping = cmv < cmd_peak_ - c.brake_drop;
        const bool holding = (mode_ == Mode::kBrake) && (cmv < v - 0.05);
        if (lateral_dominant && v < 0.8) {
            cand = Mode::kSide;
        } else if (v > c.brake_quiet_v && (dropping || holding) && err_t_ >= 0.0) {
            cand = Mode::kBrake;
        } else if (e > c.start_cmd_margin && err_t_ >= c.mode_confirm_s &&
                   (mode_ == Mode::kStart || mode_ == Mode::kHold || mode_ == Mode::kStop ||
                    v < 0.7 * cmv) &&
                   cooldown_ <= 0.0) {
            cand = Mode::kStart;
        } else {
            if (mode_ == Mode::kBrake) cooldown_ = c.brake_cooldown_s;
            cand = Mode::kRoll;
        }
    }
    if (cand != mode_ && mode_t_ < c.mode_min_dwell) return mode_;
    return cand;
}

Info HSControl::pre(double /*t*/, const std::array<double, 3>& cmd, const Meas& meas, double dt) {
    last_cmd_ = cmd;
    update_refs(cmd, meas, dt);
    const Mode mode = pick_mode(cmd, meas, dt);
    if (mode != mode_) {
        mode_ = mode;
        mode_t_ = 0.0;
        step_idx_ = 0;
        step_t_ = 0.0;
    }
    mode_t_ += dt;
    info_.mode = mode;
    info_.vy_eff = (std::fabs(cmd[1]) > 1e-3) ? vy_ref_ : 0.0;
    info_.vx_ref = vx_ref_;
    info_.vy_ref = vy_ref_;
    info_.vy_int = vy_int_;
    info_.k_leg = k_leg_;
    info_.k_wheel = k_wheel_;
    info_.v = std::hypot(meas.vx, meas.vy);
    return info_;
}

Result HSControl::post(const Meas& meas, const std::array<double, 12>& pol_q,
                       const std::array<double, 4>& pol_dq, double dt) {
    const Config& c = cfg_;
    const std::array<double, 3> cmd = last_cmd_;
    const Mode mode = mode_;
    const double v = std::hypot(meas.vx, meas.vy);

    double k_leg_t = 0.0;
    double k_wh_t = 0.0;
    if (mode == Mode::kHold || mode == Mode::kStop) {
        k_leg_t = 1.0;
        k_wh_t = 1.0;
    } else if (mode == Mode::kStart) {
        // hand the legs back only as far as ROLL will keep them
        const double base = (std::fabs(cmd[2]) < c.roll_blend_wz_gate) ? c.roll_leg_blend : 0.0;
        const double frac = v;
        double sched;
        if (frac < c.start_leg_v0) {
            sched = 1.0;
        } else if (frac > c.start_leg_v1) {
            sched = 0.0;
        } else {
            sched = (c.start_leg_v1 - frac) / std::max(c.start_leg_v1 - c.start_leg_v0, 1e-3);
        }
        k_leg_t = base + (1.0 - base) * sched;
        k_wh_t = 1.0;
    } else if (mode == Mode::kBrake) {
        k_leg_t = c.brake_leg_authority;
        k_wh_t = 1.0;
    } else {  // ROLL / SIDE
        k_leg_t = (mode == Mode::kRoll && std::fabs(cmd[2]) < c.roll_blend_wz_gate) ? c.roll_leg_blend : 0.0;
        k_wh_t = 0.0;
    }

    const bool stopping = (mode == Mode::kHold || mode == Mode::kStop);
    const double r_leg = 1.0 / (stopping ? c.hold_ramp_s : c.start_handover_s);
    const double r_wh = 1.0 / (stopping ? c.wheel_zero_ramp_s : c.start_handover_s);
    k_leg_ = rate_limit(k_leg_, k_leg_t, dt, r_leg);
    k_wheel_ = rate_limit(k_wheel_, k_wh_t, dt, r_wh);

    stance_alpha_ = std::min(1.0, stance_alpha_ + dt / std::max(c.hold_ramp_s, 1e-3));
    std::array<double, 12> q_hold_now;
    for (std::size_t i = 0; i < 12; ++i) {
        q_hold_now[i] = (1.0 - stance_alpha_) * q_start_[i] + stance_alpha_ * q_hold_[i];
    }

    std::array<double, 12> q_ctl = q_hold_now;
    if (c.pitch_kp != 0.0 || c.pitch_kd != 0.0 || c.accel_ff != 0.0) {
        double a_ref = (vx_ref_ - vx_ref_prev_) / dt;
        if (c.accel_ff_start_only && mode != Mode::kStart) a_ref = 0.0;
        double corr = c.pitch_sign * (c.pitch_kp * meas.pitch + c.pitch_kd * meas.pitch_rate +
                                      c.accel_ff * a_ref);
        corr = clipd(corr, -c.pitch_assist_clip, c.pitch_assist_clip);
        for (std::size_t i = 0; i < 12; ++i) {
            const bool front = (i / 3 == 0 || i / 3 == 1);   // FL, FR
            const std::size_t j = i % 3;
            if (j == 2) {
                q_ctl[i] += front ? corr : -corr;
            } else if (j == 1) {
                q_ctl[i] += front ? 0.5 * corr : -0.5 * corr;
            }
        }
    }

    // keep the policy's turning intent, drop its steady straight-line yaw bias
    const double yaw_scale = (std::fabs(cmd[2]) > c.wz_scale_from)
                                 ? 1.0
                                 : std::fabs(cmd[2]) / c.wz_scale_from;
    const double dq_mean = 0.25 * (pol_dq[0] + pol_dq[1] + pol_dq[2] + pol_dq[3]);
    std::array<double, 4> dq_ctl;
    for (std::size_t j = 0; j < 4; ++j) {
        dq_ctl[j] = vx_ref_ / c.wheel_r + (pol_dq[j] - dq_mean) * yaw_scale;
    }
    const double dq_p = c.start_p_gain * clipd(vx_ref_ - meas.vx, -0.3, 0.3) / c.wheel_r;
    for (std::size_t j = 0; j < 4; ++j) {
        dq_ctl[j] += dq_p;
        if (stopping) dq_ctl[j] = 0.0;
        dq_ctl[j] = clipd(dq_ctl[j], -60.0, 60.0);
    }

    std::array<double, 12> q_tgt;
    std::array<double, 4> dq_tgt;
    for (std::size_t i = 0; i < 12; ++i) {
        q_tgt[i] = (1.0 - k_leg_) * pol_q[i] + k_leg_ * q_ctl[i];
    }
    for (std::size_t j = 0; j < 4; ++j) {
        dq_tgt[j] = (1.0 - k_wheel_) * pol_dq[j] + k_wheel_ * dq_ctl[j];
    }

    if (!have_prev_) {
        q_tgt_prev_ = q_tgt;
        dq_tgt_prev_ = dq_tgt;
        have_prev_ = true;
    }
    const double q_step = c.q_tgt_rate_max * dt;
    const double dq_step = c.dq_tgt_rate_max * dt;
    for (std::size_t i = 0; i < 12; ++i) {
        q_tgt[i] = q_tgt_prev_[i] + clipd(q_tgt[i] - q_tgt_prev_[i], -q_step, q_step);
    }
    for (std::size_t j = 0; j < 4; ++j) {
        dq_tgt[j] = dq_tgt_prev_[j] + clipd(dq_tgt[j] - dq_tgt_prev_[j], -dq_step, dq_step);
    }
    q_tgt_prev_ = q_tgt;
    dq_tgt_prev_ = dq_tgt;

    info_.mode = mode;
    info_.k_leg = k_leg_;
    info_.k_wheel = k_wheel_;
    info_.vx_ref = vx_ref_;
    info_.vy_ref = vy_ref_;
    info_.vy_int = vy_int_;
    info_.v = v;

    Result r;
    r.q = q_tgt;
    r.dq = dq_tgt;
    r.info = info_;
    return r;
}

Result HSControl::post(const Meas& meas, const DecodedTargets& pol, double dt) {
    return post(meas, pol.q, pol.dq, dt);
}

}  // namespace as2w_hs
