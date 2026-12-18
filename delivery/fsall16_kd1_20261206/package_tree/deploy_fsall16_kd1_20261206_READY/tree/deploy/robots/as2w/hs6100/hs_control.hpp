// AS2-W candidate-C control layer -- C++ port of runtime/hs_control.py.
//
// Interface is two-phase, exactly like the Python reference:
//
//     Info info = ctl.pre(t, cmd, meas, dt);            // before building obs
//     // obs uses (cmd[0], info.vy_eff, cmd[2]) on the command channels
//     // ... policy(obs) -> raw16 ...
//     DecodedTargets pol = decode_action(raw);
//     Result r = ctl.post(meas, pol, dt);               // final 12+4 targets
//
// Deterministic, allocation-free after construction, no exceptions, double
// precision (parity with the Python float64 path is ~1e-12).
#pragma once

#include <array>
#include <cstddef>

#include "hs_contract.hpp"

namespace as2w_hs {

enum class Mode { kHold, kStart, kRoll, kBrake, kStop, kSide };

const char* mode_name(Mode m);

struct Config {
    // --- standing / hold -------------------------------------------------
    double hold_enter_v = 0.03;      // (unused by the shipped logic; kept for parity)
    double hold_enter_w = 0.05;      // (unused)
    double hold_exit_v = 0.06;
    double hold_exit_w = 0.10;
    double hold_confirm_s = 0.25;    // (unused)
    double hold_ramp_s = 0.20;       // 0.7 s excited the ~0.8 Hz fore-aft mode
    double wheel_zero_ramp_s = 0.40;
    double hold_thigh_d = -0.07;     // stance offset on the default thigh
    double hold_calf_d = 0.14;       // stance offset on the default calf
    // --- start -----------------------------------------------------------
    double start_accel = 2.0;        // m/s^2; 1.0 lifts 2-3 wheels, 2.0 shortest lift
    double start_pitch_gain = 0.25;  // reduce the launch request per degree of nose-up
    double start_accel_floor = 0.3;
    double start_p_gain = 0.5;       // wheel speed P term on the vx reference
    double start_leg_v0 = 0.50;      // leg authority full below this speed
    double start_leg_v1 = 0.90;      // ... and fully released above it
    double start_handover_s = 0.25;
    // --- brake -----------------------------------------------------------
    double brake_decel = 2.72;
    double brake_engage_vdrop = 0.05;  // (unused)
    double brake_cmd_margin = 0.1;     // (unused)
    double start_cmd_margin = 0.05;
    double brake_drop = 0.20;          // BRAKE triggers on a command DROP, not on error
    double cmd_peak_decay = 0.05;
    double brake_leg_authority = 1.0;
    double brake_pitch_gain = 0.2;
    double brake_decel_floor = 0.25;
    double brake_quiet_v = 0.5;
    double brake_leg_low_v = 0.5;      // (unused)
    double brake_leg_done_v = 0.2;     // (unused)
    double stop_v = 0.15;
    double mode_min_dwell = 0.15;
    double mode_confirm_s = 0.15;
    double brake_cooldown_s = 0.8;
    // --- optional support steps at stop (disabled) -----------------------
    bool step_stop = false;
    double step_lift = 0.05;
    double step_time_s = 0.12;
    // --- candidate C: straight-line leg stiffening ------------------------
    double roll_leg_blend = 0.50;      // stance share while rolling straight
    double roll_blend_wz_gate = 0.30;  // disable the blend at/above this |wz|
    // --- lateral ----------------------------------------------------------
    double side_ratio = 1.5;
    double vy_min_eff = 0.22;
    double vy_corr_gain = 0.9;
    double vy_corr_clip = 0.15;
    double vy_eff_min = 0.10;
    double vy_eff_max = 0.60;
    // --- pitch / load assist ----------------------------------------------
    double pitch_kp = 0.01;    // rad per degree
    double pitch_kd = 0.0;
    double pitch_assist_clip = 0.15;  // rad
    double accel_ff = 0.0;
    bool accel_ff_start_only = true;
    double pitch_sign = 1.0;
    // --- limits / geometry -------------------------------------------------
    double wheel_track = 0.2108;   // (unused by the shipped path; URDF-derived, unmeasured)
    double wheel_r = 0.086;
    double wz_scale_from = 0.15;
    double q_tgt_rate_max = 8.0;   // rad/s
    double dq_tgt_rate_max = 40.0; // rad/s^2
};

// Everything the layer needs from the robot. vx/vy are body-frame linear
// velocity (odometry/estimator, NOT physics), pitch in degrees (nose-down
// positive), pitch_rate in deg/s (gyro y).
struct Meas {
    double vx = 0.0;
    double vy = 0.0;
    double wz = 0.0;
    double pitch = 0.0;
    double pitch_rate = 0.0;
};

struct Info {
    Mode mode = Mode::kHold;
    double vy_eff = 0.0;   // shaped vy for the obs command channel
    double vx_ref = 0.0;
    double vy_ref = 0.0;
    double vy_int = 0.0;
    double k_leg = 1.0;    // 0 = pure policy, 1 = pure stance
    double k_wheel = 1.0;
    double v = 0.0;
};

struct Result {
    std::array<double, 12> q{};   // final leg position targets
    std::array<double, 4> dq{};   // final wheel velocity targets
    Info info{};
};

class HSControl {
public:
    HSControl() = default;
    explicit HSControl(const Config& cfg, const std::array<double, 12>& q_default12 = kDefaultQ12);

    // Call once when the stack takes over: q_now = measured 12 leg angles.
    void reset(const std::array<double, 12>* q_now = nullptr);

    Info pre(double t, const std::array<double, 3>& cmd, const Meas& meas, double dt = kPolicyDt);
    Result post(const Meas& meas, const DecodedTargets& pol, double dt = kPolicyDt);
    Result post(const Meas& meas, const std::array<double, 12>& pol_q,
                const std::array<double, 4>& pol_dq, double dt = kPolicyDt);

    const Config& config() const { return cfg_; }
    Config& mutable_config() { return cfg_; }
    const Info& info() const { return info_; }

private:
    std::array<double, 12> stance() const;
    static double rate_limit(double cur, double target, double dt, double rate);
    void update_refs(const std::array<double, 3>& cmd, const Meas& meas, double dt);
    Mode pick_mode(const std::array<double, 3>& cmd, const Meas& meas, double dt);

    Config cfg_{};
    std::array<double, 12> q_default12_{};
    std::array<double, 12> q_hold_{};
    std::array<double, 12> q_start_{};
    std::array<double, 12> q_tgt_prev_{};
    std::array<double, 4> dq_tgt_prev_{};
    bool have_prev_ = false;

    // state (mirrors HSState)
    Mode mode_ = Mode::kHold;
    double k_leg_ = 1.0;
    double k_wheel_ = 1.0;
    double vx_ref_ = 0.0;
    double vx_ref_prev_ = 0.0;
    double cmd_peak_ = 0.0;
    double vy_ref_ = 0.0;
    double vy_int_ = 0.0;
    double hold_timer_ = 0.0;
    double err_t_ = 0.0;
    double cooldown_ = 0.0;
    double mode_t_ = 0.0;
    int step_idx_ = 0;
    double step_t_ = 0.0;
    double stance_alpha_ = 0.0;

    std::array<double, 3> last_cmd_{};
    Info info_{};
};

}  // namespace as2w_hs
