#pragma once

// R2000A (as2w_residual_run2000a, delivery 2026-11-20) bounded joystick
// candidate controller.
//
// Contract source (v3.1 delivery package, all values are the ACTUAL run-2000-a
// values — manifest.yaml + runtime/contract.py + handoff.md):
//   * ONNX: model/as2w_residual_run2000a.onnx, obs[1,58] float32 ->
//     actions[1,12] float32 (composite base+gate*0.24*residual, final clip
//     inside the graph; opset 17, single file).
//   * 50 Hz (20 ms). Joint order: legs (FL,FR,RL,RR) x (hip,thigh,calf),
//     then wheels (FL,FR,RL,RR) — BY-LEG grouping (NOT the by-type order of
//     r4000/r214; NOT the DDS slot order; the shared r152_measured.map maps
//     by NAME).
//   * obs58 = [cmd(vx,vy,wz) | gyro_b(3) | gravity_b(3) | q-def legs(12,
//     wheels ZEROED) | dq*0.05 (16, wheels included) | prev_leg_target/0.25
//     (12) | prev_wheel_target/12 (4) | 0.37]
//   * wrapper: leg_target  one-pole 10 Hz on clip(action)*0.25 (added to
//     defaults); wheel_target one-pole 5 Hz on clip(vx/0.086, +-12) with a
//     0.02 rad/s deadband while |vx| < 1e-6.
//   * entry: reset(leg_q) — the first frame's low-pass state is the MEASURED
//     leg deviation, so the first position command equals the current pose.
//   * leg PD kp 55 / kd 2; wheels velocity servo kd 2 (kp 0 => the shared
//     fill_targets() publishes them as dq velocity commands).
//   * kill switch: projected_gravity_b[2] > -0.52 (~59 deg tilt) — the same
//     condition training terminated on (handoff.md #5).
//   * yaw is CONTRACT-LOCKED OFF on hardware: pure-yaw and mixed commands
//     diverge in roll in the delivered MuJoCo sim2sim (YAWL/YAWR/MIX fall in
//     5.2-7.3 s; evidence/sim2sim_gap_report_20261120.md) and the handoff
//     gates yaw off until retrained. The controller rejects any nonzero wz
//     and the joystick map never produces one.
// Any deviation from these values (filter hz, scales, gains, envelope) is a
// new policy revision and requires the full offline chain again.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_r2000a_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 58;
inline constexpr std::size_t ActionDim = 12;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// Contract order (v3.1 manifest): legs (FL,FR,RL,RR)x(hip,thigh,calf),
// wheels (FL,FR,RL,RR).
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Wrapper constants (run-2000-a actual values).
inline constexpr float StepDt = .02f;
inline constexpr float LegScale = .25f;          // rad per unit action
inline constexpr float LegLowpassHz = 10.f;      // leg target one-pole
inline constexpr float WheelLowpassHz = 5.f;      // wheel target one-pole
inline constexpr float WheelRadius = .086f;      // m
inline constexpr float WheelMax = 12.f;           // rad/s clamp
inline constexpr float WheelDeadband = .02f;      // rad/s, |vx| ~ 0 only
inline constexpr float DqScale = .05f;            // obs velocity scale
inline constexpr float HeightObs = .37f;         // constant obs slot 57
inline constexpr float FallGravityZ = -.52f;      // kill-switch threshold
inline constexpr float LegKp = 55.f, LegKd = 2.f, WheelKd = 2.f;
// One-pole coefficients, exactly the contract form -expm1(-2*pi*f*dt)
// (contract.py / control.toml "first_order_matched_pole"): AlphaLeg =
// 1 - exp(-2*pi*10*0.02) ~= 0.71539, AlphaWheel = 1 - exp(-2*pi*5*0.02)
// ~= 0.46651. std::expm1 matches Python -expm1 bit-for-bit in meaning;
// a plain -exp(...) here is a SIGN bug (targets integrate the wrong way).
inline const double AlphaLeg = -std::expm1(-2. * 3.14159265358979323846
                                          * LegLowpassHz * StepDt);
inline const double AlphaWheel = -std::expm1(-2. * 3.14159265358979323846
                                             * WheelLowpassHz * StepDt);

// DEFAULT_JOINT_POS (16): hips 0, thighs +0.8, calves -1.6, wheels 0 — by-leg
// order, matching the r2000a joint grouping (differs from r4000's by-type
// grouping with identical values).
inline constexpr std::array<float, MotorCount> Defaults{
    0.f, .8f, -1.6f,   // FL hip, thigh, calf
    0.f, .8f, -1.6f,   // FR
    0.f, .8f, -1.6f,   // RL
    0.f, .8f, -1.6f,   // RR
    0.f, 0.f, 0.f, 0.f};

struct SensorState {
    Vector3 gyro{};                             // IMU gyro, BODY frame (fed directly)
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                          // contract order (16)
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                            // [clip(action)x12 | wheel_target x4]
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    // Speed envelope from deploy.yaml. fwd/rev ceiling 0.30 m/s and lateral
    // 0.20 m/s are the delivery README's recommended real-robot R1 order;
    // the training command envelope is wider (|vx|<=0.8, |vy|<=0.45) but the
    // un-sim2sim-verified part of it stays locked out here.
    float vx_limit = .30f;
    float vy_limit = .20f;
    // Yaw is contract-locked OFF (see header comment): load_config rejects
    // any nonzero value and step() rejects any nonzero commanded wz.
    float wz_limit = 0.f;
};

Config load_config(const std::filesystem::path& yaml);

// Bounded joystick candidate. Mirrors the r4000 candidate structure: one
// step per 20 ms control frame, disarm-and-empty on any contract violation
// (out-of-envelope command, nonzero wz, stale/invalid sensors, tilt past the
// training fall condition).
class Controller {
public:
    explicit Controller(Config config);

    void arm();          // clears state; the FIRST step after arm() latches
                         // the measured leg pose as the low-pass state
                         // (contract reset(leg_q) semantics)
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& command, float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }   // actual ONNX input
    const Motors& last_raw_action() const { return last_raw_; }      // [12 ONNX actions | 4 pre-filter wheel]
    float last_gravity_z() const { return last_gravity_z_; }         // projected_gravity_b[2]
    bool entered() const { return entered_; }

#ifdef AS2W_R2000A_REPLAY_TESTING
    // Offline tape parity ONLY — never compiled into the field/publish
    // binary (only the replay target compiles this TU with the macro
    // defined; the publisher links the macro-free library). The delivered
    // sensor tape has a hole at every scenario/tail splice (16 boundary
    // frames), so the true low-pass state there is recoverable only from
    // the recorded obs of that frame. The replay injects it at boundaries;
    // within each 115-frame tail block the state carries over through the
    // REAL step() path, exercising the actual wrapper state machine.
    void replay_inject_state(const std::array<double, LegJointCount>& leg,
                             const std::array<double, 4>& wheel) {
        leg_target_ = leg;
        wheel_target_ = wheel;
        entered_ = true;
    }
#endif

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    std::array<double, LegJointCount> leg_target_{};   // filtered, rad (deviation from defaults)
    std::array<double, 4> wheel_target_{};        // filtered, rad/s
    Motors last_raw_{};
    Features last_obs_{};
    float last_gravity_z_ = -1.f;
    bool armed_ = false;
    bool entered_ = false;      // false => next step performs reset(leg_q)
};
}  // namespace as2w_r2000a_deploy
