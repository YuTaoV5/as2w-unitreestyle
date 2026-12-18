#pragma once

// HS6100 (AS2-W bank_6100 high-speed start/stop, candidate D) controller.
//
// Contract source: delivery package as2w-bank6100-hsctl-d-20261130
// (manifest policy_id as2w-bank6100-hsctl-d-20261130, 2026-11-30). Every value
// below is the delivered ACTUAL value; the ONNX is model/d1_6100.onnx exported
// from model/d1_6100.torchscript (SHA256
// d25c069e00f6a294db20d66a7ff38467d998787cec3b9b5ac74cf76358f90b89, opset 17,
// input "obs" [batch,57] / output "action" [batch,16], Gemm+Elu only).
//
//   * 57 obs / 16 act / 50 Hz (POLICY_DT 0.02). NOT the unitree58 contract and
//     NOT the 342 = 57x6 history line: there is NO history stack and NO hidden
//     state. Frame(57) = ang_vel_body*0.25(3) | projected_gravity_body(3) |
//     command(vx, vy_eff, wz)(3) | (q - default)(12 legs) | wheels q FORCED 0(4)
//     | dq*0.05(16, wheels INCLUDED with the measured signed value) |
//     last_action(16, previous raw policy output).
//   * action: raw (NO tanh, NO filter), clip +-100 applied to the TARGET:
//     leg q_target = default + raw*scale (hip 0.125, thigh/calf 0.25);
//     wheel dq_target = 5.0*raw. Gains legs 55/2, wheels 0/2 (velocity servo).
//   * The delivered package ships a DETERMINISTIC control layer that was IN
//     THE TRAINING LOOP (runtime/hs_layer_torch.py, parity 5.9e-9 vs the
//     deployment runtime/hs_control.py). d1 was retrained with it, so the layer
//     is part of the training contract, not a deployment option: this
//     controller runs it in every frame (AS2W_HS_LAYER_OFF builds exist only
//     as the bare-passthrough ROLLBACK comparison, see CMake).
//   * "半锁腿" (operator note 2026-11-30): in ROLL the legs are held 50 % on
//     the calibrated stance / 50 % on the policy (Config::roll_leg_blend 0.5,
//     gated off at |wz| >= roll_blend_wz_gate 0.3). That is exactly the
//     delivered mechanism for suppressing the policy's leg pumping at speed;
//     it must be removed only together with a new policy revision.
//   * Entry: any settled stance; the layer's first frame is HOLD and ramps the
//     stance over hold_ramp_s from the MEASURED pose, so B is continuous.
//     reset(q_meas) must be called once at takeover (done on the first step
//     after arm()).
//   * Exit: no policy-side success terminal. HOLD keeps the stance with wheel
//     targets ramped to exactly 0 (the publisher B zero-speed gate sees 0).
//
// MEASUREMENT path (deployment facts, not contract values):
//   vx   wheel odometry: r * mean(4 signed wheel dq). If the four signs are not
//        mutually consistent (|mean(dq)| < 0.5 * mean(|dq|)) the SIGN is taken
//        from the previous vx reference instead, so |v| stays correct and the
//        small P term (start_p_gain 0.5, clipped +-0.3 m/s) cannot run away on
//        a wrong wheel-sign convention. The first field session MUST verify the
//        sign/scale from debug_policy.csv before opening speed.
//   |v|  r * mean(|dq|) - always non-negative, so mode classification (HOLD /
//        STOP / BRAKE) cannot be fooled by a wheel-sign mismatch.
//   vy   NO lateral estimator exists on AS2-W: fed as 0 AND the vy command is
//        contract-locked to 0 (HOST_PATCH_SPEC.md section 4). Unlocking vy
//        requires a validated lateral estimate first.
//   wz   gyro z (body frame).
//   pitch / pitch_rate from the IMU quaternion / gyro y (deg, deg/s), identical
//        to the delivered tape generator (atan2(g_x, -g_z)).
// Any deviation from these values (scales, gains, layer constants, entry pose)
// is a new policy revision and requires the full offline chain again.

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

#include "hs_control.hpp"
#include "isaaclab/algorithms/algorithms.h"

namespace as2w_hs6100_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 57;
inline constexpr std::size_t ActionDim = 16;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// Contract order: legs (FL,FR,RL,RR)x(hip,thigh,calf), wheels FL,FR,RL,RR.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Delivered contract constants (runtime/s2s_common.py, model/gains_table.json).
inline constexpr float StepDt = .02f;               // 50 Hz
inline constexpr float AngScale = .25f;             // obs angular velocity
inline constexpr float DqScale = .05f;              // obs joint velocity
inline constexpr std::array<float, 12> ActScale{    // hip 0.125, thigh/calf 0.25
    .125f, .25f, .25f, .125f, .25f, .25f,
    .125f, .25f, .25f, .125f, .25f, .25f};
inline constexpr float WheelActScale = 5.f;         // rad/s per unit wheel action
inline constexpr float ClipActions = 100.f;         // target clip (= no clip)
inline constexpr float LegKp = 55.f, LegKd = 2.f;
inline constexpr float WheelKp = 0.f, WheelKd = 2.f;
// Delivered default stance (16), by-leg order: the official pigeon-toe pose,
// identical values to the factorystand A end pose in the map frame (hip +1).
inline constexpr std::array<float, MotorCount> Defaults{
    -.15f, .60f, -1.20f,   // FL hip, thigh, calf
    .15f, .60f, -1.20f,    // FR
    -.15f, .60f, -1.20f,   // RL
    .15f, .60f, -1.20f,    // RR
    0.f, 0.f, 0.f, 0.f};
// Wheel radius (URDF 0.086 m; delivery wheel_r). Deployment-layer assert:
// the layer's own dq_tgt clip is +-60 rad/s (hs_control.cpp), so a field build
// can never emit more than that; the startup audit asserts it.
inline constexpr float WheelRadius = .086f;
inline constexpr float LayerWheelClip = 60.f;
// Deployment-layer tilt stop: projected_gravity_z > -0.5 == 60 deg tilt. The
// delivered policy and layer have NO fall detector (README section 4).
inline constexpr float FallGravityZ = -.5f;

struct SensorState {
    Vector3 gyro{};                             // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};  // Hamilton wxyz
    Motors position{};                          // contract order (16), map frame
    Motors velocity{};                          // contract order (16), rad/s
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                            // clipped raw action (16)
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    // Command envelope. vx: the delivery validated 0 -> 1.98 m/s straight
    // rolling; the field session narrows it. vy: LOCKED 0 (no estimator).
    // wz: the delivery does NOT claim turning (|wz| >= 0.3 rad/s abandons the
    // straight-line blend and turning+braking lifts the rear axle), so the
    // yaml value is small and the session may only narrow it.
    float vx_limit = 0.f;
    float vy_limit = 0.f;
    float wz_limit = 0.f;
    float fall_gravity_z = FallGravityZ;
};

Config load_config(const std::filesystem::path& yaml);

// Bank_6100 high-speed rolling policy + the delivered HS control layer. One
// step per 20 ms control frame; disarm and empty targets on any contract
// violation (out-of-envelope command, stale/invalid sensors, tilt past the
// deployment tilt stop).
class Controller {
public:
    explicit Controller(Config config);

    void arm();          // clears state; the FIRST step after arm() calls
                         // hs_.reset(&q_measured) - the layer's documented
                         // takeover semantics (HOLD from the measured pose)
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& command, float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }   // clipped raw
    float last_gravity_z() const { return last_gravity_z_; }
    const as2w_hs::Info& layer_info() const { return hs_.info(); }
    float measured_vx() const { return meas_.vx; }
    float measured_vy() const { return meas_.vy; }
    float measured_pitch() const { return meas_.pitch; }
    bool entered() const { return entered_; }

#if defined(AS2W_HS6100_REPLAY_TESTING)
    // Tape parity only: inject the tape's own measured vx/vy instead of the
    // wheel-odometry estimate, so the delivered chain (obs -> raw -> layer ->
    // targets) is compared frame-for-frame as the package's verify_replay.py
    // does. NEVER defined in a field build.
    Targets step_with_meas(const SensorState&, const Vector3&, float age_seconds,
                           float vx, float vy);
#endif

private:
    Targets step_impl(const SensorState& sensors, const Vector3& command,
                      float age_seconds, const float* meas_vx_override,
                      const float* meas_vy_override);
    void build_meas(const SensorState& s, const float* meas_vx_override,
                    const float* meas_vy_override);

    Config config_;
    isaaclab::OrtRunner runner_;
    as2w_hs::HSControl hs_;
    as2w_hs::Meas meas_{};
    Motors last_raw_{};                     // clipped raw action (16)
    Features last_obs_{};
    float last_gravity_z_ = -1.f;
    bool armed_ = false;
    bool entered_ = false;
    bool hs_needs_reset_ = true;
};

}  // namespace as2w_hs6100_deploy
