#pragma once

// HIMSTRICT (himloco-strict model_15600) bounded joystick candidate
// controller.
//
// Contract source: delivery package AS2W_HIMSTRICT_15600_DEPLOY_20261127
// (manifest policy_id as2w-himstrict-15600-contract-20261127), all values
// below are the delivered runtime/contract.py + observation.py + action.py
// ACTUAL values:
//   * ONNX: model/policy_contract.onnx ONLY (the joint-order permutation is
//     baked into the graph; policy_raw.onnx is FORBIDDEN on hardware).
//     Single input "obs" [batch,342] float32, single output "action"
//     [batch,16] float32.
//   * 50 Hz (20 ms). Joint order BY-LEG: (FL,FR,RL,RR) x (hip,thigh,calf),
//     then wheels FL,FR,RL,RR — identical to the r2000a contract order and
//     to POLICY_ORDER in runtime/contract.py.
//   * obs342 = 6 history frames x 57, NEWEST FIRST; on entry all 6 frames
//     equal the current frame and last_action = 0 (entry_exit.md §1).
//     Frame(57) = ang_vel_body*0.25(3) | projected_gravity_body(3) |
//     cmd*[2,2,0.25](3) | (q-q_default)(16, wheel slots FORCED 0 = "Q2") |
//     dq*0.05(16, wheel slots FORCED 0 = "Q1") | last_action(16).
//   * action: raw, NO tanh, NO low-pass, NO integrator; clip +-100 (upstream
//     Isaac clip). legs q_target = default + 0.25*raw (kp 55 / kd 2);
//     wheels dq_target = 10.0*raw (kp 0 / kd 2, velocity servo).
//   * ONLY state: the 6-frame history and last_action = previous clipped raw.
//   * Training small-command deadzone (strict_env.py:598-599):
//     |vx,vy| <= 0.2 -> both zeroed (wz unaffected). PRESERVED (operator
//     decision 2026-11-27). First-flight envelope (2026-11-27) was
//     vx<=0.10/wz<=0.10 — every vx command fell inside the deadzone and the
//     robot stood by design. 2026-11-28 (operator request: walking field
//     test): envelope widened to vx<=0.50 / wz<=0.30, INSIDE the delivered
//     closed-loop eval domain (tape fwd +0.72 / rev -0.64 / yaw +0.72);
//     stick vx now crosses the deadzone past ~17% deflection and drives.
//     vy stays LOCKED at 0: lateral is unverified (known_failures F6) and
//     the delivered tape contains no lateral command.
//   * Entry pose (entry_exit.md §1): q = default_joint_pos +-0.05, base
//     still, history reset. The factorystand A rise ends on EXACTLY this
//     pose (map frame FL/RL -0.15, FR/RR +0.15, thigh 0.60, calf -1.20 —
//     the pigeon-toe stance validated on hardware 2026-11-23), so B switches
//     on the trained stance.
//   * Field-only outer guards (NOT part of the training contract, asserted
//     by the startup audit): wheel dq_target capped at +-40 rad/s (2026-11-28
//     walking envelope; the +-6 first-flight cap had to be lifted because the
//     delivered tape commands up to ~35 rad/s at vx 0.72 and clipping would
//     fight the policy mid-walk; 40 = the project's RISE63-class safety
//     stage), tilt stop at projected_gravity_z > -0.5 (60 deg, entry_exit.md
//     §2 failure limit).
// Any deviation from these values (scales, deadzone, caps, gains) is a new
// policy revision and requires the full offline chain again.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_himstrict_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t FrameDim = 57;
inline constexpr std::size_t History = 6;
inline constexpr std::size_t ObsDim = FrameDim * History;  // 342
inline constexpr std::size_t ActionDim = 16;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Frame = std::array<float, FrameDim>;
using Features = std::array<float, ObsDim>;

// Contract order: legs (FL,FR,RL,RR)x(hip,thigh,calf), wheels FL,FR,RL,RR.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Delivered contract constants (runtime/contract.py).
inline constexpr float StepDt = .02f;              // 50 Hz
inline constexpr float AngScale = .25f;            // obs angular velocity
inline constexpr float DqScale = .05f;             // obs joint velocity
inline constexpr Vector3 CmdScale{2.f, 2.f, .25f}; // obs command scale
inline constexpr float ActionScale = .25f;         // rad per unit leg action
inline constexpr float WheelVelScale = 10.f;       // rad/s per unit wheel action
inline constexpr float ClipActions = 100.f;        // raw action clip (no tanh)
inline constexpr float LegKp = 55.f, LegKd = 2.f;
inline constexpr float WheelKp = 0.f, WheelKd = 2.f;
// Training small-command deadzone: |vx,vy| <= 0.2 -> zeroed (wz passes).
inline constexpr float CmdDeadzone = .2f;
// Deployment-layer tilt stop: projected_gravity_z > -0.5 == 60 deg tilt
// (entry_exit.md §2 failure definition; NOT a training-side termination).
inline constexpr float FallGravityZ = -.5f;
// Outer wheel-target cap for the field build (known_failures §2 suggested
// +-6 for the zero-command first flight; lifted to +-40 on 2026-11-28 for
// the walking envelope — the delivered tape commands up to ~35 rad/s at
// vx 0.72, so a 6 rad/s cap would clip the policy mid-walk. 40 = the
// project's RISE63-class safety stage). Field builds only; the replay
// binary compiles without it so tape parity is exact.
inline constexpr float WheelFieldCap = 40.f;

// default_joint_pos (16), by-leg order. Hips FL/RL -0.15, FR/RR +0.15 — the
// official pigeon-toe stance, identical values to flatstep16 and to the
// factorystand end pose in the map frame (hip sign +1; hardware-confirmed
// 2026-11-23). Thigh +0.60, calf -1.20, wheels 0.
inline constexpr std::array<float, MotorCount> Defaults{
    -.15f, .60f, -1.20f,   // FL hip, thigh, calf
    .15f, .60f, -1.20f,    // FR
    -.15f, .60f, -1.20f,   // RL
    .15f, .60f, -1.20f,    // RR
    0.f, 0.f, 0.f, 0.f};

struct SensorState {
    Vector3 gyro{};                             // IMU gyro, BODY frame (fed directly)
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
    // Walking envelope (2026-11-28 operator request; README_FIRST §5 base):
    // vx 0.50 / wz 0.30 — both INSIDE the delivered closed-loop eval domain
    // (tape fwd +0.72 / rev -0.64 / yaw +0.72). Stick vx crosses the
    // training deadzone (|vx,vy| <= 0.2 -> zeroed) past ~17% deflection:
    // small stick = stand, push further = walk. vy is locked at 0: lateral
    // is unverified (known_failures F6) and the delivered tape contains no
    // lateral command; unlocking it is a NEW revision.
    float vx_limit = .50f;
    float vy_limit = 0.f;
    float wz_limit = .30f;
};

Config load_config(const std::filesystem::path& yaml);

// Bounded joystick candidate. One step per 20 ms control frame; disarm and
// empty targets on any contract violation (out-of-envelope command, stale or
// invalid sensors, tilt past the 60 deg failure limit).
class Controller {
public:
    explicit Controller(Config config);

    void arm();          // clears state; the FIRST step after arm() seeds the
                         // history with 6 copies of the current frame
                         // (last_action = 0, entry_exit.md §1)
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& command, float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }  // ONNX input
    const Motors& last_raw_action() const { return last_raw_; }     // clipped raw (16)
    float last_gravity_z() const { return last_gravity_z_; }        // proj. gravity z
    bool entered() const { return entered_; }

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    std::array<Frame, History> history_{};  // newest at index 0
    Motors last_raw_{};                     // clipped raw action (16)
    Features last_obs_{};
    float last_gravity_z_ = -1.f;
    bool armed_ = false;
    bool entered_ = false;
};
}  // namespace as2w_himstrict_deploy
