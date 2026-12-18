#pragma once

// STAIR20 (AS2-W 20 cm stairs, model_10380, h20lf / wheel-feedback) controller.
//
// Contract source: delivery package AS2W_STAIR_20CM_H20LF_DEPLOY_20261130
// (manifest policy_id as2w-stair-20cm-h20lf-10380-20261130). Every value below
// is the delivered runtime/contract.py + observation.py + action.py ACTUAL
// value; the ONNX is model/policy_20cm.onnx ONLY (SHA256
// 299ab1513e4baa14ffe92bdd9e89d9f3de35c4e9611a839c0830983b65234780).
//
//   * ONNX interface: single input "obs" [batch,342] float32, single output
//     "action" [batch,16] float32. The command-blind estimator mask, the
//     leg-action low-pass (alpha 0.6) and the wheel-surface-speed cap
//     (0.65 m/s -> |a_wheel| <= 0.7558) are ALL baked inside the graph; the
//     deployment side must NOT apply any of them a second time.
//   * 50 Hz (20 ms). Joint order BY-LEG: (FL,FR,RL,RR) x (hip,thigh,calf),
//     then wheels FL,FR,RL,RR (policy order == runtime/contract.py POLICY_ORDER).
//   * obs342 = 6 history frames x 57, NEWEST FIRST; at entry all 6 frames equal
//     the current frame and last_action = 0 (observation.py reset_history).
//     Frame(57) = ang_vel_body*0.25(3) | projected_gravity_body(3) |
//     cmd*[2,2,0.25](3) | (q-q_default)(16, wheel q FORCED 0) |
//     dq*0.05(16, *** WHEEL dq KEPT = signed measured value ***) |
//     last_action(16, clipped raw).
//   * WHEEL dq IS THE DELIVERED CONTRACT DIFFERENCE from the older himstrict /
//     flatstep line: export_contract.json declares
//     wheel_velocity_observation = "signed measured joint velocity". Zeroing
//     the wheel dq slots makes this model collapse in 1-2 s (verified
//     2026-11-30 in MuJoCo).
//   * action: raw, NO tanh, NO extra low-pass, NO integrator; clip +-100.
//     legs q_target = default + 0.25*raw (kp 55 / kd 2);
//     wheels dq_target = 10.0*raw (kp 0 / kd 2, velocity servo).
//   * ONLY state: the 6-frame history and last_action = previous clipped raw.
//   * Entry pose: the delivered default stance (hips FL/RL -0.15, FR/RR +0.15,
//     thigh 0.60, calf -1.20, wheels 0), which is EXACTLY the factorystand A
//     end pose in the map frame (hip sign +1, hardware-confirmed 2026-11-23).
//   * Command: the package validates only cmd=(vx,0,0) with vx in [0.45,0.55]
//     (docs/entry_exit.md). vy and wz are LOCKED off (never verified); the
//     publisher feeds a fixed forward command (deploy.yaml command_vx = 0.50)
//     rather than a linear stick map, because intermediate stick commands are
//     outside the trained domain (training sampled vx in [0.45,0.55], and the
//     env zeroes |vx,vy| <= 0.2).
//   * Field-only outer guards (NOT part of the training contract; asserted by
//     the startup audit): wheel dq_target clamped to +-WheelFieldCap
//     (8.0 rad/s; the graph itself already caps at 7.558 rad/s = 0.65 m/s),
//     tilt stop at projected_gravity_z > -0.5 (60 deg, entry_exit.md §2).
// Any deviation from these values (scales, caps, gains, entry pose) is a new
// policy revision and requires the full offline chain again.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_stair20_deploy {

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
// Deployment-layer tilt stop: projected_gravity_z > -0.5 == 60 deg tilt
// (docs/entry_exit.md §2 failure definition; NOT a training-side termination).
inline constexpr float FallGravityZ = -.5f;
// Outer wheel-target cap for the field build. The delivered graph already caps
// |a_wheel| at 0.7558 (0.65 m/s / (0.086 m * 10)), i.e. 7.558 rad/s at the
// target; 8.0 rad/s is a deployment-layer assertion that can only ever clip a
// graph that has already been damaged. Field builds only: the replay binary
// compiles without it so tape parity is exact.
inline constexpr float WheelFieldCap = 8.f;

// default_joint_pos (16), by-leg order. Hips FL/RL -0.15, FR/RR +0.15 — the
// official pigeon-toe stance, identical values to the factorystand end pose in
// the map frame (hip sign +1). Thigh +0.60, calf -1.20, wheels 0.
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
    // Command envelope (delivery docs/entry_exit.md): vx only, trained band
    // [0.45, 0.55]; vy and wz are contract-locked at exactly 0.
    float vx_limit = .55f;
    float vy_limit = 0.f;
    float wz_limit = 0.f;
    // Fixed field command fed by the publisher after the dwell (see
    // deploy.yaml command_vx). Not a stick map: intermediate commands are
    // outside the trained domain.
    float command_vx = .50f;
};

Config load_config(const std::filesystem::path& yaml);

// Stairs policy. One step per 20 ms control frame; disarm and empty targets on
// any contract violation (out-of-envelope command, stale/invalid sensors, tilt
// past the 60 deg failure limit).
class Controller {
public:
    explicit Controller(Config config);

    void arm();          // clears state; the FIRST step after arm() seeds the
                         // history with 6 copies of the current frame
                         // (last_action = 0, observation.py reset_history)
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
}  // namespace as2w_stair20_deploy
