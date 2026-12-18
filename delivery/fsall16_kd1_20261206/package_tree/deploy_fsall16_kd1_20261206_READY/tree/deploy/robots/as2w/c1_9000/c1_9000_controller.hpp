#pragma once

// C1-9000 -- AS2W_V6.6_C1_9000 (delivery 2026-11-26, package
// AS2W-V66-C1-9000-deployment-prep-v3.2_20261126).
//
// Contract source: runtime/contract.json + runtime/INTERFACE.md + manifest.yaml.
// Every value below is an ACTUAL delivered value; changing any of them is a NEW
// policy revision and requires the full offline chain again
// (parity -> sim2sim -> x86/ARM64 builds + audit).
//
// Same start2end rear-wheel-rise family as B14000 (V6.6, 2026-11-25) and
// RISE63 (V6.3, 2026-11-20). Observation layout, action wrapper, front-wheel
// mask, entry pose and support bias are BIT-IDENTICAL to B14000. The two
// delivered differences are:
//   * NETWORK WEIGHTS (model_9000.pt -> actor.onnx, SHA
//     188234cdc00d2ec2576355d821fc19cad0d7a05257ec9ced3e395fafafd51d28).
//   * LEG PD GAINS 25 / 0.8 (B14000 was 40 / 1). Wheels stay kp 0 / kd 0.5
//     (B14000 published 1; this delivery's contract.json says 0.5 and the
//     INTERFACE.md table repeats 0.5, so 0.5 is the delivered value here).
//
//   * ONNX: model/actor.onnx, observation[1,53] float32 -> action[1,16]
//     float32 (opset 17, single file, policy mean only, no normalisation).
//   * 50 Hz (20 ms). Joint order (policy order): FR,FL,RR,RL x
//     (hip,thigh,calf) then the four foot wheels (FR,FL,RR,RL). deploy.yaml
//     uses the BY-TYPE order of this tree; the controller maps with Pol2Cfg.
//   * obs53 = [gyro_b*0.25 (3) | projected gravity R^T[0,0,-1] (3) |
//     zero command*[2,2,0.25] (3, always 0) | q12 - [0,0.65,-1.3]*4 (12,
//     wheel q NOT used) | dq16*0.05 (16) | previous CLIPPED+MASKED raw
//     action (16)], final clip +-100.
//   * action: wrapped = clip(raw,-100,100), front wheels (12,13) forced to 0
//     (cached as next history); leg target = 0.25*wrapped + SUPPORT_BIAS;
//     wheel target = clip(5*wrapped, -98.47, 98.47) joint-side rad/s. NO
//     filter, NO interpolation, NO wheel lock, NO heading compensation.
//   * PD: legs kp 25 / kd 0.8, wheels kp 0 / kd 0.5 (velocity), effort limits
//     60/60/90 legs and 15 wheels.
//   * entry: quadruped ready pose (0/0.65/-1.3, all four wheels grounded,
//     root height 0.423439545 m), 16-dim action history zeroed. The delivered
//     first-frame leg target jump from this entry pose reaches 1.457 rad
//     (front knee, the flagged risk in the README); the deployment takes over
//     from the factorystand A end pose on the SAME frame (no blend, 2026-11-25
//     standard), so the real jump is bounded by that pose difference.
//   * scope: rise from the quadruped ready pose onto the two REAR wheels.
//     No driving, braking-to-stand, stairs or recovery; the delivery has no
//     dismount and no exit logic at all.
//
// Deployment-layer additions (NOT part of the delivery contract; all asserted
// by --offline-audit and inert unless armed):
//   * empty-command guard: any nonzero command disarms (trained at zero only).
//   * reared-posture guard: after `posture_guard_delay_s` from arm(), the
//     policy must stay in the reared regime -- projected gravity X below
//     `reared_gravity_x` and |gravity Y| below `max_roll_gravity_y`.
//   * settled detector (`reared_settled()`): stricter, only used by the FSM to
//     tell the operator the posture is ready for the glide handover. It never
//     stops anything.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_c1_9000_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 53;
inline constexpr std::size_t ActionDim = 16;

inline constexpr std::size_t ConfigurationJointCount = 16;

using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// deploy.yaml (BY-TYPE) order. This is the order the shared publisher uses for
// hardcoded poses and the FixSquat fold; every other policy in this tree uses
// it too.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Policy (delivery) order -> configuration order.
//   policy: FR,FL,RR,RL x (hip,thigh,calf), then FR,FL,RR,RL foot
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    1, 5, 9,     // FR hip thigh calf
    0, 4, 8,     // FL
    3, 7, 11,    // RR
    2, 6, 10,    // RL
    13, 12, 15, 14};  // FR FL RR RL foot

// Delivery contract constants.
inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;
inline constexpr float DqScale = .05f;
inline constexpr float LegScale = .25f;
inline constexpr float WheelScale = 5.f;
inline constexpr float WheelTargetClip = 98.47f;
inline constexpr float ActionClip = 100.f;
inline constexpr float ObsClip = 100.f;
// C1-9000 delivery gains (runtime/contract.json control block).
inline constexpr float LegKp = 25.f, LegKd = .8f, WheelKd = .5f;

// The front wheel actions (policy order 12/13 = FR/FL foot) are masked to
// zero after the clip, before the history and the targets.
inline constexpr std::array<std::size_t, 2> MaskedActionIndices{12, 13};

// action_leg_bias_rad in policy order (FR,FL,RR,RL x hip,thigh,calf).
// Bit-identical to RISE63 / B14000 (contract action_leg_bias_rad).
inline constexpr std::array<float, LegJointCount> SupportBias{
    .187595397233963f, .6661548614501953f, -1.13314688205719f,
    -.186934694647789f, .6661549210548401f, -1.133676528930664f,
    .16516348719596863f, .6643236875534058f, -1.1530039310455322f,
    -.16450278460979462f, .6643238663673401f, -1.153533697128296f};

// Observation reference q (per leg hip/thigh/calf; wheel slots unused).
inline constexpr std::array<float, LegJointCount> QReference{
    0.f, .65f, -1.3f, 0.f, .65f, -1.3f,
    0.f, .65f, -1.3f, 0.f, .65f, -1.3f};

// Default posture = the delivery's quadruped ready pose, in CONFIG order
// (hips 0, thighs +0.65, calves -1.3, wheels 0). This is the A/FixStand
// target and the B-gate reference pose.
inline constexpr std::array<float, MotorCount> Defaults{
    0.f, 0.f, 0.f, 0.f,
    .65f, .65f, .65f, .65f,
    -1.3f, -1.3f, -1.3f, -1.3f,
    0.f, 0.f, 0.f, 0.f};

// Deployment posture-guard defaults (see the header comment).
// 2026-11-26 field evidence: 1.2 s was TOO EARLY for this delivery. In the
// 14:12/14:15 runs the posture guard disarmed PolicyRise at exactly frame 61
// (1.22 s) while the body was still on four wheels (projected gravity X near 0,
// i.e. > -0.50), so it false-tripped and killed the rise. The C1-9000 delivery
// takes ~4.0 s to complete its rise (its own S2 evidence: rise done at 4.02 s),
// so the exemption must cover that window. 4.5 s keeps the guard armed for the
// end of the rise and the whole reared hold (the phase where a fall matters)
// while never firing on a legitimate slow rise.
inline constexpr float PostureGuardDelayS = 4.50f;
inline constexpr float RearedGravityX = -.50f;       // < 30 deg from reared
inline constexpr float MaxRollGravityY = .60f;       // ~37 deg of roll

// "Settled on the rear wheels" detector for the glide handover. Strict on
// purpose: near-vertical projected gravity with a small roll, held for
// `SettledWindowS`. Informational only (the FSM logs it and lets B through);
// it never commands anything by itself.
inline constexpr float SettledGravityX = -.90f;
inline constexpr float SettledRollGravityY = .30f;
inline constexpr float SettledWindowS = .30f;

struct SensorState {
    Vector3 gyro{};                              // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                           // CONFIG order (16)
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};    // wrapped leg action (12, policy order) + wheel target
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    // No motion command channel exists for this policy; the shared publisher
    // is given zeros and the controller disarms on anything else.
    float vx_limit = 0.f, vy_limit = 0.f, wz_limit = 0.f;
    float posture_guard_delay_s = PostureGuardDelayS;
    float reared_gravity_x = RearedGravityX;
    float max_roll_gravity_y = MaxRollGravityY;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    void arm();     // clears the 16-dim action history (contract first frame)
    void stop();
    bool armed() const { return armed_; }

    // `command` must be [0,0,0]; kept in the signature so the shared publisher
    // needs no special case. Any nonzero value disarms.
    Targets step(const SensorState& sensors, const Vector3& command,
                 float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }  // policy order
    float last_gravity_x() const { return last_gravity_x_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool entered() const { return entered_; }
    // Rear-wheel stance detector (deployment layer, see header comment).
    bool reared_settled() const { return settled_; }
    float risen_seconds() const { return risen_seconds_; }

#ifdef AS2W_C1_9000_REPLAY_TESTING
    // Offline tape parity only (never compiled into the publish binary).
    void replay_inject_history(const std::array<double, MotorCount>& action) {
        for (std::size_t i = 0; i < MotorCount; ++i)
            previous_[i] = static_cast<float>(action[i]);
        entered_ = true;
    }
#endif

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    std::array<float, MotorCount> previous_{};   // policy order, clipped+masked
    Motors last_raw_{};                          // policy order raw ONNX
    Features last_obs_{};
    float last_gravity_x_ = 0.f;
    float last_gravity_y_ = 0.f;
    float settled_for_s_ = 0.f;
    float risen_seconds_ = 0.f;
    bool settled_ = false;
    bool armed_ = false;
    bool entered_ = false;
    int frames_ = 0;
};
}  // namespace as2w_c1_9000_deploy
