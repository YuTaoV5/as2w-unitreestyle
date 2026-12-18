#pragma once

// RISE63 -- AS2W_V6.3_from0_model_2000 (delivery 2026-11-20, package
// AS2W-V6.3-from0-model2000-handoff-v3.2-physx-arm64_20261120).
//
// Contract source: runtime/contract.json + runtime/INTERFACE.md + manifest.yaml.
// Every value below is an ACTUAL delivered value; changing any of them is a NEW
// policy revision and requires the full offline chain again (parity -> sim2sim
// -> x86/ARM64 builds + audit).
//
//   * ONNX: model/actor.onnx, observation[1,53] float32 -> action[1,16]
//     float32 (opset 17, single file, policy mean only, no normalisation).
//   * 50 Hz (20 ms). Joint order (policy order): FR,FL,RR,RL x
//     (hip,thigh,calf) then the four foot wheels. NOTE this is the BY-LEG
//     grouping of the delivery, while deploy.yaml lists the joints in the
//     BY-TYPE order used by every earlier policy in this tree (so that the
//     shared publisher's hardcoded poses -- T1/T2-cal/prone -- and the
//     FixSquat fold indices 4..8 / 8..12 stay correct). The controller maps
//     between the two with the compile-time Pol2Cfg table below; nothing else
//     in the tree needs to know about the delivered order.
//   * obs53 = [gyro_b*0.25 (3) | projected gravity R^T[0,0,-1] (3) |
//     zero command*[2,2,0.25] (3, always 0) | q12 - [0,0.65,-1.3]*4 (12,
//     wheel q NOT used) | dq16*0.05 (16) | previous CLIPPED raw action (16)],
//     final clip +-100.
//   * action: wrapped = clip(raw,-100,100) (cached as next history);
//     leg target = 0.25*wrapped + SUPPORT_BIAS (rad); wheel target =
//     clip(5*wrapped, -98.47, 98.47) joint-side rad/s.
//     NO filter, NO interpolation, NO wheel lock, NO heading compensation,
//     action ramp strength 0 (delivered contract).
//   * PD: legs kp 40 / kd 1, wheels kp 0 / kd 1 (velocity), effort limits
//     60/60/90 legs and 15 wheels, speed guards 25/25/16.67 and 98.47.
//   * entry: quadruped ready pose (0/0.65/-1.3, all four wheels grounded,
//     root height 0.423439545 m), 16-dim action history zeroed, first policy
//     frame issues a target immediately. The delivered first-frame leg target
//     jump is up to 1.281 rad, which is why the FSM must NOT slam it in (see
//     the 0.5 s rise63 handoff in as2w_publish.cpp -- a 2 s blend makes the
//     robot sit back down mid-rise, measured in MuJoCo 2026-11-20).
//   * scope: rise from the quadruped ready pose onto the two REAR wheels and
//     hold with zero commands. No driving, braking-to-stand, stairs or
//     recovery; the delivery has no dismount and no exit logic at all.
//
// Deployment-layer additions (NOT part of the delivery contract; both are
// asserted by --offline-audit and are inert unless armed):
//   * empty-command guard: any nonzero command disarms (this policy was only
//     trained with command = [0,0,0]).
//   * reared-posture guard: after `posture_guard_delay_s` from arm(), the
//     policy must stay in the reared regime -- projected gravity X below
//     `reared_gravity_x` and |gravity Y| below `max_roll_gravity_y`. Falling
//     out of it disarms (the publisher then goes to EmergencyDamping), which
//     is the only fall detector available on hardware: the training
//     termination (base contact) is not measurable.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_rise63_deploy {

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
inline constexpr float LegKp = 40.f, LegKd = 1.f, WheelKd = 1.f;

// SUPPORT_BIAS in policy order (FR,FL,RR,RL x hip,thigh,calf).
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
inline constexpr float PostureGuardDelayS = 1.20f;   // covers the rise itself
inline constexpr float RearedGravityX = -.50f;       // < 30 deg from reared
inline constexpr float MaxRollGravityY = .60f;       // ~37 deg of roll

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

    // `command` must be [0,0,0]; kept in the signature so the shared
    // publisher needs no special case. Any nonzero value disarms.
    Targets step(const SensorState& sensors, const Vector3& command,
                 float age_seconds);

    // Diagnostics (publisher policy_diag.log / debug_policy.csv).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }  // policy order
    float last_gravity_x() const { return last_gravity_x_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool entered() const { return entered_; }

#ifdef AS2W_RISE63_REPLAY_TESTING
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
    std::array<float, MotorCount> previous_{};   // policy order, clipped
    Motors last_raw_{};                          // policy order raw ONNX
    Features last_obs_{};
    float last_gravity_x_ = 0.f;
    float last_gravity_y_ = 0.f;
    bool armed_ = false;
    bool entered_ = false;
    int frames_ = 0;
};
}  // namespace as2w_rise63_deploy
