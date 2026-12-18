#pragma once

// FLATSTEP SPEED-UP deployment (as2w-fs-all16-20261204, 2026-12-04) walking /
// stepping controller: a PEER of the flatstep v9 delivery entry. Same
// 57-obs / 16-act contract, same gains, same action decode; different ONNX,
// envelope caps, model_version and a deployment-layer command shaper.
// (vy speed-up (target |vy| <= 0.6 m/s); the vy06 lane was trained on the full vx +-1.6 / vy +-0.6 / wz +-1.6 domain)
//
// Contract source: package AS2W_FLATSTEP_v9_DEPLOY_20261126
// (README_FIRST.md, 00_合同/AS2W-16动作合同说明-20261126.md,
// 02_参考实现/{obs_builder,action_packer,gains_table,default_joint_pos}.*).
//
//   * ONNX: policy.onnx, input `obs` [batch,57] float32 ->
//     output `action` [batch,16] float32 (single file, opset 17).
//   * 50 Hz (20 ms). Joint order: legs (FL,FR,RL,RR) x (hip,thigh,calf) then
//     wheels (FL,FR,RL,RR) -- BY-LEG grouping; the shared r152_measured.map
//     maps by NAME, so the config/DDS order never matters here.
//   * obs57 = [gyro_b*0.25 (3) | gravity_b (3) | cmd(vx,vy,wz) (3) |
//              q-default legs (12) | 0,0,0,0 (4) | dq*0.05 (16) |
//              last_raw_action (16)]
//     The four wheel POSITIONS are structurally zero (Isaac's
//     joint_pos_rel_without_wheel); the wheel VELOCITIES are NOT zeroed.
//   * wrapper: NO clip (Isaac clips at +-100), NO tanh, NO filter, NO history
//     beyond last_action. q_target = default + raw*scale
//     (scale: hip 0.125, thigh/calf 0.25); dq_wheel = raw*5.0 rad/s.
//   * gains: legs kp 55 / kd 2 (UNCHANGED from training); wheels kp 0 / kd 1.0
//     (velocity servo; the wheel kd is the ONE contract delta of this revision:
//     trained 2.0 -> deployed 1.0 because the real robot runs wheel kd 1.0).
//   * entry: STANDING only (official pigeon-toe stance +-5 deg). The policy
//     cannot rise; the publisher's factorystand A-rise puts the robot there.
//   * fall detector (deployment layer): projected_gravity_b[2] > -0.52
//     (~59 deg tilt) — the delivered termination is "base contact", which
//     hardware cannot measure.
//
// Known and deliberately NOT fixed here (see 05_上机前必做-阻塞项/BLOCKERS.md):
//   #2 the zero-command output is not quiet (22-33 action reversals/s, mean
//      |da| ~0.20). The publisher's field-safety guard measures the resulting
//      target steps and the raw-action reversal rate; the policy itself is
//      unchanged.
//   #4 there is no brake/parking semantic: zero command = stand and zero wheel
//      speed, not active braking.
//   #5 lateral negative has 0.204 rad/m of parasitic yaw (spec <0.15).
// Any deviation from the values above is a new policy revision.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_quiet_acq_r_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 57;
inline constexpr std::size_t ActionDim = 16;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// Contract order (delivered): legs FL,FR,RL,RR x (hip,thigh,calf), then wheels
// FL,FR,RL,RR.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// policy index -> configuration (by-type) index. The shared publisher's map,
// stand poses and FixSquat all use the by-type order; the controller converts
// at the boundary exactly like glide/b14000 do.
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    0, 4, 8,      // FL hip, thigh, calf
    1, 5, 9,      // FR
    2, 6, 10,     // RL
    3, 7, 11,     // RR
    12, 13, 14, 15};

inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;   // obs[0:3]
inline constexpr float DqScale = .05f;     // obs[25:41]
inline constexpr float WheelScale = 5.f;   // rad/s per unit action
inline constexpr float LegScaleMax = .25f; // thigh/calf (hip is .125)
// CONTRACT DELTA vs fsall16 (trained kd 2.0): fields run wheel kd 1.0.
inline constexpr float LegKp = 55.f, LegKd = 2.f, WheelKd = 1.f;
inline constexpr float ActionClip = 100.f; // delivered clip, i.e. none
inline constexpr float FallGravityZ = -.52f;

// DEPLOYMENT-LAYER COMMAND SHAPER (2026-12-04). The 2026-12-04 transient
// acceptance measured start/brake pitch and wheel lift with a >= 0.1 s
// command ramp; an ideal stick STEP is not physical and the trained policy
// was never asked to survive it. The shaper is a per-axis rate limit on the
// command fed to the network (the envelope clamp still runs first). It is
// part of the deployed contract, not an option, and the offline tape parity
// bypasses it explicitly because the tape's command is already shaped.
inline constexpr float CommandAccelVx = 4.0f;   // m/s^2
inline constexpr float CommandAccelVy = 3.0f;   // m/s^2
inline constexpr float CommandAccelWz = 6.0f;   // rad/s^2
inline constexpr float CommandDecelVx = 5.0f;   // m/s^2
inline constexpr float CommandDecelVy = 3.0f;   // m/s^2
inline constexpr float CommandDecelWz = 6.0f;   // rad/s^2

// Delivered per-axis action scale, policy order: FL(h,t,c) FR(h,t,c)
// RL(h,t,c) RR(h,t,c).
inline constexpr std::array<float, LegJointCount> LegScalePolicy{
    .125f, .25f, .25f,
    .125f, .25f, .25f,
    .125f, .25f, .25f,
    .125f, .25f, .25f};

// Delivered default joint position (16), contract order.
inline constexpr std::array<float, MotorCount> Defaults{
    -.15f, .60f, -1.20f,   // FL hip, thigh, calf
    .15f, .60f, -1.20f,    // FR
    -.15f, .60f, -1.20f,   // RL
    .15f, .60f, -1.20f,    // RR
    0.f, 0.f, 0.f, 0.f};

// Deployment envelope hard caps (see deploy.yaml). The controller rejects any
// command outside the yaml envelope AND any yaml envelope outside these caps,
// so a mis-edited yaml cannot silently open the untested part of the training
// range.
//
// AS2W_FLATSTEP_HS_ENVELOPE (2026-11-28): BANK5900 high-speed build. The
// delivery's trained command domain is
//   * scripted manoeuvre (80 % of training envs): vx 1.45-2.55 m/s (acceptance
//     runs 2.00/2.10/2.15/2.175), yaw +-1.05 rad/s, vy 0;
//   * uniform command (20 % of envs): vx +-1.0, vy +-.45, wz +-1.65
//     (source/robot_lab_as2w/.../train_bank.py FastCfg).
// The deployed envelope is the manoeuvre plateau actually accepted in
// simulation: vx 2.175 m/s, wz 1.05 rad/s; vy stays at the trained +-0.45
// (the profile never commands lateral motion, so this is the uniform branch).
// The v9 build keeps 0.8/0.45/0.8 unchanged - this macro is only defined for
// the separate HS executable.
// Deployment envelope of THIS weight (what was actually measured in
// simulation; nothing wider may be commanded). The compiled caps are the
// hard ceiling check in deploy.yaml, same mechanism as flatstep v9.
inline constexpr float HardVxCap = .8;
inline constexpr float HardVyCap = .45;
inline constexpr float HardWzCap = .8;

// Compile-time model identity, checked against deploy.yaml `model_version`
// (see flatstep_controller.cpp load_config). Changing the weights is NOT a
// reason to change this string; changing the CONTRACT is. The HS build is a
// new contract (envelope + ramp + guard), so it carries its own identity.
inline constexpr const char* ModelVersion = "as2w-quiet-acoustic-r-20261212";

struct SensorState {
    Vector3 gyro{};                             // IMU gyro, BODY frame, rad/s
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                          // contract order (16)
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                            // raw ONNX action (16)
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    float vx_limit = .10f;
    float vy_limit = 0.f;
    float wz_limit = 0.f;
    // command shaper rates, read from deploy.yaml and validated there
    Vector3 command_accel{CommandAccelVx, CommandAccelVy, CommandAccelWz};
    Vector3 command_decel{CommandDecelVx, CommandDecelVy, CommandDecelWz};
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    void arm();          // clears state; last_action starts at zero
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& command,
                 float age_seconds);

    // Diagnostics (debug_policy.csv / policy_diag.log).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }
    float last_gravity_z() const { return last_gravity_z_; }
    bool entered() const { return entered_; }
    // How many frames had the command capped by the envelope (diagnostic; the
    // command is clamped rather than disarming the policy).
    unsigned long envelope_clamped() const { return envelope_clamped_; }

#ifdef AS2W_QUIET_ACQ_R_REPLAY_TESTING
    // Offline tape parity ONLY (never compiled into the field binary). The
    // delivered tape records the action the TRAINING side fed back, so the
    // wrapper's history is injected per frame; this compares obs / action /
    // targets independently instead of through our own recurrence.
    void replay_set_last_action(const Motors& a) { last_raw_ = a; }
    // The tape covers the full training envelope (|vx|<=0.8, |vy|<=0.45,
    // |wz|<=0.8); the deployment envelope is narrower on purpose, so parity
    // must bypass the envelope guard instead of narrowing the test.
    void replay_ignore_envelope() { replay_ignore_envelope_ = true; }
    // The tape command is ALREADY the shaped (ramped) command, so the
    // shaper must not run a second time when checking the obs/action path.
    void replay_ignore_ramp() { replay_ignore_ramp_ = true; }
#endif

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    Motors last_raw_{};
    Features last_obs_{};
    float last_gravity_z_ = -1.f;
    unsigned long envelope_clamped_ = 0;
    bool replay_ignore_envelope_ = false;
    bool replay_ignore_ramp_ = false;
    Vector3 shaped_command_{};   // last command fed to the network
    bool armed_ = false;
    bool entered_ = false;
};
}  // namespace as2w_quiet_acq_r_deploy
