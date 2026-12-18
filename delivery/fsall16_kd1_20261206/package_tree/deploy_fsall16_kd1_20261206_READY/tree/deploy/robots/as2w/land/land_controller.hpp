#pragma once

// LAND -- as2w-landing-18b9-dr-hard-19000 (delivery 2026-11-26, package
// AS2W-18b9-DR-hard-19000_20261126, policy_id "18b.9-DR-hard-GPU1-19000").
//
// Skill: two-leg (rear-wheel support, body upright) -> four-wheel bearing
// transition, i.e. the "landing" that ends a rear-wheel glide. Every value in
// this header is an ACTUAL delivered value (runtime/joints.json,
// runtime/observations.json, runtime/policy.py, runtime/接口与接管.md,
// provenance/contract.json); changing any of them is a NEW POLICY REVISION and
// needs the full offline chain again (parity -> sim2sim -> x86/ARM64 + audit).
//
// DELIVERED CONTRACT
//   * ONNX: model/actor.onnx, opset 17, single file.
//       input  observation [batch,53] float32
//       output raw_action  [batch,16] float32
//     No history stack, no normaliser state, no phase, no CENet; the critic's
//     60-dim input is training-only. 50 Hz (20 ms), one inference per step.
//   * joint order (delivery): FR,FL,RR,RL x (hip,thigh,calf) then the four
//     feet FR,FL,RR,RL. deploy.yaml / the shared publisher use the BY-TYPE
//     order, so every axis goes through Pol2Cfg (identical to glide/b14000).
//   * obs[53]:
//       0-2   body gyro * 0.25
//       3-5   projected gravity in BODY frame (unit direction, NOT accel)
//       6-8   command (vx,vy,wz) -- constant ZERO for this skill, scaled 2,2,.25
//       9-20  leg q - reference (0, .65, -1.3) per leg
//       21-36 all 16 measured joint velocities * 0.05
//       37-52 previous POST-WRAPPER action (front clamp applied, +-100 clip,
//             before the 0.25 / 5 scales and before the bias)
//     Nothing else is clipped; the training-side observation noise is off.
//   * wrapper: leg target = bias + 0.25 * history; wheel target =
//     clip(5 * history, +-98.47) rad/s. Before the four-wheel Fz latch the two
//     FRONT wheel raw components are clipped to +-0.4 (i.e. +-2 rad/s); after
//     the latch the full range is allowed. History = clip(raw, +-100) with that
//     front clamp already applied (runtime/policy.py wrap()).
//   * first frame: history is initialised from the upstream `last_target`
//     ((last_target_leg - bias)/0.25 and last_target_wheel/5, clipped +-100),
//     NOT from zero. Controller::arm(previous_target) implements exactly that,
//     so a takeover from the glide stage is target-continuous on frame 0.
//   * PD (delivered): legs kp 40 / kd 1; wheels kp 0 / kd 1 (velocity servo).
//     Effort limits 60/60/90 Nm legs, 15 Nm wheels; URDF speed guards
//     25/25/16.67 and 98.47 rad/s belong to the simulator/low level.
//   * the delivery has NO exit manoeuvre, NO fall detector and NO timeout: the
//     outer FSM owns takeover, the cap and the dismount.
//
// DEPLOYMENT VARIANT -- THE ONE CONTRACT DEVIATION (documented, audited):
//   The delivered `landed` latch is "four wheels carry load": per wheel
//   Fz > 0.05*26*9.81 N and the sum > 0.4*26*9.81 N for 20 consecutive 2 ms
//   substeps. The AS2-W has NO wheel load cells, so the latch is replaced by a
//   body-attitude proxy supplied by the IMU: projected gravity_z <= -0.96
//   (pitch <= ~16 deg off level) for `landed_dwell_frames` consecutive 50 Hz
//   frames. Rationale measured on the delivered tape (replay/sensor_tape.npz,
//   3 initial states): the real Fz latch fires at t = 0.32-0.34 s when
//   gravity_z is already -0.995..-0.999, and the front-wheel raw action the
//   policy asks for after the latch stays within +-0.56 (target <= ~2.8 rad/s),
//   i.e. the release changes very little. Keeping the clamp LONGER than the
//   delivery is the safe direction: it can only slow the front wheels.
//   This deviation is asserted by --offline-audit and must be named in every
//   field brief.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_land_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 53;
inline constexpr std::size_t ActionDim = 16;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;

// deploy.yaml (BY-TYPE) order -- the order the shared publisher uses for
// hardcoded poses, the FixSquat fold and every other controller in this tree.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Policy (delivery) order -> configuration order.
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    1, 5, 9,     // FR hip thigh calf
    0, 4, 8,     // FL
    3, 7, 11,    // RR
    2, 6, 10,    // RL
    13, 12, 15, 14};  // FR FL RR RL foot

// ---- delivered constants (runtime/joints.json + runtime/policy.py) -------
inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;      // obs[0:3]
inline constexpr float DqScale = .05f;        // obs[21:37]
inline constexpr float LegScale = .25f;       // leg_action_scale_rad
inline constexpr float WheelScale = 5.f;      // rad/s per unit action
inline constexpr float WheelTargetClip = 98.47f;
inline constexpr float ActionClip = 100.f;    // "generic clip", i.e. none
inline constexpr float FrontRawClip = .4f;    // pre-latch front wheel raw clip
inline constexpr float LegKp = 40.f, LegKd = 1.f, WheelKd = 1.f;

// command scales (obs[6:9]); the command itself is constant zero.
inline constexpr std::array<float, 3> CommandScale{2.f, 2.f, .25f};

// observation q reference, policy order legs only (0, .65, -1.3) per leg.
inline constexpr std::array<float, LegJointCount> Reference{
    0.f, .65f, -1.3f,
    0.f, .65f, -1.3f,
    0.f, .65f, -1.3f,
    0.f, .65f, -1.3f};

// target offset bias, policy order legs only (runtime/joints.json
// target_offset; exact float32 values from provenance/contract.json).
inline constexpr std::array<float, LegJointCount> Bias{
    .187595397233963f, .6661548614501953f, -1.13314688205719f,      // FR
    -.186934694647789f, .6661549210548401f, -1.133676528930664f,    // FL
    .16516348719596863f, .6643236875534058f, -1.1530039310455322f,  // RR
    -.16450278460979462f, .6643238663673401f, -1.153533697128296f}; // RL

// Deployment latch proxy defaults (see the header comment). The yaml may
// narrow these (later release) but never widen them.
inline constexpr float HardLandedGravityZ = -.96f;   // <= this means "level"
inline constexpr int HardLandedDwellFrames = 3;      // 60 ms of 50 Hz frames
inline constexpr int HardLandedDwellFramesMax = 25;  // 0.5 s
// Fall guards (deployment layer; the delivery has none). On its back the body
// gravity_z goes positive, a large roll excursion means the landing failed.
inline constexpr float FallGravityZMax = .5f;
inline constexpr float FallRollAbs = .6f;            // |gravity_y| ~ 37 deg roll
inline constexpr int FallDwellFrames = 10;           // 0.2 s

struct SensorState {
    Vector3 gyro{};                        // IMU gyro, BODY frame, rad/s
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                     // CONFIG order (16), model frame
    Motors velocity{};                     // CONFIG order (16), model frame
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                       // post-wrapper action, policy order
    bool landed = false;                   // latch state used for this frame
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    // Deployment latch proxy (yaml). Bounded by the compiled hard caps above.
    float landed_gravity_z = HardLandedGravityZ;
    int landed_dwell_frames = HardLandedDwellFrames;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    // Zero history (only for a cold start; NOT the delivered first-frame
    // contract -- prefer arm(previous_target)).
    void arm();
    // Delivered first-frame contract: seed the history from the last target
    // the publisher sent before the takeover (CONFIG order: legs use q, wheels
    // use dq). This makes the first landing target equal to that target.
    void arm(const Motors& previous_target);
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, float age_seconds);

    // Diagnostics (debug_policy.csv / policy_diag.log).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }  // post-wrapper
    // The unmodified actor output of this frame (policy order, pre-wrapper).
    // Diagnostics/parity only; nothing downstream consumes it.
    const Motors& last_model_action() const { return last_model_; }
    float last_gravity_z() const { return last_gravity_z_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool landed() const { return landed_; }
    int frames() const { return frames_; }

#ifdef AS2W_LAND_REPLAY_TESTING
    // Offline tape parity ONLY (never compiled into the field binary). The
    // delivered tape carries the history the training side used, so inject it
    // per frame and compare obs / raw / target independently.
    void replay_set_history(const Motors& h_policy_order);
    void replay_set_landed(bool landed);
#endif

private:
    void seed_history(const Motors& previous_target_config_order);

    Config config_;
    isaaclab::OrtRunner runner_;
    Motors last_raw_{};       // policy order, post-wrapper (front clamp + clip)
    Motors last_model_{};     // policy order, raw actor output (diagnostics)
    Features last_obs_{};
    float last_gravity_z_ = -.1f;
    float last_gravity_y_ = 0.f;
    int landed_streak_ = 0;
    int fall_streak_ = 0;
    int frames_ = 0;
    bool landed_ = false;
    bool armed_ = false;
};
}  // namespace as2w_land_deploy
