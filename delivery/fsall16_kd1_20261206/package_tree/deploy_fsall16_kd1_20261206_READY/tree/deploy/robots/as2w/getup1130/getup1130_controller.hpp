#pragma once

// GETUP1130 -- AS2-W fall recovery, dual slot (delivery
// AS2W_FALLRECOVERY_DUAL_DEPLOY_20261130, policy_id
// as2w-fallrecovery-dual-20261130).
//
// Two 42 obs / 12 act get-up policies plus the delivered handover FSM:
//   random_getup (model_159, SHA bcfd82be...3c4cf, ONNX 670ff467...259b2)
//   push_retry   (model_119, SHA 22601d1f...d4f6b, ONNX fa1bc7b4...dbedfd)
// Contract source: the package's runtime/ (contract.py / observation.py /
// action.py / fsm.py / policy_runtime.py). This file is a 1:1 port of that
// reference implementation; `tools/getup1130_cpp_parity.py` renders the
// package's own `replay/tape_chain_synthetic.npz` (real weights, real chain,
// 240 frames, contains the 2.00 s push disturbance and the 4.78 s handoff) to
// the replay fixture and this controller must reproduce obs / raw / staged /
// output / command to <=1e-5 on it.
//
// OBSERVATION (42), index == package docs/observation_contract.md:
//   0:3    root_ang_vel_b  (IMU gyro, body frame)
//   3:6    projected_gravity_b = R^T [0,0,-1]  (upright z = -1, i.e. up = -obs[5])
//   6:18   q_leg - default (rad, NOT scaled)
//   18:30  dq_leg (rad/s)
//   30:42  previous FINAL chain output (normalized, i.e. output AFTER staged ->
//          righting -> blend, before the 0.35 scale). Not the raw ONNX action
//          and not the radian target. Reset to 0 at entry.
// Joint frame: part-major [FL,FR,RL,RR] x [hip,thigh,calf], wheels last. The
// hardware slots come from config/r152_measured.map (hip sign +1, 2026-11-23).
//
// ACTION (12) -> 12 leg targets, every 20 ms (docs/action_contract.md):
//   entry/plant/extend staged ramp, righting blend, latch handoff, stand
//   integral, 0.35 action scale, angle clip (lo+0.06, hi-0.06), then the
//   command_safety layer (0.5*effort torque budget incl. kd*|dq| + 12 rad/s
//   target rate). Wheels are NOT policy outputs: held at the angle latched at
//   entry (see the wheel note below).
//   Legs kp 85 / kd 3.2 in every phase; the 55/2 walking stand is NOT used.
//
// DELIVERED-VS-DEPLOYMENT DIFFERENCES (each one is deliberate, documented in
// 部署测试/02_现场操作/GETUP1130_摔倒起身双策略现场启动_20261130.md):
//  1. Wheels. Delivery: q_target = 0, kp 25, kd 4 (Isaac `foot` actuator, whose
//     torque PhysX capped at 8.25 Nm). LowCmd has no torque cap, and the
//     measured wheel angle at entry is not 0, so the delivered recipe cannot be
//     reproduced literally: 25 * pi ~ 78 Nm of position error would be
//     requested while lying down. Field recipe (default here) = pure damping
//     kp 0 / kd 2 with dq_target 0, the same recipe every accepted rise/hold
//     build on this robot uses (getup1199 20261116-161825: 25/4 diverged on the
//     FL wheel into a ~13.6 Nm limit cycle and tripped the board protection).
//     `wheel_position_hold: true` in deploy.yaml selects the delivery pair at
//     the LATCHED entry angle instead; that is a separate, not-yet-accepted
//     actuation contract (there is deliberately no CLI switch for it).
//  2. Sim-privileged inputs. The chain consumes height h, four-wheel load,
//     body speed and body spin, none of which exist as sensors on AS2-W. The
//     deployment estimators are the getup1199 pair, validated 2026-11-13
//     against the training evaluator (40/40 rise identical):
//       height = min over legs of leg-FK wheel-axle height (wheel radius .086)
//       wheels_loaded ~ all four wheels quiet (max |wheel dq| < 0.35 rad/s)
//       speed ~ .086 * max |wheel dq|,  spin ~ |gyro|
//     `TaskSignals` lets the offline replay inject the tape's own signals so
//     the chain parity stays exact; the field path uses estimate().
//  3. h < 0.10 abort is only applied while up > 0.50: the FK height assumes the
//     wheels carry the body and is meaningless with the robot lying on its side
//     with the legs in the air (that entry family is in the delivery scope).
//     The other abort conditions are the delivered ones, unchanged.
//  4. --safe-kd: the training CLI used 2.0 while the delivered reference
//     implementation (runtime/action.py) feeds the actuator kd 3.2 into the
//     torque budget. We follow runtime/action.py because it is the parity
//     oracle; effect = a marginally tighter torque budget (<=1.2 Nm at 1 rad/s).
//
// Any other deviation (scales, gains, ramps, thresholds, the 12 s cap) is a new
// policy revision and needs the whole offline chain again.

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_getup1130_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegAxisCount = 12;
inline constexpr std::size_t ObsCount = 42;
inline constexpr std::size_t ActCount = 12;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Legs = std::array<float, LegAxisCount>;
using Action = std::array<float, ActCount>;
using Features = std::array<float, ObsCount>;

// Contract order (package model/gains_table.json, part-major).
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// default_joint_pos (16), the same vector in obs, action offset and the entry
// normalisation. NOT the official stand pose and NOT the 55/2 walking contract.
inline constexpr Motors Defaults{0.f, 0.f, 0.f, 0.f,
                                 .8f, .8f, .8f, .8f,
                                 -1.6f, -1.6f, -1.6f, -1.6f,
                                 0.f, 0.f, 0.f, 0.f};

inline constexpr float StepDt = .02f;          // 50 Hz
inline constexpr float ActionScale = .35f;
inline constexpr float ActionClip = 2.f;
inline constexpr float LegKp = 85.f;
inline constexpr float LegKd = 3.2f;
inline constexpr float WheelRadius = .086f;
// Delivered wheel pair (docs/action_contract.md §4) and the field recipe
// (see note 1 in the header block).
inline constexpr float WheelContractKp = 25.f;
inline constexpr float WheelContractKd = 4.f;
inline constexpr float WheelDampKp = 0.f;
inline constexpr float WheelDampKd = 2.f;

// Raw measured hardware frame -> 12-leg policy frame: the map file already
// supplies slot + sign; this is the *order* the controller consumes (part
// major), identical to the map file order. Kept here so the replay fixture
// generator and the field build agree on the column order.
enum class Stage { Idle, Rise, StandHold, Handoff, Abort };
enum class Slot { RandomGetup, PushRetry };
inline const char* stage_name(Stage s) {
    switch (s) {
    case Stage::Idle: return "IDLE";
    case Stage::Rise: return "RISE";
    case Stage::StandHold: return "STAND_HOLD";
    case Stage::Handoff: return "HANDOFF";
    case Stage::Abort: return "ABORT";
    }
    return "?";
}
inline const char* slot_name(Slot s) {
    return s == Slot::PushRetry ? "push_retry" : "random_getup";
}

struct SensorState {
    Vector3 gyro{};                            // IMU gyro, body frame, rad/s
    std::array<float, 4> body_to_world_wxyz{};  // Hamilton wxyz, body -> world
    Motors position{};                          // policy order, rad
    Motors velocity{};                          // policy order, rad/s
    // REPLAY ONLY. The delivered chain tape's projected gravity is a synthetic
    // vector ([0,0,-up]) that no unit quaternion reproduces, so the offline
    // fixture injects obs[3:6] directly to keep the parity exact. The field
    // path never sets this flag and always derives the gravity from the IMU
    // quaternion.
    Vector3 gravity_b_override{};
    bool has_gravity_b_override = false;
};

// The four quantities the chain needs and the robot cannot measure. Populated
// from the delivered sim tape in the offline replay, from estimate() in the
// field.
struct TaskSignals {
    float height = 0.f;      // body height above ground, m
    float up = 1.f;          // -projected_gravity_b.z = cos(tilt)
    bool wheels_loaded = false;
    float speed = 0.f;       // |body linear velocity|, m/s
    float spin = 0.f;        // |body angular velocity|, rad/s
};

struct MotorTarget {
    float q = 0, dq = 0, kp = 0, kd = 0;
};
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Action action{};      // final normalized chain output (obs[30:42] source)
    bool active = false;
};

struct Config {
    std::filesystem::path onnx_random_getup;
    std::filesystem::path onnx_push_retry;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{}, effort_limit{};
    float effort_fraction = .9f;
    Legs angle_lower{}, angle_upper{};
    float dt = StepDt;

    // staged rise (training contract, runtime/contract.py)
    Legs staged_crouch{};
    float staged_authority = .42f;
    float entry_ramp0 = .22f, entry_ramp1 = .50f;
    float plant_ramp0 = .22f, plant_ramp1 = 1.10f;
    float extend_ramp0 = 1.45f, extend_ramp1 = 1.20f;

    // righting blend
    float righting_delta = .22f / .35f;
    float righting_up_full = .82f, righting_up_span = .35f;

    // stable / latch / integral
    float stable_height = .27f, stable_speed = .08f, stable_spin = .18f;
    float latch_quiet_s = .45f, latch_min_height = .25f, blend_tau_s = .85f;
    float integral_min_height = .25f, integral_decay = .04f;
    float integral_gain = 1.10f, integral_clip = .34f;

    // scale + clip + command safety
    float action_scale = ActionScale, action_clip = ActionClip;
    float command_margin = .06f;
    float safe_torque_frac = .5f, safe_vel_max = 12.f, safe_kd = LegKd;

    // wheels
    float wheel_hold_kp = WheelDampKp, wheel_hold_kd = WheelDampKd;
    bool wheel_position_hold = false;

    // deployment gates
    float entry_min_up_z = .30f;       // reject inverted / on-the-back entry
    float entry_max_height_est = .30f; // reject a standing start (H > 0.42 live)
    float entry_wheel_quiet_dq = .35f;
    float getup_cap_s = 12.f;

    // deployment pre-open phase (FixCrouchLite; only when the measured legs are
    // outside the contract envelope, which the real Y-prone pose always is)
    float preopen_seconds = 2.5f;
    float preopen_hold_s = 1.5f;
    float preopen_calf = -2.22f;
    float preopen_hip = .50f;

    // disturbance / retry (deployment-side proxy, docs/entry_exit.md §3)
    bool enable_retry = true;
    float retry_up_drop = .12f, retry_up_drop_window = .30f;
    float retry_ang_vel = 2.5f;
    float retry_height_lo = .16f, retry_height_hi = .42f;

    // abort (docs/entry_exit.md §5)
    float abort_height = .10f;
    float abort_up = -.55f, abort_overturn_s = 3.f;
    float height_abort_min_up = .50f;  // see note 3 in the header block
};

Config load_config(const std::filesystem::path& yaml);

// True when every leg is inside the contract envelope with the 0.06 rad clip
// margin, i.e. exactly the interval the action chain can command.
bool in_envelope(const Legs& q, const Config& config);

class Controller {
public:
    explicit Controller(Config config);

    // Enter the get-up: clears the chain, latches nothing yet. The first step()
    // captures `initial` from the measured q (fsm.enter(q_enter)).
    void arm();
    void stop();
    bool armed() const { return armed_; }
    bool initialized() const { return initialized_; }

    // Field path: estimators replace the sim-privileged inputs.
    Targets step(const SensorState& sensors, float age_seconds);
    // Replay path: inject the delivered tape's own task signals.
    Targets step(const SensorState& sensors, const TaskSignals& signals,
                 float age_seconds);
    // Shared-publisher signature. This contract has no velocity commands; any
    // nonzero command disarms (defensive only).
    Targets step(const SensorState& sensors, const Vector3& command,
                 float age_seconds);

    // Sim-privileged inputs -> deployment estimators (note 2).
    TaskSignals estimate(const SensorState& sensors) const;
    static float height_estimate(const Legs& legs);

    // Diagnostics.
    const Features& last_observation() const { return last_obs_; }
    const Action& last_raw_action() const { return last_raw_; }
    const Action& last_output() const { return last_output_; }
    // Post-righting staged target (the package tape's `staged` column).
    const Legs& last_staged() const { return last_staged_; }
    const Legs& last_command() const { return last_command_; }
    const Legs& last_bias() const { return bias_; }
    float last_up() const { return last_up_; }
    float last_height() const { return last_height_; }
    float blend() const { return blend_; }
    int policy_frames() const { return policy_frames_; }
    int steady_frames() const { return steady_frames_; }
    int latch_frames() const { return latch_frames_; }
    Stage stage() const { return stage_; }
    Slot slot() const { return slot_; }
    bool handoff_ready() const { return stage_ == Stage::Handoff; }
    bool aborted() const { return stage_ == Stage::Abort; }
    const char* abort_reason() const { return abort_reason_; }
    bool retry_switched() const { return retry_switched_; }
    // Wheel reference latched at entry (diagnostics / the publisher's hold).
    const std::array<float, 4>& wheel_reference() const { return wheel_reference_; }

private:
    void reset(const Legs& q_enter);

    Config config_;
    isaaclab::OrtRunner random_getup_;
    isaaclab::OrtRunner push_retry_;

    Legs initial_norm_{};   // (q_enter - defaults) / action_scale, latched
    Action previous_{};     // final normalized output (obs[30:42])
    Action last_raw_{};
    Action last_output_{};
    Legs last_staged_{};
    Legs bias_{};
    Legs last_command_{};
    std::array<float, 4> wheel_reference_{};
    Features last_obs_{};

    int policy_frames_ = 0;   // age counter (age = frames * dt)
    int steady_frames_ = 0;
    int latch_frames_ = 0;
    float blend_ = 0.f;
    float last_up_ = 1.f;
    float last_height_ = 0.f;
    bool armed_ = false;
    bool initialized_ = false;
    bool retry_switched_ = false;

    Stage stage_ = Stage::Idle;
    Slot slot_ = Slot::RandomGetup;
    const char* abort_reason_ = "";

    // 0.30 s up-history for the retry trigger (fsm._detect_disturbance).
    std::array<float, 32> up_hist_{};
    int up_hist_count_ = 0, up_hist_head_ = 0;
    float low_up_since_ = -1.f;
};

}  // namespace as2w_getup1130_deploy
