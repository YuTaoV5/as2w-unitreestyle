#pragma once

// AS2-W "T15 layered" rolling policy (as2w-layered-t15-20261117).
//
// Contract sources (S0/S1/S2 validated on this server, see
// 部署测试/04_调试记录/logs/20261116_t15_layered_s0_receive.md,
// ..._s1_parity.md, ..._s2_sim2sim.md and the delivery package
// 部署参考/as2w_layered_rolling_test/as2w-t15-layered-delivery-20261117):
//   - training env snapshot runs/as2w-yaw-physics-aware-retrain-20261115
//     (git 1b0e0776, source/semantic/) + reproduce.sh env values
//   - observation 65 / action 14, 20 ms policy step, no ONNX state input
//   - obs layout (contract ACTIVE_TRAINER_PLANT_OBS_ACTION.json):
//     0:3 command (vx-0.4, vy, wz) * AS2W_COMMAND_GAIN=8 (run value,
//        code default 1 -- reproduce.sh:62); 3:6 body angular rate;
//     6:9 projected gravity (standing z=-1); 9 constant 0.4;
//     10:22 legs minus default joint pos [hip 0, thigh .8, calf -1.6]
//     (init_state.joint_pos, training source); 22:26 wheel angles wrapped
//     to +-2*pi; 26:42 sixteen joint rates; 42:58 previous EFFECTIVE
//     action in the 16-channel semantic expansion (legs raw +
//     K/16*(tanh(u_common)+tanh(u_yaw)*side)); 58:60 0.62 s phase;
//     60:64 zero-speed wheel delta /0.20 clipped +-3 (zero commands
//     only); 64 all-zero-command flag.
//   - action 14: legs = default + 0.35 * action[:12] (training wrapper
//     has NO clip and NO joint-limit clamp -- PhysX enforces limits
//     in-solver; the publisher's field guards are the hardware backstop);
//     channels 12/13 are DISCARDED and overwritten by the delivered
//     LayeredWheelController (closed-loop wheel law, frozen parameters).
//   - LayeredWheelController: u_common = arctanh(vx_served/(r*K)) with
//     1 m/s^2 slew and 0.99 tanh ceiling; u_yaw = closed-loop integral
//     on the yaw-rate error, kp 3.0, deadband 0.004, per-command bound
//     from the measured teacher channel table * 1.17, zero-command
//     decay 0.75/step, sub-1e-3 snap to zero, command watchdog 250
//     steps (5 s); u_yaw sign is INVERTED relative to wz_cmd (plant
//     calibration). set_command is called every policy step (any call
//     refreshes the watchdog; a fresh non-zero yaw command re-seeds the
//     integral at the teacher's steady channel).
//   - four wheel targets: K*tanh(u_common) + K*tanh(u_yaw)*side,
//     side = (+1,-1,+1,-1) over (FL,FR,RL,RR), clipped to +-98.47 rad/s.
//   - commands enter the observation UNFILTERED (training used step
//     commands; there is no command filter in this contract -- the
//     publisher must not slew them into the observation either).
//   - obs[3:6] uses body-frame angular velocity directly (IMU gyro =
//     training root_ang_vel_b semantics). The delivery's own MuJoCo
//     reference script rotates the already-body-frame qvel[3:6] -- a
//     documented MuJoCo-side quirk; the hardware follows the TRAINING
//     semantics (this file), like the armD adapter before it.
//   - gyro filtering: the training contract has NO gyro filter
//     (all delivered matrices ran unfiltered). The delivery's
//     "10-20 Hz on hardware" note is an un-validated option; per the
//     three-way contract rule any filter is a NEW revision needing its
//     own offline chain, so load_config REJECTS gyro_filter_hz != 0.
//   - ONNX model uses external data (as2w_layered_t15.onnx.data);
//     the .onnx and the sidecar must sit next to each other under the
//     ORIGINAL file names -- load_config verifies both SHA256s.

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_t15_deploy {
inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t FeatureCount = 65;
inline constexpr std::size_t ActionCount = 14;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, FeatureCount>;
using Action14 = std::array<float, ActionCount>;

struct SensorState {
    Vector3 gyro{};                        // body-frame angular velocity (IMU)
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                      // policy joint order, zero/sign applied
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                       // [0:12] leg actions, [12:16] wheel
                                          // targets rad/s, for logging
    bool active = false;
};

struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = .02f;
    // Speed envelope from deploy.yaml (training-declared domain).
    float vx_limit = .20f;
    float wz_limit = .12f;
    // Frozen wrapper constants (hard-validated by load_config).
    float leg_action_scale = .35f;
    float semantic_k = 4.f;
    float wheel_radius = .086f;
    float wheel_speed_limit = 98.47f;
    float command_offset = .4f;
    float command_gain = 8.f;
    float phase_period = .62f;
    float zero_speed_scale = .20f;
    float zero_speed_clip = 3.f;
    float wheel_kp = 3.f;
    float bound_factor = 1.17f;
    float zero_decay = .75f;
    float deadband = .004f;
    int watchdog_steps = 250;
    float common_slew_mps2 = 1.f;
    float gyro_filter_hz = 0.f;
    std::array<std::pair<float, float>, 5> teacher_channel{
        {{.04f, .38f}, {.06f, .42f}, {.08f, .46f}, {.10f, .50f}, {.12f, .48f}}};
};

Config load_config(const std::filesystem::path& yaml);

// The Controller reproduces the delivered chain exactly: obs build ->
// ONNX -> leg wrap + LayeredWheelController wheel overwrite -> targets.
// The bounded candidates (joystick / zero-B) drive it through the shared
// publisher; step() disarms on any invalid input, out-of-envelope
// command or stale sensor age, like the R4000 adapter.
//
// STIFF CANDIDATE (AS2W_T15_STIFF_CANDIDATE, default OFF): raises the
// LEG PD sent with the policy targets from the training-contract 55/2 to
// 85/3.2. Field root cause (20261116-172821/173005 sessions): the
// policy targets are pinned at the training defaults (0.8/-1.6) and the
// real robot's rear-biased load sinks to the static equilibrium
// load/kp55 = 0.24-0.33 rad (rear calf -1.93 -> heel drag, up_z 0.923);
// measured torques 13.3 Nm peak 17.7 -- nowhere near the limit, i.e. the
// motors hold exactly what kp55 asks. MuJoCo field-equivalent pressure
// (mass x1.3 + COM -0.03 m reproduces the sag signature exactly) shows
// 85/3.2 cuts the sag to 0.03-0.06 rad with zero non-wheel contact and
// no side effects at nominal mass. This is a NEW actuation revision
// (training ran at 55/2): separate build, launcher-gated, full offline
// chain re-run; never mixed into the audited zero-B/joystick binaries.
class Controller {
public:
    explicit Controller(Config config);
    void arm();
    void stop();
    bool armed() const { return armed_; }
    Targets step(const SensorState& sensors, const Vector3& command, float age_seconds);
    // Diagnostics (generic --debug path and offline parity).
    const Features& last_observation() const { return last_obs_; }
    const Motors& last_raw_action() const { return last_raw_; }
    // T15-specific policy-diag internals.
    const Action14& last_effective_action() const { return last_effective_; }
    float last_u_common() const { return u_common_; }
    float last_u_yaw() const { return integral_; }
    float last_vx_served() const { return vx_served_; }
    bool last_watchdog_expired() const { return since_command_ >= config_.watchdog_steps; }
    bool last_zero_command() const { return was_zero_; }
    unsigned tick() const { return tick_; }

private:
    float teacher_channel_for(float magnitude) const;

    Config config_;
    isaaclab::OrtRunner runner_;
    // observation state
    Action14 previous_{};              // previous EFFECTIVE action (semantic
                                       // expansion feeds obs[42:58])
    std::array<float, 4> wheel_reference_{};
    bool was_zero_ = false;
    unsigned tick_ = 0;
    // LayeredWheelController state
    float integral_ = 0.f;            // u_yaw channel
    float gyro_filt_ = 0.f;
    float vx_target_ = 0.f;
    float wz_cmd_ = 0.f;
    float vx_served_ = 0.f;
    int since_command_ = 0;
    float u_common_ = 0.f;
    // diagnostics
    Features last_obs_{};
    Motors last_raw_{};               // [0:12] raw legs, [12] raw u_common,
                                       // [13] raw u_yaw, [14:16] zero
    Action14 last_effective_{};
    bool armed_ = false;
};
}  // namespace as2w_t15_deploy
