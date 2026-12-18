#pragma once

// Rob2Nav deploy/as2w "armD" rolling research policy (deploy-as2w-v1).
//
// Contract sources (S0/S1 validated on this server, see
// 部署测试/04_调试记录/logs/20261116_rob2nav_armD_s0_receive.md and _s1_parity.md):
//   - package manifest.json + runtime/deploy.yaml + contracts/wheel_contract_v1.json
//   - observation 65 / action 16, 20 ms policy step, no internal state
//   - legs: position PD kp=55 kd=2, q = default + 0.35 * clip(raw, +-6)
//   - wheels: velocity, target = 16 * clip(raw, +-6); gyro-1 feedforward
//     ff = S * clip(60*(wz_cmd - wz_meas), +-4), S=(-1,+1,-1,+1) (FL,FR,RL,RR);
//     hardware dispatch per the package's own gyro1 formula:
//     tau = kd6*(tgt-dq) + ff, tau = clip(tau, +-13.5),
//     dq_dispatch = dq + tau/6   ->  sent as the wheel velocity target.
//   - previous action fed back into obs[42:58] is the RAW (unclipped) output.
//   - commands enter the observation WITHOUT any filtering or slew (the
//     package evaluator uses step commands; the armD wrapper has no command
//     filter, unlike the R1199/R284 family).
//   - obs[3:6] uses body-frame angular velocity directly (IMU gyro =
//     training root_ang_vel_b semantics). NOTE: the package's own MuJoCo
//     reference implementation rotates qvel[3:6] although MuJoCo free-joint
//     rates are ALREADY body-frame; that double rotation only matches the
//     training semantics while upright. Hardware follows the TRAINING
//     semantics (this file); the deviation is documented in the S1 log.

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_armd_deploy {
inline constexpr std::size_t MotorCount = 16;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, 65>;

struct SensorState {
    Vector3 gyro{};                       // body-frame angular velocity (IMU)
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                    // policy joint order, zero/sign applied
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};                      // wrapped (clipped) action, for logging
    bool active = false;
};
struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = .02f;
    // Speed envelope (deploy.yaml; generic backstop, the armD zero-B build
    // never issues nonzero commands).
    float vx_limit = .25f;
    float wz_limit = .05f;
    // armD wrapper constants, validated by load_config against deploy.yaml:
    float action_clip = 6.f;
    float leg_scale = .35f;
    float wheel_scale = 16.f;
    float dispatch_kd = 6.f;
    float wheel_torque_limit = 13.5f;
    float gyro_yaw_kp = 60.f;
    float gyro_ff_cap = 4.f;
    float clock_period = .62f;
};

Config load_config(const std::filesystem::path& yaml);

// The default build accepts ONLY the exact zero command (zero-B gate). A
// separate compile-gated bounded candidate (AS2W_ARMD_FORWARD_CANDIDATE)
// accepts one scripted forward speed within the deploy.yaml envelope; free
// joystick motion is never enabled by this library.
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
    const Motors& last_wheel_dispatch() const { return last_dispatch_; }
    float last_gyro_ff_magnitude() const { return last_ff_mag_; }
    bool zero_latch_active() const { return zero_latch_; }
    unsigned tick() const { return tick_; }

private:
    Config config_;
    isaaclab::OrtRunner runner_;
    Motors previous_raw_{};         // obs[42:58] contract: raw, unclipped
    Features last_obs_{};
    Motors last_raw_{};
    Motors last_dispatch_{};
    std::array<float, 4> zero_reference_{};
    bool zero_latch_ = false;
    bool was_zero_ = false;
    float last_ff_mag_ = 0.f;
    unsigned tick_ = 0;
    bool armed_ = false;
};
}  // namespace as2w_armd_deploy
