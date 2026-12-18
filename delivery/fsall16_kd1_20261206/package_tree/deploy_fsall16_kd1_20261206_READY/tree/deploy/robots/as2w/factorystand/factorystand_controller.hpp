#pragma once

// AS2-W factorystand: fixed stand-up controller (NO ONNX, NO policy).
//
// A replays the measured factory ai_stand_up rise tape at the factory 200/4
// leg PD, B blends the leg PD down to the contract's `stand_target_kp/kd`
// (the configurable final gains), Y squats. The FSM lives in the shared
// publisher (deploy/robots/as2w/common/as2w_publish.cpp, build with
// AS2W_POLICY_FACTORYSTAND + AS2W_FACTORY_STAND); this controller only carries
// the config contract, so the binary needs neither a policy nor ONNX.
//
// Contract (models/factorystand/deploy.yaml):
//   * joint order = the by-type order used by every other policy in this tree
//   * stand_target_kp/kd = the final FixedStand leg gains (default 55/2)
//   * the rise itself is fixed at the measured factory 200/4 and the factory
//     stand pose (hip +-0.15, thigh 0.60, calf -1.20 model coords); those are
//     compile-time in the publisher precisely so the rise cannot be retuned
//     by a launcher.

#include <array>
#include <cstddef>
#include <filesystem>
#include <string>
#include <vector>

namespace as2w_factorystand_deploy {
inline constexpr std::size_t MotorCount = 16;
// NOT named LegCount: the shared publisher defines its own anonymous-namespace
// LegCount and does `using namespace active_policy`, so an identical name here
// is an ambiguity error in the publish build (same reason as hipdiag).
inline constexpr std::size_t LegJointCount = 12;
using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;

struct SensorState {
    Vector3 gyro{};
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};
    Motors velocity{};
};
struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};
    bool active = false;
};

struct Config {
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = .02f;
    // Unused by the stand FSM (there is no command channel); kept so the
    // shared publisher's envelope plumbing compiles and the yaml stays
    // comparable with the other contracts.
    float vx_limit = .20f;
    float wz_limit = .20f;
    // Configurable final FixedStand leg PD (the "-B then blend" endpoint).
    float stand_target_kp = 55.f;
    float stand_target_kd = 2.f;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);
    void arm() { armed_ = true; }
    void stop() { armed_ = false; }
    bool armed() const { return armed_; }
    // No policy exists in this build: the stand FSM never asks for targets.
    Targets step(const SensorState&, const Vector3&, float) { return Targets{}; }
    // Shared-publisher debug-loop interface (log_debug_policy).
    const std::vector<float>& last_observation() const { return empty_; }
    const std::vector<float>& last_state_input() const { return empty_; }
    const Motors& last_raw_action() const { return raw_; }

private:
    Config config_;
    bool armed_ = false;
    Motors raw_{};
    const std::vector<float> empty_{};
};
}  // namespace as2w_factorystand_deploy
