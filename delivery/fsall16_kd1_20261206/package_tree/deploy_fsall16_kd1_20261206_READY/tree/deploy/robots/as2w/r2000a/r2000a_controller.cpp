#include "r2000a_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_r2000a_deploy {
namespace {

// The delivered package identity (manifest.yaml: package /
// as2w-residual-rolling-run2000a-delivery-20261120). Any other value means a
// different revision and must re-run the full offline chain.
constexpr const char* kModelVersion = "as2w-residual-rolling-run2000a-delivery-20261120";

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N) throw std::runtime_error("R2000A YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
float clampf(float x, float lo, float hi) { return std::clamp(x, lo, hi); }
double clampd(double x, double lo, double hi) { return std::clamp(x, lo, hi); }

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_r2000a_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("R2000A expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    if (std::string(input.get()) != "obs" || std::string(output.get()) != "actions"
        || in.GetShape() != std::vector<int64_t>{1, ObsDim}
        || out.GetShape() != std::vector<int64_t>{1, ActionDim}
        || in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
        || out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("R2000A ONNX tensor contract mismatch");
    return path.string();
}
}  // namespace

Config load_config(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    Config c;
    c.onnx = std::filesystem::absolute(path.parent_path() / root["policy_file"].as<std::string>());
    c.model_version = root["model_version"].as<std::string>();
    c.joint_names = read_array<std::string, MotorCount>(root["joint_names"]);
    c.defaults = read_array<float, MotorCount>(root["default_joint_pos"]);
    c.stiffness = read_array<float, MotorCount>(root["stiffness"]);
    c.damping = read_array<float, MotorCount>(root["damping"]);
    if (root["vx_limit"]) c.vx_limit = root["vx_limit"].as<float>();
    if (root["vy_limit"]) c.vy_limit = root["vy_limit"].as<float>();
    if (root["wz_limit"]) c.wz_limit = root["wz_limit"].as<float>();
    if (c.model_version != kModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping) ||
        !std::isfinite(c.vx_limit) || c.vx_limit < .01f || c.vx_limit > .30f ||
        !std::isfinite(c.vy_limit) || c.vy_limit < .01f || c.vy_limit > .20f)
        throw std::runtime_error("R2000A deploy contract mismatch");
    // Yaw is contract-locked OFF on hardware (handoff: treat yaw-on-the-spot as
    // UNSAFE until retrained; MuJoCo YAWL/YAWR/MIX roll divergence). A nonzero
    // yaml wz_limit would silently re-open the failing domain.
    if (!std::isfinite(c.wz_limit) || c.wz_limit != 0.f)
        throw std::runtime_error("R2000A deploy contract mismatch: wz_limit must be 0 (yaw locked)");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - LegKd) > 1e-5f)
            throw std::runtime_error("R2000A q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    leg_target_.fill(0.);
    wheel_target_.fill(0.);
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_z_ = -1.f;
    entered_ = false;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

Targets Controller::step(const SensorState& s, const Vector3& command, float age_seconds) {
    if (!armed_) return {};
    // Contract command envelope: fwd/rev and lateral within the deploy.yaml
    // ceiling; yaw EXACTLY zero (see header). The publisher map never emits
    // wz; a nonzero value here is a wiring bug and disarms.
#if defined(AS2W_R2000A_REPLAY_TESTING)
    // Replay-only bypass: the delivered sensor tape drives TRAINING-domain
    // commands (FWD vx=0.60, YAWL wz=0.60, MIX both) that intentionally
    // exceed the deployment envelope. The envelope is a deployment-layer
    // guard ABSENT from the delivered contract Runtime, and tape parity
    // must reproduce the delivered chain frame-for-frame. The publish
    // binary keeps the guard and the startup audit asserts it.
    const bool invalid_command = false;
#else
    const bool invalid_command = std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        std::abs(command[1]) > config_.vy_limit * 1.00002f ||
        command[2] != 0.f;
#endif
    if (!finite(command) || invalid_command ||
        !std::isfinite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) { stop(); return {}; }
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    // Projected gravity in BODY frame from the quaternion (z ~= -1 upright,
    // the mlp57 convention — NOT R1199's sign flip).
    const float grav_b[3] = {-2.f * (x*z - w*y), -2.f * (y*z + w*x),
                             2.f * (x*x + y*y) - 1.f};
    last_gravity_z_ = grav_b[2];
    // Kill switch (handoff #5): the same condition training terminated on.
#if defined(AS2W_R2000A_REPLAY_TESTING)
    // Replay-only bypass: YAWL/YAWR/MIX fall mid-tape (5.2-7.3 s) and the
    // delivered contract Runtime keeps producing targets for the post-fall
    // frames; parity must cover all 960 recorded frames. The publish binary
    // keeps the kill switch and the startup audit asserts it.
#else
    if (grav_b[2] > FallGravityZ) { stop(); return {}; }
#endif

    // Entry semantics (C5): the FIRST frame after arm() latches the measured
    // pose as the low-pass state, so the first leg position command equals
    // the current pose and wheel targets start at zero.
    if (!entered_) {
        for (std::size_t i = 0; i < LegJointCount; ++i)
            leg_target_[i] = static_cast<double>(s.position[i]) - Defaults[i];
        wheel_target_.fill(0.);
        entered_ = true;
    }

    // ---- obs58 (float32 layout, contract.py build order) ----------------
    Features obs{};
    obs[0] = command[0];
    obs[1] = command[1];
    obs[2] = command[2];
    obs[3] = s.gyro[0];
    obs[4] = s.gyro[1];
    obs[5] = s.gyro[2];
    obs[6] = grav_b[0];
    obs[7] = grav_b[1];
    obs[8] = grav_b[2];
    for (std::size_t i = 0; i < LegJointCount; ++i)   // legs: q - default
        obs[9 + i] = s.position[i] - Defaults[i];
    // obs[21..24]: wheel slots are ALWAYS zeroed in the observation.
    for (std::size_t i = 0; i < MotorCount; ++i)  // all 16 velocities * 0.05
        obs[25 + i] = s.velocity[i] * DqScale;
    for (std::size_t i = 0; i < LegJointCount; ++i)    // previous filtered leg target
        obs[41 + i] = static_cast<float>(leg_target_[i] / LegScale);
    for (std::size_t i = 0; i < 4; ++i)           // previous filtered wheel target
        obs[53 + i] = static_cast<float>(wheel_target_[i] / WheelMax);
    obs[57] = HeightObs;
    last_obs_ = obs;

    // ---- policy ------------------------------------------------------------
    auto output = runner_.forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
                      .at("actions");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }

    // ---- action wrapper (10 Hz leg / 5 Hz wheel one-poles) ----------------
    const double vx = command[0];
    const double wheel_raw = clampd(vx / WheelRadius, -WheelMax, WheelMax);
    for (std::size_t i = 0; i < LegJointCount; ++i) {
        const double a = clampd(output[i], -1., 1.);
        last_raw_[i] = output[i];
        leg_target_[i] += (a * LegScale - leg_target_[i]) * AlphaLeg;
    }
    for (std::size_t i = 0; i < 4; ++i) {
        wheel_target_[i] += (wheel_raw - wheel_target_[i]) * AlphaWheel;
        if (std::abs(vx) < 1e-6 && std::abs(wheel_target_[i]) < WheelDeadband)
            wheel_target_[i] = 0.;
        last_raw_[12 + i] = static_cast<float>(wheel_raw);
    }

    // ---- final 16-axis targets --------------------------------------------
    Targets result;
    result.active = true;
    for (std::size_t i = 0; i < LegJointCount; ++i) {
        result.action[i] = clampf(output[i], -1.f, 1.f);
        result.motors[i] = {Defaults[i] + static_cast<float>(leg_target_[i]),
                            0.f, LegKp, LegKd};
    }
    for (std::size_t i = 0; i < 4; ++i) {
        result.action[12 + i] = static_cast<float>(wheel_target_[i]);
        result.motors[12 + i] = {0.f, static_cast<float>(wheel_target_[i]),
                                 0.f, WheelKd};
    }
    return result;
}
}  // namespace as2w_r2000a_deploy
