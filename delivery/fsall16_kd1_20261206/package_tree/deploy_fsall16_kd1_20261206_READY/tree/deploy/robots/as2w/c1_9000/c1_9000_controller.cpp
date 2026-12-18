#include "c1_9000_controller.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_c1_9000_deploy {
namespace {

// Delivery identity (manifest.yaml policy_id AS2W-V6.6-C1-9000 + delivery date
// 2026-11-26). Any other value is a different revision and must re-run the
// full offline chain.
constexpr const char* kModelVersion = "AS2W-V6.6-C1-9000-20261126";

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N)
        throw std::runtime_error("C1-9000 YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
float clampf(float x, float lo, float hi) { return std::clamp(x, lo, hi); }

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_c1_9000_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("C1-9000 expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    // The TypeInfo objects must outlive the TensorTypeAndShapeInfo views they
    // hand out (an inline temporary leaves a dangling view and GetShape()
    // throws on a dynamic 'batch' axis).
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    const auto in_shape = in.GetShape();
    const auto out_shape = out.GetShape();
    // The delivered graph exports a symbolic batch axis ('batch', reported as
    // -1); accept it as long as the feature axis, the rank and the dtype are
    // exactly the contract.
    const bool shapes_ok =
        in_shape.size() == 2 && out_shape.size() == 2 &&
        (in_shape[0] == 1 || in_shape[0] == -1) &&
        (out_shape[0] == 1 || out_shape[0] == -1) &&
        in_shape[1] == static_cast<int64_t>(ObsDim) &&
        out_shape[1] == static_cast<int64_t>(ActionDim);
    if (std::string(input.get()) != "observation" ||
        std::string(output.get()) != "action" || !shapes_ok ||
        in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("C1-9000 ONNX tensor contract mismatch");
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
    if (root["posture_guard_delay_s"]) c.posture_guard_delay_s = root["posture_guard_delay_s"].as<float>();
    if (root["reared_gravity_x"]) c.reared_gravity_x = root["reared_gravity_x"].as<float>();
    if (root["max_roll_gravity_y"]) c.max_roll_gravity_y = root["max_roll_gravity_y"].as<float>();

    if (c.model_version != kModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-6f ||
        std::abs(root["leg_scale"].as<float>() - LegScale) > 1e-6f ||
        std::abs(root["wheel_scale"].as<float>() - WheelScale) > 1e-6f ||
        std::abs(root["wheel_target_clip"].as<float>() - WheelTargetClip) > 1e-6f ||
        std::abs(root["action_clip"].as<float>() - ActionClip) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping))
        throw std::runtime_error("C1-9000 deploy contract mismatch");
    // The front-wheel action mask must be exactly policy indices 12/13
    // (FR/FL foot). A missing key or any other pair is a different revision --
    // refuse to run rather than silently unmask them.
    const auto mask = read_array<int, 2>(root["masked_action_indices"]);
    if (mask[0] != static_cast<int>(MaskedActionIndices[0]) ||
        mask[1] != static_cast<int>(MaskedActionIndices[1]))
        throw std::runtime_error("C1-9000 masked_action_indices contract mismatch");
    // This policy has no command channel: the delivered contract is a fixed
    // zero command and every motion capability is out of scope. A nonzero
    // envelope would silently invite a joystick path with no training evidence.
    if (!std::isfinite(c.vx_limit) || c.vx_limit != 0.f ||
        !std::isfinite(c.vy_limit) || c.vy_limit != 0.f ||
        !std::isfinite(c.wz_limit) || c.wz_limit != 0.f)
        throw std::runtime_error("C1-9000 deploy contract mismatch: command envelope must be zero");
    if (!std::isfinite(c.posture_guard_delay_s) || c.posture_guard_delay_s < .5f ||
        c.posture_guard_delay_s > 5.f ||
        !std::isfinite(c.reared_gravity_x) || c.reared_gravity_x > -.2f ||
        !std::isfinite(c.max_roll_gravity_y) || c.max_roll_gravity_y < .2f ||
        c.max_roll_gravity_y > .9f)
        throw std::runtime_error("C1-9000 posture guard contract mismatch");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("C1-9000 q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    previous_.fill(0.f);        // delivered first frame: zero action history
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_x_ = 0.f;
    last_gravity_y_ = 0.f;
    settled_for_s_ = 0.f;
    risen_seconds_ = 0.f;
    settled_ = false;
    entered_ = false;
    frames_ = 0;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

Targets Controller::step(const SensorState& s, const Vector3& command,
                         float age_seconds) {
    if (!armed_) return {};
    // Empty-command contract: anything nonzero is a wiring error.
    const bool nonzero_command = command[0] != 0.f || command[1] != 0.f ||
                                 command[2] != 0.f;
    if (nonzero_command || !finite(command) || !std::isfinite(age_seconds) ||
        age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) {
        stop();
        return {};
    }
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    // Projected gravity in the BODY frame, exactly the delivered expression
    // (runtime/reference.py:gravity_body).
    const float grav_x = 2.f * (w * y - x * z);
    const float grav_y = -2.f * (w * x + y * z);
    const float grav_z = 2.f * (x * x + y * y) - 1.f;
    last_gravity_x_ = grav_x;
    last_gravity_y_ = grav_y;
    // Reared-posture guard (deployment layer): the policy has no fall detector
    // and the training termination (base contact) is unmeasurable. The rise
    // transient is exempt for `posture_guard_delay_s`.
    const float elapsed = static_cast<float>(frames_) * StepDt;
    if (elapsed >= config_.posture_guard_delay_s) {
        if (grav_x > config_.reared_gravity_x ||
            std::abs(grav_y) > config_.max_roll_gravity_y) {
            stop();
            return {};
        }
    }
    ++frames_;
    risen_seconds_ = elapsed;

    // Settled detector (deployment layer, informational only).
    const bool in_band = grav_x <= SettledGravityX &&
        std::abs(grav_y) <= SettledRollGravityY;
    settled_for_s_ = in_band ? settled_for_s_ + StepDt : 0.f;
    if (settled_for_s_ >= SettledWindowS) settled_ = true;

    // ---- obs53 -----------------------------------------------------------
    Features obs{};
    obs[0] = s.gyro[0] * GyroScale;
    obs[1] = s.gyro[1] * GyroScale;
    obs[2] = s.gyro[2] * GyroScale;
    obs[3] = grav_x;
    obs[4] = grav_y;
    obs[5] = grav_z;
    // obs[6..8] stay zero: the command is contract-fixed to zero.
    for (std::size_t p = 0; p < LegJointCount; ++p)
        obs[9 + p] = s.position[Pol2Cfg[p]] - QReference[p];
    for (std::size_t p = 0; p < MotorCount; ++p)
        obs[21 + p] = s.velocity[Pol2Cfg[p]] * DqScale;
    for (std::size_t p = 0; p < MotorCount; ++p)
        obs[37 + p] = previous_[p];
    for (std::size_t i = 0; i < ObsDim; ++i)
        obs[i] = clampf(obs[i], -ObsClip, ObsClip);
    last_obs_ = obs;
    (void)grav_z;

    // ---- policy ----------------------------------------------------------
    auto output = runner_.forward({{"observation",
        std::vector<float>(obs.begin(), obs.end())}}).at("action");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }

    // ---- action wrapper (delivered: clip -> FRONT-WHEEL MASK -> no filter,
    // no ramp, no wheel lock) ----------------------------------------------
    Targets result;
    result.active = true;
    for (std::size_t p = 0; p < MotorCount; ++p) {
        const float raw = output[p];
        last_raw_[p] = raw;
        float wrapped = clampf(raw, -ActionClip, ActionClip);
        // masked_action_indices [12,13]: the FRONT wheels (policy order
        // FR/FL foot) are zeroed AFTER the clip and BEFORE the history and the
        // targets, so obs history and published front targets stay 0.
        if (p == MaskedActionIndices[0] || p == MaskedActionIndices[1])
            wrapped = 0.f;
        previous_[p] = wrapped;                     // next frame's history
        const std::size_t cfg = Pol2Cfg[p];
        if (p < LegJointCount) {
            result.action[cfg] = wrapped;
            result.motors[cfg] = {wrapped * LegScale + SupportBias[p],
                                  0.f, LegKp, LegKd};
        } else {
            const float wheel_target =
                clampf(wrapped * WheelScale, -WheelTargetClip, WheelTargetClip);
            result.action[cfg] = wheel_target;
            result.motors[cfg] = {0.f, wheel_target, 0.f, WheelKd};
        }
    }
    entered_ = true;
    return result;
}
}  // namespace as2w_c1_9000_deploy
