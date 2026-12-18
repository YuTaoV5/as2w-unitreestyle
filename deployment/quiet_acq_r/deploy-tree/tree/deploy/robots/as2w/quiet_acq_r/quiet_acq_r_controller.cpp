#include "quiet_acq_r_controller.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_quiet_acq_r_deploy {
namespace {

// Delivery identity comes from this policy's header.
constexpr const char* kModelVersion = ModelVersion;

// configuration order -> policy order (inverse of Pol2Cfg).
constexpr std::array<std::size_t, MotorCount> Cfg2Pol = [] {
    std::array<std::size_t, MotorCount> out{};
    for (std::size_t p = 0; p < MotorCount; ++p) out[Pol2Cfg[p]] = p;
    return out;
}();

template <class Range>
bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(),
                       [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N>
std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N)
        throw std::runtime_error("FLATSTEP YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

// Projected gravity, body frame, upright = (0,0,-1). Identical to
// obs_builder.projected_gravity_from_quat_wxyz and to the shared
// unitree58v4/b14000 form; the delivery's CHECKLIST names this formula
// explicitly and warns against a cos(tilt) approximation.
Vector3 projected_gravity(const std::array<float, 4>& q_in) {
    float w = q_in[0], x = q_in[1], y = q_in[2], z = q_in[3];
    const float n2 = w * w + x * x + y * y + z * z;
    if (!(n2 > 0.f) || !std::isfinite(n2))
        return {0.f, 0.f, -1.f};
    const float inv = 1.f / std::sqrt(n2);
    w *= inv; x *= inv; y *= inv; z *= inv;
    return {-2.f * (x * z - w * y),
            -2.f * (y * z + w * x),
             2.f * (x * x + y * y) - 1.f};
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_flatstep_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("FLATSTEP expects one ONNX input and one output");
    const auto in_name = session.GetInputNameAllocated(0, allocator);
    const auto out_name = session.GetOutputNameAllocated(0, allocator);
    // Keep the TypeInfo objects alive: GetTensorTypeAndShapeInfo() on a
    // temporary TypeInfo returns a view into freed memory (it shows up as
    // "cannot create std::vector larger than max_size()" inside GetShape()).
    const auto in_type = session.GetInputTypeInfo(0);
    const auto out_type = session.GetOutputTypeInfo(0);
    const auto in_info = in_type.GetTensorTypeAndShapeInfo();
    const auto out_info = out_type.GetTensorTypeAndShapeInfo();
    const auto in_shape = in_info.GetShape();
    const auto out_shape = out_info.GetShape();
    if (std::string(in_name.get()) != "obs" ||
        std::string(out_name.get()) != "action")
        throw std::runtime_error("FLATSTEP ONNX I/O names must be obs -> action");
    if (in_shape.size() != 2 || out_shape.size() != 2 ||
        (in_shape[1] > 0 && in_shape[1] != static_cast<int64_t>(ObsDim)) ||
        (out_shape[1] > 0 && out_shape[1] != static_cast<int64_t>(ActionDim)) ||
        in_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        out_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("FLATSTEP ONNX shape must be [batch,57] -> [batch,16] f32");
    // OrtRunner's constructor argument is the MODEL PATH (it builds the
    // session itself); returning the output name here made ORT try to open a
    // file called "action".
    return path.string();
}

}  // namespace

Config load_config(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    Config c;
    c.onnx = std::filesystem::absolute(path.parent_path() /
                                       root["policy_file"].as<std::string>());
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
        std::abs(root["leg_scale"].as<float>() - LegScaleMax) > 1e-6f ||
        std::abs(root["wheel_scale"].as<float>() - WheelScale) > 1e-6f ||
        std::abs(root["action_clip"].as<float>() - ActionClip) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping))
        throw std::runtime_error("FLATSTEP deploy contract mismatch");

    // Envelope: inside the delivery's trained range AND inside the compiled
    // deployment caps. A yaml edit can only narrow, never widen.
    if (!std::isfinite(c.vx_limit) || c.vx_limit < 0.f ||
        c.vx_limit > HardVxCap ||
        !std::isfinite(c.vy_limit) || c.vy_limit < 0.f ||
        c.vy_limit > HardVyCap ||
        !std::isfinite(c.wz_limit) || c.wz_limit < 0.f ||
        c.wz_limit > HardWzCap)
        throw std::runtime_error("FLATSTEP envelope outside the compiled caps");

    // deployment command shaper rates (3 axes each; the yaml carries the
    // deployment-layer values so the deployer can see/narrow them, never
    // widen them silently).
    c.command_accel = read_array<float, 3>(root["command_accel"]);
    c.command_decel = read_array<float, 3>(root["command_decel"]);
    for (const auto* a : {&c.command_accel, &c.command_decel})
        for (const float v : *a)
            if (!std::isfinite(v) || v <= 0.f)
                throw std::runtime_error("FLATSTEP command shaper rate");

    for (std::size_t i = 0; i < MotorCount; ++i) {
        const std::size_t p = Cfg2Pol[i];
        const float want_kp = p < LegJointCount ? LegKp : 0.f;
        if (c.joint_names[i] != JointOrder[p] ||
            std::abs(c.defaults[i] - Defaults[p]) > 1e-5f ||
            std::abs(c.stiffness[i] - want_kp) > 1e-5f ||
            std::abs(c.damping[i] - (p < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("FLATSTEP q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    last_raw_.fill(0.f);      // last_action starts at zero (README §4.2)
    shaped_command_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_z_ = -1.f;
    entered_ = false;
    armed_ = true;
}
void Controller::stop() {
    last_raw_.fill(0.f);
    armed_ = false;
}

Targets Controller::step(const SensorState& s, const Vector3& command,
                         float age_seconds) {
    Targets result;
    if (!armed_) return result;

    // ---- contract guards (any violation disarms; the publisher then goes to
    // EmergencyDamping) -----------------------------------------------------
    if (!std::isfinite(age_seconds) || age_seconds > .05f) { stop(); return {}; }
    if (!finite(s.position) || !finite(s.velocity) || !finite(s.gyro)) { stop(); return {}; }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(command[i])) { stop(); return {}; }
    }
    // Envelope: CLAMP, do not disarm (operator decision 2026-11-26). A
    // mid-walk disarm turns into EmergencyDamping, i.e. the robot drops; a
    // capped command simply keeps it inside the trained domain. Non-finite
    // sensors, stale LowState and the fall detector below still disarm.
    Vector3 cmd = command;
    if (!replay_ignore_envelope_) {
        cmd[0] = std::clamp(cmd[0], -config_.vx_limit, config_.vx_limit);
        cmd[1] = std::clamp(cmd[1], -config_.vy_limit, config_.vy_limit);
        cmd[2] = std::clamp(cmd[2], -config_.wz_limit, config_.wz_limit);
        if (cmd != command) ++envelope_clamped_;
    }
    // Deployment command shaper: per-axis rate limit toward the (already
    // envelope-clamped) request. Rates: accel while opening, decel otherwise.
    if (!replay_ignore_ramp_) {
        for (std::size_t i = 0; i < 3; ++i) {
            const float delta = cmd[i] - shaped_command_[i];
            const bool speeding_up = shaped_command_[i] * cmd[i] >= 0.f &&
                std::abs(cmd[i]) > std::abs(shaped_command_[i]);
            const float rate = speeding_up ? config_.command_accel[i]
                                           : config_.command_decel[i];
            const float step = std::clamp(delta, -rate * config_.dt,
                                          rate * config_.dt);
            shaped_command_[i] += step;
            cmd[i] = shaped_command_[i];
        }
    } else {
        shaped_command_ = cmd;
    }

    const auto gravity = projected_gravity(s.body_to_world_wxyz);
    last_gravity_z_ = gravity[2];
    if (gravity[2] > FallGravityZ) { stop(); return {}; }  // body past ~59 deg

    // ---- observation (57) --------------------------------------------------
    Features obs{};
    for (std::size_t i = 0; i < 3; ++i) obs[i] = GyroScale * s.gyro[i];
    for (std::size_t i = 0; i < 3; ++i) obs[3 + i] = gravity[i];
    for (std::size_t i = 0; i < 3; ++i) obs[6 + i] = cmd[i];
    // SensorState arrives in CONFIGURATION (by-type) order -- the shared
    // publisher fills position/velocity per map index (as2w_publish.cpp
    // `sensors.position[i] = mapping[i].sign * ...`), exactly like glide and
    // b14000 read it. The delivered observation is in POLICY (by-leg) order,
    // so every axis goes through Pol2Cfg. Reading s.position[i] directly
    // scrambles the vector (FL_thigh would receive FR_hip, FL_calf would
    // receive RL_hip, ...) and the policy diverges on frame 0.
    for (std::size_t i = 0; i < LegJointCount; ++i)
        obs[9 + i] = s.position[Pol2Cfg[i]] - Defaults[i];
    for (std::size_t i = 0; i < 4; ++i) obs[21 + i] = 0.f;  // wheel q: always 0
    for (std::size_t i = 0; i < MotorCount; ++i)
        obs[25 + i] = DqScale * s.velocity[Pol2Cfg[i]];
    for (std::size_t i = 0; i < MotorCount; ++i) obs[41 + i] = last_raw_[i];
    last_obs_ = obs;

    // ---- inference ---------------------------------------------------------
    auto output = runner_
                      .forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
                      .at("action");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }

    // ---- action decode: NO clip, NO tanh, NO filter ------------------------
    for (std::size_t i = 0; i < ActionDim; ++i) {
        const float a = std::clamp(output[i], -ActionClip, ActionClip);
        last_raw_[i] = a;
        result.action[i] = a;
    }
    result.active = true;
    // Motors are written in CONFIGURATION (by-type) order because the shared
    // map/publisher index them that way; policy axis i lands on Pol2Cfg[i].
    for (std::size_t i = 0; i < LegJointCount; ++i) {
        const std::size_t cfg = Pol2Cfg[i];
        result.motors[cfg] = {Defaults[i] + result.action[i] * LegScalePolicy[i],
                              0.f, LegKp, LegKd};
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t cfg = Pol2Cfg[LegJointCount + i];
        result.motors[cfg] = {0.f,
                              result.action[LegJointCount + i] * WheelScale,
                              0.f, WheelKd};
    }
    entered_ = true;
    return result;
}
}  // namespace as2w_quiet_acq_r_deploy
