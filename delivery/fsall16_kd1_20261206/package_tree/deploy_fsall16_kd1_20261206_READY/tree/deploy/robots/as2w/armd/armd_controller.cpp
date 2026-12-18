#include "armd_controller.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_armd_deploy {
namespace {
constexpr float Pi = 3.14159265358979323846f;
// Leg axes are the first 12 of the 16 policy joints (publisher keeps its
// own global LegCount; do not export a namespace-level duplicate).
constexpr std::size_t LegAxes = 12;

// gyro-1 differential axis vector, policy wheel order FL, FR, RL, RR.
constexpr std::array<float, 4> GyroS{-1.f, 1.f, -1.f, 1.f};

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N) throw std::runtime_error("armD YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
float clamp(float x, float lo, float hi) { return std::clamp(x, lo, hi); }

// Wheel observation wrap to [-2pi, 2pi) with 4pi period (deploy.yaml obs note).
float wrap_wheel(float angle) {
    float shifted = std::fmod(angle + 2.f * Pi, 4.f * Pi);
    if (shifted < 0.f) shifted += 4.f * Pi;
    return shifted - 2.f * Pi;
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_armd_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("armD expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    const auto in_shape = in.GetShape();
    const auto out_shape = out.GetShape();
    if (std::string(input.get()) != "obs" || std::string(output.get()) != "action"
        || in_shape.size() != 2 || in_shape[1] != 65
        || out_shape.size() != 2 || out_shape[1] != 16
        || in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
        || out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("armD ONNX tensor contract mismatch");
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
    if (root["wz_limit"]) c.wz_limit = root["wz_limit"].as<float>();
    if (root["action_clip"]) c.action_clip = root["action_clip"].as<float>();
    if (root["leg_action_scale"]) c.leg_scale = root["leg_action_scale"].as<float>();
    if (root["wheel_action_scale"]) c.wheel_scale = root["wheel_action_scale"].as<float>();
    if (root["wheel_dispatch_kd"]) c.dispatch_kd = root["wheel_dispatch_kd"].as<float>();
    if (root["wheel_torque_limit"]) c.wheel_torque_limit = root["wheel_torque_limit"].as<float>();
    if (root["gyro_yaw_kp"]) c.gyro_yaw_kp = root["gyro_yaw_kp"].as<float>();
    if (root["gyro_ff_cap"]) c.gyro_ff_cap = root["gyro_ff_cap"].as<float>();
    if (root["clock_period"]) c.clock_period = root["clock_period"].as<float>();
    if (c.model_version != "armd-rolling-research" ||
        root["observation_size"].as<int>() != 65 || root["action_size"].as<int>() != 16 ||
        root["step_dt"].as<float>() != .02f || !finite(c.defaults) ||
        !finite(c.stiffness) || !finite(c.damping) ||
        !std::isfinite(c.vx_limit) || c.vx_limit < .01f || c.vx_limit > .30f ||
        !std::isfinite(c.wz_limit) || c.wz_limit < .01f || c.wz_limit > .30f ||
        c.action_clip != 6.f || c.leg_scale != .35f || c.wheel_scale != 16.f ||
        c.dispatch_kd != 6.f || c.wheel_torque_limit != 13.5f ||
        c.gyro_yaw_kp != 60.f || c.gyro_ff_cap != 4.f || c.clock_period != .62f)
        throw std::runtime_error("armD deploy contract mismatch");
    // Policy joint order (FL/FR/RL/RR x hip/thigh/calf/foot) and the package
    // default stance [hip 0, thigh 0.8, calf -1.6, wheel 0] are hard-checked.
    static const std::array<std::string, MotorCount> expected{
        "FL_hip", "FR_hip", "RL_hip", "RR_hip", "FL_thigh", "FR_thigh",
        "RL_thigh", "RR_thigh", "FL_calf", "FR_calf", "RL_calf", "RR_calf",
        "FL_foot", "FR_foot", "RL_foot", "RR_foot"};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const float def = i < 4 ? 0.f : i < 8 ? .8f : i < 12 ? -1.6f : 0.f;
        if (c.joint_names[i] != expected[i] ||
            std::abs(c.defaults[i] - def) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegAxes ? 55.f : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - 2.f) > 1e-5f)
            throw std::runtime_error("armD joint/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    previous_raw_.fill(0.f);
    zero_reference_.fill(0.f);
    zero_latch_ = false;
    was_zero_ = false;
    last_obs_.fill(0.f);
    last_raw_.fill(0.f);
    last_dispatch_.fill(0.f);
    last_ff_mag_ = 0.f;
    tick_ = 0;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

Targets Controller::step(const SensorState& s, const Vector3& command, float age_seconds) {
    if (!armed_) return {};
    // Command gate. Default build: exact zero only (zero-B). The forward
    // candidate accepts one scripted nonneg vx within the envelope; vy/wz
    // stay locked (pure turns are banned by the dual-simulator result).
    // AS2W_ARMD_REPLAY_UNGATED exists ONLY on the offline parity replay
    // target so the recorded matrix fixtures (incl. banned commands) can be
    // replayed frame-accurately; no publish target ever defines it.
#if defined(AS2W_ARMD_REPLAY_UNGATED)
    const bool invalid_command = false;
#elif defined(AS2W_ARMD_JOYSTICK_CANDIDATE)
    // Bounded joystick envelope: |vx| <= vx_limit (0.25, straight verified);
    // yaw only as RIGHT turn (wz in [-wz_limit, 0]; arc_right is the single
    // dual-simulator-verified steering case) and only while commanding
    // forward motion; vy never trained -> always zero. Pure turns and left
    // arcs are dual-simulator failures and stay banned at this gate too.
    const bool invalid_command = std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        std::abs(command[1]) > 1e-6f ||
        command[2] > 1e-6f ||
        command[2] < -(config_.wz_limit * 1.00002f) ||
        (std::abs(command[2]) > 1e-6f && command[0] < .199999f);
#elif defined(AS2W_ARMD_FORWARD_CANDIDATE)
    const bool invalid_command = command[0] < -1e-6f ||
        command[0] > config_.vx_limit * 1.00002f ||
        std::abs(command[1]) > 1e-6f || std::abs(command[2]) > 1e-6f;
#else
    const bool invalid_command = command != Vector3{};
#endif
    if (!finite(command) || invalid_command ||
        !std::isfinite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) { stop(); return {}; }
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = std::inner_product(q.begin(), q.end(), q.begin(), 0.f);
    if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;

    // Observation, exactly the S1-validated contract. Commands enter as-is.
    Features obs{};
    obs[0] = command[0] - .4f;
    obs[1] = command[1];
    obs[2] = command[2];
    obs[3] = s.gyro[0];   // training semantics: body-frame angular velocity
    obs[4] = s.gyro[1];
    obs[5] = s.gyro[2];
    obs[6] = -2.f * (x * z - w * y);
    obs[7] = -2.f * (y * z + w * x);
    obs[8] = 2.f * (x * x + y * y) - 1.f;
    obs[9] = .4f;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        obs[10 + i] = i < LegAxes
            ? s.position[i] - config_.defaults[i]
            : wrap_wheel(s.position[i]);
        obs[26 + i] = s.velocity[i];
        obs[42 + i] = previous_raw_[i];    // RAW, unclipped (armD contract)
    }
    // Clock: training/evaluator math is float64 with true constants
    // (clk = 2*pi*ep*0.02/0.62 in numpy doubles). Keep the SAME double
    // constants here; routing pi or the period through float introduces a
    // ~1e-8 relative phase drift that already shows at 1e-6 by tick ~750.
    const double phase = 2. * 3.14159265358979323846 * static_cast<double>(tick_)
        * .02 / .62;
    obs[58] = static_cast<float>(std::sin(phase));
    obs[59] = static_cast<float>(std::cos(phase));
    const bool zero = command[0] == 0.f && command[1] == 0.f && command[2] == 0.f;
    if (zero) {
        if (!was_zero_)
            for (std::size_t i = 0; i < 4; ++i)
                zero_reference_[i] = wrap_wheel(s.position[12 + i]);
        for (std::size_t i = 0; i < 4; ++i) {
            const float delta = wrap_wheel(s.position[12 + i] - zero_reference_[i]);
            obs[60 + i] = clamp(delta / .20f, -3.f, 3.f);
        }
        obs[64] = 1.f;
        zero_latch_ = true;
    } else {
        zero_latch_ = false;
    }
    was_zero_ = zero;
    ++tick_;
    last_obs_ = obs;

    auto output = runner_.forward(
        {{"obs", std::vector<float>(obs.begin(), obs.end())}}).at("action");
    if (output.size() != MotorCount || !finite(output)) { stop(); return {}; }
    for (std::size_t i = 0; i < MotorCount; ++i) last_raw_[i] = output[i];
    for (std::size_t i = 0; i < MotorCount; ++i) previous_raw_[i] = output[i];

    Targets result;
    result.active = true;
    // Action wrapper: legs position, wheels velocity (no leg position clamps;
    // the package contract has none, torque budgets stay with the driver).
    for (std::size_t i = 0; i < LegAxes; ++i) {
        result.action[i] = clamp(output[i], -config_.action_clip, config_.action_clip);
        result.motors[i].q = config_.defaults[i] + config_.leg_scale * result.action[i];
        result.motors[i].dq = 0.f;
        result.motors[i].kp = config_.stiffness[i];
        result.motors[i].kd = config_.damping[i];
    }
    // gyro-1 feedforward + the package's own hardware dispatch formula:
    //   ff_i = S_i * clip(yaw_kp*(wz_cmd - wz_meas), +-ff_cap)
    //   tau_i = kd*(tgt_i - dq_i) + ff_i ; tau = clip(tau, +-13.5)
    //   dispatch_i = dq_i + tau_i / kd        (manifest.json gyro1.formula)
    const float wz_meas = s.gyro[2];
    last_ff_mag_ = clamp(config_.gyro_yaw_kp * (command[2] - wz_meas),
                         -config_.gyro_ff_cap, config_.gyro_ff_cap);
    for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t w = 12 + i;
        result.action[w] = clamp(output[w], -config_.action_clip, config_.action_clip);
        const float target = config_.wheel_scale * result.action[w];
        const float ff = GyroS[i] * last_ff_mag_;
        const float tau = clamp(
            config_.dispatch_kd * (target - s.velocity[w]) + ff,
            -config_.wheel_torque_limit, config_.wheel_torque_limit);
        const float dispatch = s.velocity[w] + tau / config_.dispatch_kd;
        result.motors[w].q = 0.f;
        result.motors[w].dq = dispatch;
        result.motors[w].kp = 0.f;
        result.motors[w].kd = config_.damping[w];  // validated R1199 velocity encoding
        last_dispatch_[i] = dispatch;
    }
    return result;
}
}  // namespace as2w_armd_deploy
