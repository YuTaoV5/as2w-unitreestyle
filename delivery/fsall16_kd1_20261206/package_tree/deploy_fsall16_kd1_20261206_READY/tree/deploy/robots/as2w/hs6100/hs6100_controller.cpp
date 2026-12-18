#include "hs6100_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_hs6100_deploy {
namespace {

// The delivered package identity (manifest.yaml policy_id). Any other value
// means a different revision and must re-run the full offline chain.
constexpr const char* kModelVersion = "as2w-bank6100-hsctl-d-20261130";
constexpr double kPi = 3.14159265358979323846;

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N) throw std::runtime_error("HS6100 YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_hs6100_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("HS6100 expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    // Keep the TypeInfo objects alive in named variables: GetTensorTypeAndShapeInfo
    // returns an UNOWNED view, so chaining it on a temporary leaves a dangling handle.
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    const auto shape_ok = [](const std::vector<int64_t>& s, std::size_t dim) {
        // The exported graph carries a dynamic batch axis; the publisher always
        // feeds [1, dim].
        return s.size() == 2 && (s[0] == 1 || s[0] == -1) &&
            static_cast<std::size_t>(s[1]) == dim;
    };
    if (std::string(input.get()) != "obs" || std::string(output.get()) != "action"
        || !shape_ok(in.GetShape(), ObsDim) || !shape_ok(out.GetShape(), ActionDim)
        || in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
        || out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("HS6100 ONNX tensor contract mismatch");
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
    c.vx_limit = root["vx_limit"].as<float>();
    c.vy_limit = root["vy_limit"].as<float>();
    c.wz_limit = root["wz_limit"].as<float>();
    if (root["fall_gravity_z"]) c.fall_gravity_z = root["fall_gravity_z"].as<float>();
    if (root["wheel_radius"] &&
        std::abs(root["wheel_radius"].as<float>() - WheelRadius) > 1e-6f)
        throw std::runtime_error("HS6100 deploy contract mismatch: wheel_radius");

    if (c.model_version != kModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping))
        throw std::runtime_error("HS6100 deploy contract mismatch");
    // Envelope: vx up to the delivery's own validated 1.98 m/s straight
    // rolling ceiling (never above 2.0 = the model's max observed command);
    // wz small (turning is NOT a claimed capability); vy contract-locked 0
    // because AS2-W has no lateral velocity estimate (HOST_PATCH_SPEC.md 4).
    if (!std::isfinite(c.vx_limit) || c.vx_limit <= 0.f || c.vx_limit > 2.f ||
        !std::isfinite(c.wz_limit) || c.wz_limit < 0.f || c.wz_limit > .8f ||
        !std::isfinite(c.vy_limit) || c.vy_limit != 0.f)
        throw std::runtime_error("HS6100 deploy contract mismatch: envelope");
    if (!std::isfinite(c.fall_gravity_z) ||
        c.fall_gravity_z > -.3f || c.fall_gravity_z < -.9f)
        throw std::runtime_error("HS6100 deploy contract mismatch: fall_gravity_z");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : WheelKp)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("HS6100 q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)),
      hs_(as2w_hs::Config{}, as2w_hs::kDefaultQ12) {}

void Controller::arm() {
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_z_ = -1.f;
    entered_ = false;
    hs_needs_reset_ = true;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

void Controller::build_meas(const SensorState& s, const float* meas_vx_override,
                            const float* meas_vy_override) {
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    // Projected gravity in the BODY frame (z ~= -1 upright) - identical to the
    // delivered proj_gravity_from_quat_wxyz / the tape generator.
    const float gx = -2.f * (x * z - w * y);
    const float gz = 2.f * (x * x + y * y) - 1.f;
    last_gravity_z_ = gz;
    // pitch: atan2(g_x, -g_z) in degrees, nose-down positive (delivery
    // make_tape.py / HOST_PATCH_SPEC.md section 4).
    const double pitch = std::atan2(static_cast<double>(gx),
                                    -static_cast<double>(gz)) * 180.0 / kPi;

    double signed_sum = 0.0, abs_sum = 0.0;
    for (std::size_t j = 0; j < 4; ++j) {
        const double dq = static_cast<double>(s.velocity[LegJointCount + j]);
        signed_sum += dq;
        abs_sum += std::abs(dq);
    }
    const double signed_mean = .25 * signed_sum;
    const double abs_mean = .25 * abs_sum;
    double vx = 0.0;
    if (meas_vx_override != nullptr) {
        vx = *meas_vx_override;              // tape parity only
    } else if (abs_mean <= 1e-3) {
        vx = 0.0;
    } else {
        // The four wheels spin at the same signed rate when rolling straight;
        // |signed mean| >= 0.5 |mean| is that consistency test. If a wheel-sign
        // convention turns out to be mirrored, the magnitude is still the true
        // rolling speed and the sign follows the previous reference, so the
        // mode classification and the small P term stay bounded.
        const bool consistent = std::abs(signed_mean) >= .5 * abs_mean;
        vx = consistent ? WheelRadius * signed_mean
                        : std::copysign(WheelRadius * abs_mean,
                                        hs_.info().vx_ref >= 0.0 ? 1.0 : -1.0);
    }
    meas_.vx = vx;
    // No lateral estimator exists on AS2-W; vy is LOCKED to 0 in the field
    // path (HOST_PATCH_SPEC.md section 4). The tape-parity build injects the
    // tape's own value so the layer's |v|-dependent mode/authority scheduling is
    // compared exactly.
    meas_.vy = meas_vy_override != nullptr ? *meas_vy_override : 0.0;
    meas_.wz = s.gyro[2];
    meas_.pitch = pitch;
    meas_.pitch_rate = static_cast<double>(s.gyro[1]) * 180.0 / kPi;
}

Targets Controller::step(const SensorState& sensors, const Vector3& command,
                         float age_seconds) {
    return step_impl(sensors, command, age_seconds, nullptr, nullptr);
}

#if defined(AS2W_HS6100_REPLAY_TESTING)
Targets Controller::step_with_meas(const SensorState& sensors, const Vector3& command,
                                   float age_seconds, float vx, float vy) {
    return step_impl(sensors, command, age_seconds, &vx, &vy);
}
#endif

Targets Controller::step_impl(const SensorState& s, const Vector3& command,
                              float age_seconds, const float* meas_vx_override,
                              const float* meas_vy_override) {
    if (!armed_) return {};
    const bool invalid_command =
        std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        command[1] != 0.f ||
        std::abs(command[2]) > config_.wz_limit * 1.00002f + 1e-6f;
    if (!finite(command) || invalid_command ||
        !std::isfinite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) { stop(); return {}; }
    {
        const auto& q = s.body_to_world_wxyz;
        const float norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
        if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    }
    build_meas(s, meas_vx_override, meas_vy_override);
    // Deployment-layer tilt stop (60 deg). The delivered policy and its layer
    // have no fall detector of their own.
    if (last_gravity_z_ > config_.fall_gravity_z) { stop(); return {}; }

    // Layer takeover semantics (action_chain.md section 4): reset(q_measured)
    // exactly once, on the first frame after arm().
    if (hs_needs_reset_) {
        std::array<double, 12> q_now{};
        for (std::size_t i = 0; i < LegJointCount; ++i)
            q_now[i] = static_cast<double>(s.position[i]);
        hs_.reset(&q_now);
        hs_needs_reset_ = false;
        entered_ = true;
    }

    // ---- (1) layer pre: mode + vy shaping, BEFORE the observation ----------
    const std::array<double, 3> hs_cmd{
        static_cast<double>(command[0]), static_cast<double>(command[1]),
        static_cast<double>(command[2])};
    const as2w_hs::Info info = hs_.pre(0.0, hs_cmd, meas_, config_.dt);

    // ---- (2) 57-dim observation (delivered order) -------------------------
    Features obs{};
    for (std::size_t i = 0; i < 3; ++i) obs[i] = s.gyro[i] * AngScale;
    {
        const auto& q = s.body_to_world_wxyz;
        const float norm2 = q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3];
        const float inv = 1.f / std::sqrt(norm2);
        const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
        obs[3] = -2.f * (x * z - w * y);
        obs[4] = -2.f * (y * z + w * x);
        obs[5] = 2.f * (x * x + y * y) - 1.f;
    }
    obs[6] = command[0];
    obs[7] = static_cast<float>(info.vy_eff);
    obs[8] = command[2];
    for (std::size_t i = 0; i < MotorCount; ++i)
        obs[9 + i] = s.position[i] - Defaults[i];
    for (std::size_t i = 0; i < 4; ++i) obs[9 + LegJointCount + i] = 0.f;  // wheel q
    for (std::size_t i = 0; i < MotorCount; ++i)
        obs[25 + i] = s.velocity[i] * DqScale;
    for (std::size_t i = 0; i < MotorCount; ++i)
        obs[41 + i] = last_raw_[i];
    last_obs_ = obs;

    // ---- (3) policy -------------------------------------------------------
    auto output = runner_.forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
                      .at("action");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }
    Motors clipped{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        clipped[i] = std::clamp(output[i], -ClipActions, ClipActions);
        last_raw_[i] = clipped[i];
    }
    // Delivered decode (s2s_common.decode_action / hs_contract.hpp).
    as2w_hs::DecodedTargets pol{};
    for (std::size_t i = 0; i < LegJointCount; ++i)
        pol.q[i] = static_cast<double>(Defaults[i]) +
                   static_cast<double>(clipped[i]) * static_cast<double>(ActScale[i]);
    for (std::size_t i = 0; i < 4; ++i)
        pol.dq[i] = static_cast<double>(clipped[LegJointCount + i]) * WheelActScale;

    // ---- (4) layer post: stance/policy blend, 半锁腿, rate limits ----------
#if defined(AS2W_HS_LAYER_OFF)
    // ROLLBACK BUILD ONLY (delivery HOST_PATCH_SPEC.md section 9): bare
    // pass-through, re-exposes the zero-speed creep / reverse nose-up / 2-4 Hz
    // pumping the layer was introduced to remove. Never the field contract.
    as2w_hs::Result res{};
    res.q = pol.q;
    res.dq = pol.dq;
#else
    const as2w_hs::Result res = hs_.post(meas_, pol, config_.dt);
#endif

    Targets targets;
    targets.active = true;
    for (std::size_t i = 0; i < LegJointCount; ++i)
        targets.motors[i] = {static_cast<float>(res.q[i]), 0.f, LegKp, LegKd};
    for (std::size_t i = 0; i < 4; ++i)
        targets.motors[LegJointCount + i] = {
            0.f, static_cast<float>(res.dq[i]), WheelKp, WheelKd};
    targets.action = clipped;
    return targets;
}
}  // namespace as2w_hs6100_deploy
