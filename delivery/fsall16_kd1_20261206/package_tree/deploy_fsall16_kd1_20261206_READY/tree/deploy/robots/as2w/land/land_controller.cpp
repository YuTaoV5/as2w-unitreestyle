#include "land_controller.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_land_deploy {
namespace {

// Delivery identity. 2026-11-30 revision: package
// AS2W-landing-19a.10-31800_20261130, manifest policy_id
// "AS2W-landing-19a.10-31800". Interface is unchanged vs 19a.7-25600 (and vs
// 18b.9-19000); only the ONNX weights and the sensor tape changed. This string
// is the deployment-side identity of the SAME package and MUST equal
// models/land/deploy.yaml:model_version.
constexpr const char* kModelVersion = "as2w-landing-19a10-31800-20261130";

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
        throw std::runtime_error("LAND YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

// Projected gravity, body frame, upright = (0,0,-1). This is the delivered
// form (runtime/policy.py observation(): 2*(x*x+y*y)-1 for z), equal to
// -R^T e_z; the delivery warns against a cos(tilt) approximation.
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
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_land_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("LAND expects one ONNX input and one output");
    const auto in_name = session.GetInputNameAllocated(0, allocator);
    const auto out_name = session.GetOutputNameAllocated(0, allocator);
    // Keep the TypeInfo objects alive: GetTensorTypeAndShapeInfo() on a
    // temporary TypeInfo returns a view into freed memory.
    const auto in_type = session.GetInputTypeInfo(0);
    const auto out_type = session.GetOutputTypeInfo(0);
    const auto in_info = in_type.GetTensorTypeAndShapeInfo();
    const auto out_info = out_type.GetTensorTypeAndShapeInfo();
    const auto in_shape = in_info.GetShape();
    const auto out_shape = out_info.GetShape();
    if (std::string(in_name.get()) != "observation" ||
        std::string(out_name.get()) != "raw_action")
        throw std::runtime_error(
            "LAND ONNX I/O names must be observation -> raw_action");
    if (in_shape.size() != 2 || out_shape.size() != 2 ||
        (in_shape[1] > 0 && in_shape[1] != static_cast<int64_t>(ObsDim)) ||
        (out_shape[1] > 0 && out_shape[1] != static_cast<int64_t>(ActionDim)) ||
        in_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        out_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error(
            "LAND ONNX shape must be [batch,53] -> [batch,16] f32");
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
    c.landed_gravity_z = root["landed_gravity_z"]
                             ? root["landed_gravity_z"].as<float>()
                             : HardLandedGravityZ;
    c.landed_dwell_frames = root["landed_dwell_frames"]
                                ? root["landed_dwell_frames"].as<int>()
                                : HardLandedDwellFrames;

    if (c.model_version != kModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-6f ||
        std::abs(root["leg_scale"].as<float>() - LegScale) > 1e-6f ||
        std::abs(root["wheel_scale"].as<float>() - WheelScale) > 1e-6f ||
        std::abs(root["wheel_target_clip"].as<float>() - WheelTargetClip) > 1e-6f ||
        std::abs(root["action_clip"].as<float>() - ActionClip) > 1e-6f ||
        std::abs(root["front_raw_clip"].as<float>() - FrontRawClip) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping))
        throw std::runtime_error("LAND deploy contract mismatch");

    // Deployment latch proxy: a yaml edit may only make the latch LATER and
    // longer (safer), never earlier/shorter than the compiled bound, and it may
    // never be disabled.
    if (!std::isfinite(c.landed_gravity_z) ||
        c.landed_gravity_z > HardLandedGravityZ + 1e-6f ||
        c.landed_gravity_z < -1.f ||
        c.landed_dwell_frames < HardLandedDwellFrames ||
        c.landed_dwell_frames > HardLandedDwellFramesMax)
        throw std::runtime_error(
            "LAND landed-gravity proxy outside the compiled bounds");

    for (std::size_t i = 0; i < MotorCount; ++i) {
        const std::size_t p = Cfg2Pol[i];
        const float want_kp = p < LegJointCount ? LegKp : 0.f;
        const float want_kd = p < LegJointCount ? LegKd : WheelKd;
        const float want_default =
            p < LegJointCount ? Bias[p] : 0.f;
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - want_default) > 1e-5f ||
            std::abs(c.stiffness[i] - want_kp) > 1e-5f ||
            std::abs(c.damping[i] - want_kd) > 1e-5f)
            throw std::runtime_error(
                "LAND q/default/gain contract mismatch at index " +
                std::to_string(i) + " name=" + c.joint_names[i] +
                " want=" + JointOrder[i] + " default=" +
                std::to_string(c.defaults[i]) + " want " +
                std::to_string(want_default) + " kp=" +
                std::to_string(c.stiffness[i]) + " want " +
                std::to_string(want_kp) + " kd=" +
                std::to_string(c.damping[i]) + " want " +
                std::to_string(want_kd));
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_z_ = -.1f;
    last_gravity_y_ = 0.f;
    landed_streak_ = 0;
    fall_streak_ = 0;
    frames_ = 0;
    landed_ = false;
    armed_ = true;
}

void Controller::seed_history(const Motors& previous_target) {
    // previous_target: CONFIG order; [0,12) = leg q target, [12,16) = wheel dq
    // target (the two fields the publisher actually sends). Delivered
    // initial_history(): legs (last_target - bias)/0.25, wheels last_target/5,
    // both clipped to +-100. The front clamp is NOT applied here; frame 0's
    // wrap applies it (landed is false at arm time).
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const std::size_t cfg = Pol2Cfg[i];
        const float value = i < LegJointCount
            ? (previous_target[cfg] - Bias[i]) / LegScale
            : previous_target[cfg] / WheelScale;
        last_raw_[i] = std::clamp(value, -ActionClip, ActionClip);
    }
}

void Controller::arm(const Motors& previous_target) {
    arm();
    seed_history(previous_target);
}

void Controller::stop() {
    last_raw_.fill(0.f);
    armed_ = false;
}

#ifdef AS2W_LAND_REPLAY_TESTING
void Controller::replay_set_history(const Motors& h_policy_order) {
    last_raw_ = h_policy_order;
}
void Controller::replay_set_landed(bool landed) {
    landed_ = landed;
    landed_streak_ = landed ? config_.landed_dwell_frames : 0;
}
#endif

Targets Controller::step(const SensorState& s, float age_seconds) {
    Targets result;
    if (!armed_) return result;

    // ---- contract guards (any violation disarms; the publisher then goes to
    // EmergencyDamping) -----------------------------------------------------
    if (!std::isfinite(age_seconds) || age_seconds > .05f) { stop(); return {}; }
    if (!finite(s.position) || !finite(s.velocity) || !finite(s.gyro) ||
        !finite(s.body_to_world_wxyz)) { stop(); return {}; }

    const auto gravity = projected_gravity(s.body_to_world_wxyz);
    last_gravity_z_ = gravity[2];
    last_gravity_y_ = gravity[1];

    // Deployment fall guard (the delivery has none): on its back the body
    // gravity_z goes positive; a sustained roll excursion means the landing
    // failed. Both end in EmergencyDamping, exactly like a disarmed policy.
    const bool fall_bad = gravity[2] > FallGravityZMax ||
        std::abs(gravity[1]) > FallRollAbs;
    fall_streak_ = fall_bad ? fall_streak_ + 1 : 0;
    if (fall_streak_ >= FallDwellFrames) { stop(); return {}; }

    // ---- four-wheel-load latch, replaced by the IMU attitude proxy --------
    // State is evaluated at the START of the frame, exactly like the delivered
    // replay (landed[t] is used by wrap() before update_contact() advances it).
    if (gravity[2] <= config_.landed_gravity_z)
        ++landed_streak_;
    else
        landed_streak_ = 0;
    if (!landed_ && landed_streak_ >= config_.landed_dwell_frames)
        landed_ = true;
    result.landed = landed_;

    // ---- observation (53) --------------------------------------------------
    Features obs{};
    for (std::size_t i = 0; i < 3; ++i) obs[i] = GyroScale * s.gyro[i];
    for (std::size_t i = 0; i < 3; ++i) obs[3 + i] = gravity[i];
    // obs[6:9] command: this skill has no command channel -> exactly zero.
    for (std::size_t i = 0; i < 3; ++i) obs[6 + i] = 0.f * CommandScale[i];
    // SensorState arrives in CONFIGURATION (by-type) order; the delivered
    // observation is in POLICY order, so every axis goes through Pol2Cfg.
    for (std::size_t i = 0; i < LegJointCount; ++i)
        obs[9 + i] = s.position[Pol2Cfg[i]] - Reference[i];
    for (std::size_t i = 0; i < MotorCount; ++i)
        obs[21 + i] = DqScale * s.velocity[Pol2Cfg[i]];
    for (std::size_t i = 0; i < MotorCount; ++i) obs[37 + i] = last_raw_[i];
    for (auto& v : obs) v = std::clamp(v, -ActionClip, ActionClip);
    last_obs_ = obs;

    // ---- inference ---------------------------------------------------------
    auto output = runner_
                      .forward({{"observation",
                                 std::vector<float>(obs.begin(), obs.end())}})
                      .at("raw_action");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }
    for (std::size_t i = 0; i < ActionDim; ++i) last_model_[i] = output[i];

    // ---- delivered wrap(): clip -> front clamp -> scales -------------------
    Motors history{};
    for (std::size_t i = 0; i < ActionDim; ++i)
        history[i] = std::clamp(output[i], -ActionClip, ActionClip);
    if (!landed_) {
        history[12] = std::clamp(history[12], -FrontRawClip, FrontRawClip);
        history[13] = std::clamp(history[13], -FrontRawClip, FrontRawClip);
    }
    last_raw_ = history;
    result.action = history;
    result.active = true;

    // Motors are written in CONFIGURATION (by-type) order; policy axis i lands
    // on Pol2Cfg[i].
    for (std::size_t i = 0; i < LegJointCount; ++i) {
        const std::size_t cfg = Pol2Cfg[i];
        result.motors[cfg] = {Bias[i] + LegScale * history[i], 0.f, LegKp, LegKd};
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t cfg = Pol2Cfg[LegJointCount + i];
        result.motors[cfg] = {
            0.f,
            std::clamp(WheelScale * history[LegJointCount + i],
                       -WheelTargetClip, WheelTargetClip),
            0.f, WheelKd};
    }
    ++frames_;
    return result;
}
}  // namespace as2w_land_deploy
