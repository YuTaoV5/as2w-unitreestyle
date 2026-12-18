#include "himstrict_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_himstrict_deploy {
namespace {

// The delivered package identity (manifest.yaml policy_id). Any other value
// means a different revision and must re-run the full offline chain.
constexpr const char* kModelVersion = "as2w-himstrict-15600-contract-20261127";

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N) throw std::runtime_error("HIMSTRICT YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
double clampd(double x, double lo, double hi) { return std::clamp(x, lo, hi); }

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_himstrict_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("HIMSTRICT expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    // Keep the TypeInfo objects alive in named variables: GetTensorTypeAndShapeInfo
    // returns an UNOWNED view, so chaining it on a temporary leaves a dangling handle.
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    const auto shape_ok = [](const std::vector<int64_t>& s, std::size_t dim) {
        // The delivered graph exports a dynamic batch axis ('batch'); the
        // publisher always feeds [1, dim].
        return s.size() == 2 && (s[0] == 1 || s[0] == -1) &&
            static_cast<std::size_t>(s[1]) == dim;
    };
    if (std::string(input.get()) != "obs" || std::string(output.get()) != "action"
        || !shape_ok(in.GetShape(), ObsDim) || !shape_ok(out.GetShape(), ActionDim)
        || in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT
        || out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error("HIMSTRICT ONNX tensor contract mismatch");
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
        !std::isfinite(c.vx_limit) || c.vx_limit <= 0.f || c.vx_limit > 1.f ||
        !std::isfinite(c.wz_limit) || c.wz_limit < 0.f || c.wz_limit > 1.f)
        throw std::runtime_error("HIMSTRICT deploy contract mismatch");
    // Lateral is locked OFF on hardware (known_failures F6: vy unverified;
    // with vy=0 the training deadzone reduces to |vx|). A nonzero yaml
    // vy_limit would silently re-open the unverified domain.
    if (c.vy_limit != 0.f)
        throw std::runtime_error("HIMSTRICT deploy contract mismatch: vy_limit must be 0 (lateral locked)");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("HIMSTRICT q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    for (auto& f : history_) f.fill(0.f);
    last_raw_.fill(0.f);
    last_obs_.fill(0.f);
    last_gravity_z_ = -1.f;
    entered_ = false;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

Targets Controller::step(const SensorState& s, const Vector3& command, float age_seconds) {
    if (!armed_) return {};
    // Contract command envelope from deploy.yaml. The publisher map never
    // emits vy; a nonzero vy here is a wiring bug and disarms.
#if defined(AS2W_HIMSTRICT_REPLAY_TESTING)
    // Replay-only bypass: the delivered tape drives TRAINING-domain commands
    // (fwd vx=0.72, rev -0.64, yaw wz=0.72) that intentionally exceed the
    // field envelope (vx 0.50 / wz 0.30, 2026-11-28 walking trial). The
    // envelope is a deployment-layer guard ABSENT from the delivered
    // contract Runtime, and tape parity must reproduce the delivered chain
    // frame-for-frame. The publish binary keeps the guard and the startup
    // audit asserts it.
    const bool invalid_command = command[1] != 0.f;
#else
    const bool invalid_command = std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        command[1] != 0.f ||
        std::abs(command[2]) > config_.wz_limit * 1.00002f;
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
    // Projected gravity in BODY frame from the quaternion (z ~= -1 upright;
    // identical to the delivered contract.projected_gravity R.T @ [0,0,-1]).
    const float grav_b[3] = {-2.f * (x*z - w*y), -2.f * (y*z + w*x),
                             2.f * (x*x + y*y) - 1.f};
    last_gravity_z_ = grav_b[2];
    // Deployment-layer tilt stop: 60 deg (entry_exit.md §2 failure limit).
    if (grav_b[2] > FallGravityZ) { stop(); return {}; }

    // Training small-command deadzone (strict_env.py:598-599): |vx,vy| <= 0.2
    // -> both zeroed, wz unaffected. Operator decision 2026-11-27: keep it.
    Vector3 cmd = command;
    if (std::sqrt(cmd[0]*cmd[0] + cmd[1]*cmd[1]) <= CmdDeadzone) {
        cmd[0] = 0.f;
        cmd[1] = 0.f;
    }

    // ---- newest frame(57) (observation.py build_frame order) ---------------
    Frame frame{};
    for (std::size_t i = 0; i < 3; ++i) frame[i] = s.gyro[i] * AngScale;
    for (std::size_t i = 0; i < 3; ++i) frame[3 + i] = grav_b[i];
    for (std::size_t i = 0; i < 3; ++i) frame[6 + i] = cmd[i] * CmdScale[i];
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[9 + i] = s.position[i] - Defaults[i];
    for (std::size_t i = 0; i < 4; ++i) frame[9 + LegJointCount + i] = 0.f;  // Q2
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[25 + i] = s.velocity[i] * DqScale;
    for (std::size_t i = 0; i < 4; ++i) frame[25 + LegJointCount + i] = 0.f; // Q1
    for (std::size_t i = 0; i < MotorCount; ++i)
        frame[41 + i] = last_raw_[i];

    // ---- history: 6 frames NEWEST FIRST (observation.py push_history) ------
    if (!entered_) {
        // Entry semantics (entry_exit.md §1): all 6 frames equal the current
        // frame and last_action = 0 (arm() cleared last_raw_).
        history_.fill(frame);
        entered_ = true;
    } else {
        for (std::size_t k = History - 1; k > 0; --k) history_[k] = history_[k - 1];
        history_[0] = frame;
    }
    Features obs{};
    for (std::size_t k = 0; k < History; ++k)
        for (std::size_t i = 0; i < FrameDim; ++i)
            obs[k * FrameDim + i] = history_[k][i];
    last_obs_ = obs;

    // ---- policy ------------------------------------------------------------
    auto output = runner_.forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
                      .at("action");
    if (output.size() != ActionDim || !finite(output)) { stop(); return {}; }

    // ---- action pack (action.py pack): clip +-100, NO filter ---------------
    Motors clipped{};
    for (std::size_t i = 0; i < MotorCount; ++i) {
        clipped[i] = std::clamp(output[i], -ClipActions, ClipActions);
        last_raw_[i] = clipped[i];  // next frame's last_action = clipped raw
    }

    // ---- final 16-axis targets --------------------------------------------
    Targets result;
    result.active = true;
    for (std::size_t i = 0; i < LegJointCount; ++i)
        result.motors[i] = {Defaults[i] + clipped[i] * ActionScale,
                            0.f, LegKp, LegKd};
    for (std::size_t i = 0; i < 4; ++i) {
        double dq = static_cast<double>(clipped[LegJointCount + i]) * WheelVelScale;
#if !defined(AS2W_HIMSTRICT_REPLAY_TESTING)
        // Outer wheel-target cap (known_failures §2 suggested +-6 for the
        // zero-command first flight; lifted to +-40 on 2026-11-28 for the
        // walking envelope — the delivered tape commands up to ~35 rad/s at
        // vx 0.72, so a 6 rad/s cap would clip the policy mid-walk).
        // Field builds only; the startup audit asserts the constant.
        dq = clampd(dq, -WheelFieldCap, WheelFieldCap);
#endif
        result.motors[LegJointCount + i] = {0.f, static_cast<float>(dq),
                                            WheelKp, WheelKd};
    }
    result.action = clipped;
    return result;
}
}  // namespace as2w_himstrict_deploy
