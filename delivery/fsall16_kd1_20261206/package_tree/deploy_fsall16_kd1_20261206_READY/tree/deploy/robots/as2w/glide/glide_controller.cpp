#include "glide_controller.hpp"

#include <algorithm>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_glide_deploy {
namespace {

// Delivery identity (manifest.json policy_id + package_version + date).
constexpr const char* kModelVersion = "as2w-biped-glide-26000-v3.2-20261126";

// configuration order -> policy order (inverse of Pol2Cfg).
constexpr std::array<std::size_t, MotorCount> Cfg2Pol = [] {
    std::array<std::size_t, MotorCount> out{};
    for (std::size_t p = 0; p < MotorCount; ++p) out[Pol2Cfg[p]] = p;
    return out;
}();

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N)
        throw std::runtime_error("GLIDE YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
float clampf(float x, float lo, float hi) { return std::clamp(x, lo, hi); }
float wrap_pi(float a) { return std::atan2(std::sin(a), std::cos(a)); }

// ---- Hamilton WXYZ quaternion helpers (identical to runtime/control.py) ----
struct Quat { float w, x, y, z; };

Quat qmul(const Quat& a, const Quat& b) {
    return {a.w*b.w - (a.x*b.x + a.y*b.y + a.z*b.z),
            a.w*b.x + b.w*a.x + (a.y*b.z - a.z*b.y),
            a.w*b.y + b.w*a.y + (a.z*b.x - a.x*b.z),
            a.w*b.z + b.w*a.z + (a.x*b.y - a.y*b.x)};
}
Vector3 qrotate(const Quat& q, const Vector3& v) {
    const Vector3 u{q.x, q.y, q.z};
    const Vector3 uv{u[1]*v[2] - u[2]*v[1], u[2]*v[0] - u[0]*v[2], u[0]*v[1] - u[1]*v[0]};
    const Vector3 uuv{u[1]*uv[2] - u[2]*uv[1], u[2]*uv[0] - u[0]*uv[2], u[0]*uv[1] - u[1]*uv[0]};
    return {v[0] + 2.f*(q.w*uv[0] + uuv[0]),
            v[1] + 2.f*(q.w*uv[1] + uuv[1]),
            v[2] + 2.f*(q.w*uv[2] + uuv[2])};
}
Quat qinverse(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
Vector3 qinverse_rotate(const Quat& q, const Vector3& v) { return qrotate(qinverse(q), v); }

Quat normalized(const std::array<float, 4>& q) {
    const float n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    const float inv = 1.f / std::sqrt(n2);
    return {q[0]*inv, q[1]*inv, q[2]*inv, q[3]*inv};
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_glide_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 3 || session.GetOutputCount() != 2)
        throw std::runtime_error("GLIDE expects three ONNX inputs and two outputs");
    struct Expect { bool input; std::size_t i; const char* name; int64_t dims[3]; std::size_t rank; };
    const Expect wants[] = {
        {true, 0, "observation", {-1, 50, 0}, 2},
        {true, 1, "history", {-1, 10, 50}, 3},
        {true, 2, "command", {-1, 3, 0}, 2},
        {false, 0, "issued", {-1, 16, 0}, 2},
        {false, 1, "raw", {-1, 16, 0}, 2}};
    for (const auto& w : wants) {
        const auto n = w.input ? session.GetInputNameAllocated(w.i, allocator)
                               : session.GetOutputNameAllocated(w.i, allocator);
        if (std::string(n.get()) != w.name)
            throw std::runtime_error(std::string("GLIDE ONNX tensor name mismatch: ") + w.name);
        const auto type = w.input ? session.GetInputTypeInfo(w.i)
                                  : session.GetOutputTypeInfo(w.i);
        const auto info = type.GetTensorTypeAndShapeInfo();
        const auto shape = info.GetShape();
        if (info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
            shape.size() != w.rank)
            throw std::runtime_error(std::string("GLIDE ONNX tensor rank/dtype mismatch: ") + w.name);
        for (std::size_t d = 1; d < shape.size(); ++d)
            if (shape[d] != w.dims[d])
                throw std::runtime_error(std::string("GLIDE ONNX tensor shape mismatch: ") + w.name);
    }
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
    if (root["park_position_hold"]) c.park_position_hold = root["park_position_hold"].as<bool>();

    if (c.model_version != kModelVersion ||
        root["observation_size"].as<int>() != static_cast<int>(ObsDim) ||
        root["history_size"].as<int>() != static_cast<int>(HistoryLen) ||
        root["action_size"].as<int>() != static_cast<int>(ActionDim) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-6f ||
        std::abs(root["leg_scale"].as<float>() - LegScale) > 1e-6f ||
        std::abs(root["wheel_scale"].as<float>() - WheelScale) > 1e-6f ||
        std::abs(root["wheel_target_clip"].as<float>() - WheelTargetClip) > 1e-6f ||
        std::abs(root["wheel_action_clip"].as<float>() - WheelActionClip) > 1e-6f ||
        !finite(c.defaults) || !finite(c.stiffness) || !finite(c.damping))
        throw std::runtime_error("GLIDE deploy contract mismatch");
    // Masked / active axis sets (policy order) are contract, not tuning.
    const auto masked = read_array<int, MaskedIds.size()>(root["masked_action_indices"]);
    for (std::size_t i = 0; i < MaskedIds.size(); ++i)
        if (masked[i] != static_cast<int>(MaskedIds[i]))
            throw std::runtime_error("GLIDE masked_action_indices contract mismatch");
    const auto active = read_array<int, ActiveIds.size()>(root["active_action_indices"]);
    for (std::size_t i = 0; i < ActiveIds.size(); ++i)
        if (active[i] != static_cast<int>(ActiveIds[i]))
            throw std::runtime_error("GLIDE active_action_indices contract mismatch");
    // Command envelope: the delivery trains/evaluates vx and wz in [-1,+1] and
    // holds vy at exactly 0 (the wrapper never emits lateral velocity).
    if (!std::isfinite(c.vx_limit) || c.vx_limit <= 0.f || c.vx_limit > 1.f ||
        !std::isfinite(c.vy_limit) || c.vy_limit != 0.f ||
        !std::isfinite(c.wz_limit) || c.wz_limit <= 0.f || c.wz_limit > 1.f)
        throw std::runtime_error("GLIDE deploy contract mismatch: command envelope");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const std::size_t p = Cfg2Pol[i];
        const float want_q = i < LegJointCount ? PdReference[p] : 0.f;
        if (c.joint_names[i] != JointOrder[i] ||
            std::abs(c.defaults[i] - want_q) > 1e-4f ||
            std::abs(c.stiffness[i] - (i < LegJointCount ? LegKp : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegJointCount ? LegKd : WheelKd)) > 1e-5f)
            throw std::runtime_error("GLIDE q/default/gain contract mismatch");
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    previous_.fill(0.f);
    last_raw_.fill(0.f);
    last_issued_.fill(0.f);
    last_obs_.fill(0.f);
    for (auto& h : history_) h.fill(0.f);
    last_cmd_ = {};
    heading_ = 0.f;
    yaw_ = 0.f;
    yaw_rate_ = 0.f;
    last_gravity_x_ = 0.f;
    last_gravity_y_ = 0.f;
    parking_ = Parking{};
    wrapper_last_turn_ = false;
    history_ready_ = false;
    frames_ = 0;
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

bool Controller::build_observation(const SensorState& s, Features& obs) {
    const auto& q = s.body_to_world_wxyz;
    const float n2 = q[0]*q[0] + q[1]*q[1] + q[2]*q[2] + q[3]*q[3];
    if (n2 < .81f || n2 > 1.21f) return false;
    const Quat task{TaskInBody[0], TaskInBody[1], TaskInBody[2], TaskInBody[3]};
    const Quat world_from_body = normalized(q);
    const Quat world_from_task = qmul(world_from_body, task);
    const Vector3 forward = qrotate(world_from_task, {1.f, 0.f, 0.f});
    const Vector3 gravity = qinverse_rotate(world_from_task, {0.f, 0.f, -1.f});
    // Task-frame angular velocity: one body->task transform for an IMU gyro
    // already expressed in the body frame (DELIVERY_CONTRACT.md).
    const Vector3 angular = qinverse_rotate(task, s.gyro);
    // World-frame angular velocity and the heading derivative (yaw_rate).
    const Vector3 world_omega = qrotate(world_from_body, s.gyro);
    const Vector3 derivative{
        world_omega[1]*forward[2] - world_omega[2]*forward[1],
        world_omega[2]*forward[0] - world_omega[0]*forward[2],
        world_omega[0]*forward[1] - world_omega[1]*forward[0]};
    const float xy2 = std::max(forward[0]*forward[0] + forward[1]*forward[1], 1e-4f);
    yaw_ = std::atan2(forward[1], forward[0]);
    yaw_rate_ = (forward[0]*derivative[1] - forward[1]*derivative[0]) / xy2;
    last_gravity_x_ = gravity[0];
    last_gravity_y_ = gravity[1];

    obs[0] = angular[0] * GyroScale;
    obs[1] = angular[1] * GyroScale;
    obs[2] = angular[2] * GyroScale;
    obs[3] = gravity[0];
    obs[4] = gravity[1];
    obs[5] = gravity[2];
    for (std::size_t p = 0; p < LegJointCount; ++p)
        obs[6 + p] = s.position[Pol2Cfg[p]] - PoseReference[p];
    for (std::size_t p = 0; p < MotorCount; ++p)
        obs[18 + p] = s.velocity[Pol2Cfg[p]] * DqScale;
    for (std::size_t p = 0; p < MotorCount; ++p)
        obs[34 + p] = previous_[p];
    return true;
}

void Controller::wrapped_command(int step_index, float yaw, float yaw_rate,
                                 const std::array<float, 2>& axle,
                                 float planar_speed, const Vector3& intent,
                                 Vector3& out) {
    Vector3 drive = intent;
    const bool turning = std::abs(intent[2]) > 1e-8f;
    // The delivery's own 2 s takeover wait: intent passes straight through.
    if (step_index >= static_cast<int>(TakeoverWaitS / StepDt + .5f)) {
        if (wrapper_last_turn_ && !turning) heading_ = yaw;
        drive[2] = turning ? intent[2] : clampf(wrap_pi(heading_ - yaw), -1.f, 1.f);
        // ---- Parking.update (1:1 port of runtime/control.py) ----
        auto& p = parking_;
        const float dt = StepDt;
        const bool parked = std::max(std::max(std::abs(intent[0]),
                                              std::abs(intent[1])),
                                     std::abs(intent[2])) <= ZeroIntentEps;
        const bool turn_request = std::abs(intent[2]) > ZeroIntentEps;
        const bool starting_brake = parked && p.previous_turn;
        p.braking = parked && (p.braking || starting_brake);
        p.park_age = parked ? p.park_age + dt : 0.f;
        if (!parked) p.yaw_reference = yaw;
        if (starting_brake) p.release_yaw = yaw;
        const float turn_travel = wrap_pi(yaw - p.release_yaw);
        const float initial_wz = starting_brake ? p.previous_wz : p.brake_command;
        if (starting_brake)
            p.ramp_deceleration = std::max(
                initial_wz * initial_wz / (2.f * YawBudgetRad), MinBrakeDecelRadS2);
        const float rate = (initial_wz >= 0.f ? 1.f : -1.f) *
            std::max(std::abs(initial_wz) - p.ramp_deceleration * dt, 0.f);
        p.brake_command =
            (p.braking && std::abs(turn_travel) < YawTravelLimitRad) ? rate : 0.f;
        const bool quiet = std::abs(yaw_rate) < BrakeQuietRadS;
        const bool slew_done = p.braking && p.brake_command == 0.f;
        p.yaw_quiet_age = (slew_done && quiet) ? p.yaw_quiet_age + dt : 0.f;
        p.brake_age = p.braking ? p.brake_age + dt : 0.f;
        const bool handoff = p.braking &&
            (p.yaw_quiet_age + 1e-6f >= BrakeQuietS || p.brake_age + 1e-6f >= BrakeMaxS);
        const float target = p.release_yaw +
            clampf(turn_travel, -YawTravelLimitRad, YawTravelLimitRad);
        if (handoff) { p.yaw_reference = wrap_pi(target); p.braking = false; }
        const float yaw_error = wrap_pi(p.yaw_reference - yaw);

        const bool acquire = parked && !p.braking && !p.anchored && quiet &&
            planar_speed < ParkQuietSpeedMps;
        p.anchor_age = acquire ? p.anchor_age + dt : 0.f;
        const bool new_anchor = acquire && p.anchor_age + 1e-6f >= ParkAnchorS;
        p.anchored = parked && (p.anchored || new_anchor);
        if (new_anchor) {
            p.anchor_xy[0] = axle[0];
            p.anchor_xy[1] = axle[1];
            p.anchor_yaw = p.yaw_reference;
        }
        const float dir[2] = {std::cos(p.anchor_yaw), std::sin(p.anchor_yaw)};
        // Deployment variant: without a validated odometry feed the anchor
        // position term is forced to exactly 0 (documented in the header).
        const float displacement = config_.park_position_hold
            ? (axle[0] - p.anchor_xy[0]) * dir[0] + (axle[1] - p.anchor_xy[1]) * dir[1]
            : 0.f;
        const float blend = dt / (ParkFilterTauS + dt);
        const float delta = displacement - p.filtered_error;
        const float filtered = displacement - (1.f - blend) * delta;
        p.filtered_error = (p.anchored && !new_anchor) ? filtered : 0.f;
        const float alignment = std::max(std::cos(p.anchor_yaw - yaw), 0.f);
        const float hold_vx = clampf(-ParkVxGain * p.filtered_error * alignment,
                                     -ParkVxLimit, ParkVxLimit);
        const float hold_wz = clampf(yaw_error, -ParkWzLimit, ParkWzLimit);
        out = drive;
        out[0] = parked ? hold_vx : drive[0];
        out[2] = parked ? (p.braking ? p.brake_command : hold_wz) : drive[2];
        p.previous_turn = turn_request;
        p.previous_wz = drive[2];
        wrapper_last_turn_ = turning;
        return;
    }
    wrapper_last_turn_ = turning;
    out = drive;
}

Targets Controller::step(const SensorState& s, const Vector3& intent,
                         float age_seconds) {
    if (!armed_) return {};
    if (!finite(intent) || !std::isfinite(age_seconds) || age_seconds < 0.f ||
        age_seconds > .05f || !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) {
        stop();
        return {};
    }
    // Intent envelope (the deploy.yaml vx/wz limits are applied upstream by the
    // publisher's joystick map; anything outside the delivery's [-1,1] domain is
    // a wiring error and disarms).
    if (std::abs(intent[0]) > 1.f + 1e-5f || std::abs(intent[1]) > 1e-5f ||
        std::abs(intent[2]) > 1.f + 1e-5f) {
        stop();
        return {};
    }

    Features obs{};
    if (!build_observation(s, obs)) { stop(); return {}; }
    last_obs_ = obs;

    const int step_index = frames_;
    ++frames_;

    const bool pose_valid = s.pose_valid && config_.park_position_hold;
    const float planar_speed = pose_valid
        ? std::sqrt(s.world_velocity_xy[0] * s.world_velocity_xy[0] +
                    s.world_velocity_xy[1] * s.world_velocity_xy[1])
        : 0.f;
    Vector3 cmd{};
    if (!history_ready_) {
        // First frame: the heading reference is the measured wrapped heading
        // (the delivery's Commands(initial_yaw) is given the entry heading).
        heading_ = yaw_;
        parking_ = Parking{};
        parking_.yaw_reference = yaw_;
        wrapper_last_turn_ = false;
        cmd = intent;
    } else {
        wrapped_command(step_index, yaw_, yaw_rate_, s.axle_xy, planar_speed,
                        intent, cmd);
    }
    last_cmd_ = cmd;

    if (!history_ready_) {
        for (auto& h : history_) h = obs;
        history_ready_ = true;
    } else {
        for (std::size_t i = 0; i + 1 < HistoryLen; ++i) history_[i] = history_[i + 1];
        history_[HistoryLen - 1] = obs;
    }

    std::vector<float> obs_vec(obs.begin(), obs.end());
    std::vector<float> hist_vec;
    hist_vec.reserve(HistoryLen * ObsDim);
    for (const auto& h : history_) hist_vec.insert(hist_vec.end(), h.begin(), h.end());
    std::vector<float> cmd_vec{cmd[0], cmd[1], cmd[2]};

    auto outputs = runner_.forward({{"observation", obs_vec},
                                    {"history", hist_vec},
                                    {"command", cmd_vec}});
    if (outputs.count("issued") == 0 || outputs.count("raw") == 0) { stop(); return {}; }
    const auto& issued = outputs.at("issued");
    const auto& raw = outputs.at("raw");
    if (issued.size() != ActionDim || raw.size() != ActionDim ||
        !finite(issued) || !finite(raw)) {
        stop();
        return {};
    }

    Targets result;
    result.active = true;
    for (std::size_t p = 0; p < MotorCount; ++p) {
        last_raw_[p] = raw[p];
        float applied = issued[p];
        // remask: rear-wheel issued clipped to +-20, then the ten masked axes
        // forced to exactly 0 (leg masked targets fall back to PdReference).
        if (p >= 12) applied = clampf(applied, -WheelActionClip, WheelActionClip);
        for (auto m : MaskedIds) if (m == p) applied = 0.f;
        last_issued_[p] = applied;
        previous_[p] = applied;
        const std::size_t cfg = Pol2Cfg[p];
        if (p < LegJointCount) {
            result.action[cfg] = applied;
            result.motors[cfg] = {PdReference[p] + LegScale * applied, 0.f,
                                  LegKp, LegKd};
        } else {
            const float wheel_target =
                clampf(applied * WheelScale, -WheelTargetClip, WheelTargetClip);
            result.action[cfg] = wheel_target;
            result.motors[cfg] = {0.f, wheel_target, 0.f, WheelKd};
        }
    }
    result.command = cmd;
    return result;
}
}  // namespace as2w_glide_deploy
