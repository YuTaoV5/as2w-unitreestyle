#include "t15_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_t15_deploy {
namespace {
constexpr float StepDt = .02f;
constexpr float PiF = 3.14159265358979323846f;
// phase clock in double precision (training semantics: numpy/torch double
// constants; a float32 pi drifts ~1e-5 rad at the tail of a long episode)
constexpr double PhaseTwoPi = 6.283185307179586476925287;
constexpr double PhaseDt = 0.02;
constexpr double PhasePeriod = 0.62;
constexpr double PhasePi = 3.14159265358979323846;
constexpr std::array<float, 4> Side{1.f, -1.f, 1.f, -1.f};

constexpr std::uint32_t rotr32(std::uint32_t v, unsigned n) {
    return (v >> n) | (v << (32 - n));
}

// Expected joint order / default pose / gains (training init_state).
constexpr std::array<const char*, MotorCount> ExpectedJoints{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};
constexpr Motors ExpectedDefaults{0, 0, 0, 0, .8f, .8f, .8f, .8f,
                                   -1.6f, -1.6f, -1.6f, -1.6f, 0, 0, 0, 0};

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n) {
    if (!n.IsSequence() || n.size() != N) throw std::runtime_error("T15 YAML array length");
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}
float expect(const YAML::Node& root, const char* key, float value) {
    const auto node = root[key];
    if (!node || !node.IsScalar()) throw std::runtime_error(std::string("T15 missing ") + key);
    const float got = node.as<float>();
    if (std::abs(got - value) > 1e-5f)
        throw std::runtime_error(std::string("T15 contract mismatch: ") + key);
    return got;
}

double wrap_wheel(double angle) {
    // double-precision wrap (training semantics: numpy/torch wrap in
    // float64 from float32 sensor inputs; a float32 a+2*pi rounds at
    // ~4e-6 for large wheel angles). Same pattern as the parity-proven
    // r4000 adapter.
    double shifted = std::fmod(angle + 2. * PhasePi, 4. * PhasePi);
    if (shifted < 0.) shifted += 4. * PhasePi;
    return shifted - 2. * PhasePi;
}

// ---- minimal SHA-256 (the ONNX model ships its weights in an external
// data file; both hashes are pinned in deploy.yaml and verified here so a
// stale/mismatched sidecar can never load silently). ----------------------
class Sha256 {
public:
    explicit Sha256() { reset(); }
    void reset() {
        len_ = 0; buf_len_ = 0;
        std::copy(kInit.begin(), kInit.end(), state_.begin());
    }
    void update(const void* data, std::size_t n) {
        const auto* p = static_cast<const std::uint8_t*>(data);
        len_ += n;
        while (n) {
            const std::size_t take = std::min(n, std::size_t(64) - buf_len_);
            std::memcpy(buf_.data() + buf_len_, p, take);
            buf_len_ += take; p += take; n -= take;
            if (buf_len_ == 64) { block(buf_.data()); buf_len_ = 0; }
        }
    }
    std::string hex() {
        std::uint64_t bits = len_ * 8;
        std::uint8_t pad = 0x80;
        update(&pad, 1);
        const std::uint8_t zero = 0;
        while (buf_len_ != 56) update(&zero, 1);
        std::uint8_t tail[8];
        for (int i = 0; i < 8; ++i) tail[i] = std::uint8_t(bits >> (56 - 8 * i));
        len_ -= 9;  // padding is not message content
        update(tail, 8);
        std::string out;
        out.reserve(64);
        for (std::uint32_t w : state_) {
            for (int i = 28; i >= 0; i -= 4)
                out += "0123456789abcdef"[(w >> i) & 0xf];
        }
        return out;
    }
private:
    void block(const std::uint8_t* p) {
        static const std::uint32_t K[64] = {
            0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
            0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
            0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
            0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
            0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
            0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
            0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
            0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i)
            w[i] = (std::uint32_t(p[4*i]) << 24) | (std::uint32_t(p[4*i+1]) << 16) |
                   (std::uint32_t(p[4*i+2]) << 8) | std::uint32_t(p[4*i+3]);
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = rotr32(w[i-15], 7) ^ rotr32(w[i-15], 18) ^ (w[i-15] >> 3);
            const std::uint32_t s1 = rotr32(w[i-2], 17) ^ rotr32(w[i-2], 19) ^ (w[i-2] >> 10);
            w[i] = w[i-16] + s0 + w[i-7] + s1;
        }
        std::uint32_t a = state_[0], b = state_[1], c = state_[2], d = state_[3];
        std::uint32_t e = state_[4], f = state_[5], g = state_[6], h = state_[7];
        for (int i = 0; i < 64; ++i) {
            const std::uint32_t S1 = rotr32(e, 6) ^ rotr32(e, 11) ^ rotr32(e, 25);
            const std::uint32_t ch = (e & f) ^ (~e & g);
            const std::uint32_t t1 = h + S1 + ch + K[i] + w[i];
            const std::uint32_t S0 = rotr32(a, 2) ^ rotr32(a, 13) ^ rotr32(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t t2 = S0 + maj;
            h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
        }
        state_[0] += a; state_[1] += b; state_[2] += c; state_[3] += d;
        state_[4] += e; state_[5] += f; state_[6] += g; state_[7] += h;
    }
    static constexpr std::array<std::uint32_t, 8> kInit{
        0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a,
        0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::array<std::uint32_t, 8> state_{};
    std::array<std::uint8_t, 64> buf_{};
    std::size_t buf_len_ = 0;
    std::uint64_t len_ = 0;
};

std::string sha256_file(const std::filesystem::path& p) {
    std::ifstream f(p, std::ios::binary);
    if (!f) throw std::runtime_error("T15 cannot open for hashing: " + p.string());
    Sha256 sha;
    std::array<char, 65536> chunk{};
    while (f.read(chunk.data(), chunk.size()) || f.gcount())
        sha.update(chunk.data(), std::size_t(f.gcount()));
    return sha.hex();
}

std::string checked_model(const std::filesystem::path& path) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_t15_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error("T15 expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    const auto in_shape = in.GetShape();
    const auto out_shape = out.GetShape();
    const bool in_ok = std::string(input.get()) == "obs" && in_shape.size() == 2 &&
        (in_shape[0] == 1 || in_shape[0] == -1) && in_shape[1] == 65 &&
        in.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT;
    const bool out_ok = std::string(output.get()) == "action" && out_shape.size() == 2 &&
        (out_shape[0] == 1 || out_shape[0] == -1) && out_shape[1] == 14 &&
        out.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT;
    if (!in_ok || !out_ok)
        throw std::runtime_error("T15 ONNX tensor contract mismatch");
    return path.string();
}
}  // namespace

Config load_config(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    Config c;
    c.model_version = root["model_version"].as<std::string>();
    if (c.model_version != "as2w-layered-t15-20261117" ||
        root["observation_size"].as<int>() != 65 || root["action_size"].as<int>() != 14 ||
        root["step_dt"].as<float>() != StepDt)
        throw std::runtime_error("T15 model contract mismatch");
    const auto dir = path.parent_path();
    const auto policy = root["policy_file"].as<std::string>();
    c.onnx = (dir / policy).lexically_normal();
    // The ONNX keeps its weights in an external data sidecar; both files
    // must sit together under the names the model references.
    if (root["onnx_external_data"]) {
        const auto side_name = root["onnx_external_data"].as<std::string>();
        const auto side = dir / side_name;
        if (!std::filesystem::is_regular_file(side))
            throw std::runtime_error("T15 ONNX external data missing: " + side.string());
        if (root["onnx_sha256"]) {
            const auto want = root["onnx_sha256"].as<std::string>();
            if (sha256_file(c.onnx) != want)
                throw std::runtime_error("T15 ONNX sha256 mismatch");
        }
        if (root["onnx_data_sha256"]) {
            const auto want = root["onnx_data_sha256"].as<std::string>();
            if (sha256_file(side) != want)
                throw std::runtime_error("T15 ONNX external-data sha256 mismatch");
        }
    }
    c.joint_names = read_array<std::string, MotorCount>(root["joint_names"]);
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (c.joint_names[i] != ExpectedJoints[i])
            throw std::runtime_error("T15 joint order mismatch");
    c.defaults = read_array<float, MotorCount>(root["default_joint_pos"]);
    c.stiffness = read_array<float, MotorCount>(root["stiffness"]);
    c.damping = read_array<float, MotorCount>(root["damping"]);
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (std::abs(c.defaults[i] - ExpectedDefaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < 12 ? 55.f : 0.f)) > 1e-5f ||
            std::abs(c.damping[i] - 2.f) > 1e-5f)
            throw std::runtime_error("T15 q/default/gain contract mismatch");
    }
    c.vx_limit = root["vx_limit"].as<float>();
    c.wz_limit = root["wz_limit"].as<float>();
    if (!std::isfinite(c.vx_limit) || c.vx_limit <= 0.f || c.vx_limit > .20f + 1e-6f ||
        !std::isfinite(c.wz_limit) || c.wz_limit <= 0.f || c.wz_limit > .12f + 1e-6f)
        throw std::runtime_error("T15 envelope outside the declared domain "
                                 "(vx <= 0.20 m/s, wz <= 0.12 rad/s)");
    // Frozen wrapper constants: every value must match the delivery
    // contract exactly; any drift is a new revision.
    expect(root, "leg_action_scale", .35f);
    expect(root, "semantic_k", 4.f);
    expect(root, "wheel_radius", .086f);
    expect(root, "wheel_speed_limit", 98.47f);
    expect(root, "command_offset", .4f);
    expect(root, "command_gain", 8.f);
    expect(root, "phase_period", .62f);
    expect(root, "zero_speed_scale", .20f);
    expect(root, "zero_speed_clip", 3.f);
    expect(root, "wheel_kp", 3.f);
    expect(root, "bound_factor", 1.17f);
    expect(root, "zero_decay", .75f);
    expect(root, "deadband", .004f);
    expect(root, "common_slew_mps2", 1.f);
    if (root["watchdog_steps"].as<int>() != 250)
        throw std::runtime_error("T15 watchdog contract mismatch");
    if (std::abs(root["gyro_filter_hz"].as<float>()) > 1e-6f)
        throw std::runtime_error("T15 gyro filter is a NEW revision (training "
                                 "contract has none); build a separate candidate");
    if (root["teacher_channel"]) {
        const auto table = root["teacher_channel"];
        if (!table.IsSequence() || table.size() != 5)
            throw std::runtime_error("T15 teacher channel table must have 5 pairs");
        const std::array<std::pair<float, float>, 5> frozen{
            {{.04f, .38f}, {.06f, .42f}, {.08f, .46f}, {.10f, .50f}, {.12f, .48f}}};
        for (std::size_t i = 0; i < frozen.size(); ++i) {
            const auto pair = table[i];
            if (!pair.IsSequence() || pair.size() != 2)
                throw std::runtime_error("T15 teacher channel pair format");
            if (std::abs(pair[0].as<float>() - frozen[i].first) > 1e-5f ||
                std::abs(pair[1].as<float>() - frozen[i].second) > 1e-5f)
                throw std::runtime_error("T15 teacher channel mismatch");
        }
    }
    return c;
}

Controller::Controller(Config config)
    : config_(std::move(config)), runner_(checked_model(config_.onnx)) {}

void Controller::arm() {
    previous_.fill(0.f);
    wheel_reference_.fill(0.f);
    was_zero_ = false;
    tick_ = 0;
    integral_ = 0.f;
    gyro_filt_ = 0.f;
    vx_target_ = 0.f;
    wz_cmd_ = 0.f;
    vx_served_ = 0.f;
    since_command_ = config_.watchdog_steps + 1;
    u_common_ = 0.f;
    last_obs_.fill(0.f);
    last_raw_.fill(0.f);
    last_effective_.fill(0.f);
    armed_ = true;
}
void Controller::stop() { arm(); armed_ = false; }

float Controller::teacher_channel_for(float magnitude) const {
    if (magnitude < 1e-9f) return 0.f;
    const auto& table = config_.teacher_channel;
    if (magnitude <= table.front().first)
        return table.front().second * magnitude / table.front().first;
    if (magnitude >= table.back().first) return table.back().second;
    for (std::size_t i = 0; i + 1 < table.size(); ++i) {
        if (magnitude >= table[i].first && magnitude <= table[i + 1].first) {
            const float t = (magnitude - table[i].first) /
                (table[i + 1].first - table[i].first);
            return table[i].second * (1.f - t) + table[i + 1].second * t;
        }
    }
    return table.back().second;
}

Targets Controller::step(const SensorState& s, const Vector3& command, float age_seconds) {
    if (!armed_) return {};
    // Envelope/staleness/finiteness gate (disarm -> publisher emergency).
    const bool invalid_command = std::abs(command[0]) > config_.vx_limit * 1.00002f ||
        command[1] != 0.f || std::abs(command[2]) > config_.wz_limit * 1.00002f;
    if (!finite(command) || invalid_command ||
        !std::isfinite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite(s.gyro) || !finite(s.body_to_world_wxyz) ||
        !finite(s.position) || !finite(s.velocity)) { stop(); return {}; }
    const auto& q = s.body_to_world_wxyz;
    const float norm2 = std::inner_product(q.begin(), q.end(), q.begin(), 0.f);
    if (norm2 < .81f || norm2 > 1.21f) { stop(); return {}; }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = q[0] * inv, x = q[1] * inv, y = q[2] * inv, z = q[3] * inv;
    // projected gravity = R^T [0,0,-1] (standing z = -1), same formula as
    // the parity-proven R4000 adapter.
    const Vector3 gravity{-2.f * (x * z - w * y), -2.f * (y * z + w * x),
                           2.f * (x * x + y * y) - 1.f};

    // ---- 65-D observation (delivered obs_builder semantics) ----
    Features obs{};
    obs[0] = (command[0] - config_.command_offset) * config_.command_gain;
    obs[1] = command[1] * config_.command_gain;
    obs[2] = command[2] * config_.command_gain;
    std::copy(s.gyro.begin(), s.gyro.end(), obs.begin() + 3);
    std::copy(gravity.begin(), gravity.end(), obs.begin() + 6);
    obs[9] = config_.command_offset;
    for (std::size_t i = 0; i < 12; ++i)
        obs[10 + i] = s.position[i] - config_.defaults[i];
    for (std::size_t i = 0; i < 4; ++i)
        obs[22 + i] = static_cast<float>(
            wrap_wheel(static_cast<double>(s.position[12 + i])));
    std::copy(s.velocity.begin(), s.velocity.end(), obs.begin() + 26);
    // obs[42:58] previous action in the 16-channel semantic expansion
    const float common_prev = std::tanh(previous_[12]);
    const float yaw_prev = std::tanh(previous_[13]);
    for (std::size_t i = 0; i < 12; ++i) obs[42 + i] = previous_[i];
    for (std::size_t i = 0; i < 4; ++i)
        obs[54 + i] = (config_.semantic_k / 16.f) * common_prev +
            (config_.semantic_k / 16.f) * yaw_prev * Side[i];
    const double phase = PhaseTwoPi * static_cast<double>(tick_++) *
        PhaseDt / PhasePeriod;
    obs[58] = static_cast<float>(std::sin(phase));
    obs[59] = static_cast<float>(std::cos(phase));
    // zero-speed wheel memory: capture on the first zero-command frame
    const bool zero = std::abs(command[0]) < 1e-9f && command[1] == 0.f &&
        std::abs(command[2]) < 1e-9f;
    if (zero && !was_zero_)
        std::copy(s.position.begin() + 12, s.position.end(), wheel_reference_.begin());
    was_zero_ = zero;
    for (std::size_t i = 0; i < 4; ++i) {
        const double delta = wrap_wheel(static_cast<double>(s.position[12 + i]) -
                                        static_cast<double>(wheel_reference_[i]));
        obs[60 + i] = zero ? static_cast<float>(std::clamp(
            delta / static_cast<double>(config_.zero_speed_scale),
            -static_cast<double>(config_.zero_speed_clip),
            static_cast<double>(config_.zero_speed_clip))) : 0.f;
    }
    obs[64] = zero ? 1.f : 0.f;
    last_obs_ = obs;

    // ---- policy forward (deployment path: ONNX) ----
    auto output = runner_.forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
        .at("action");
    if (output.size() != ActionCount || !finite(output)) { stop(); return {}; }
    last_raw_.fill(0.f);
    for (std::size_t i = 0; i < ActionCount; ++i) last_raw_[i] = output[i];

    // ---- LayeredWheelController (delivered closed-loop wheel law) ----
    // set_command: any call refreshes the watchdog; a fresh non-zero yaw
    // command re-seeds the integral at the teacher's steady channel with
    // the plant-calibrated INVERTED sign (positive u_yaw -> clockwise ->
    // negative wz).
    const bool changed = command[0] != vx_target_ || command[2] != wz_cmd_;
    since_command_ = 0;
    vx_target_ = command[0];
    wz_cmd_ = command[2];
    if (wz_cmd_ != 0.f && changed)
        integral_ = -std::copysign(teacher_channel_for(std::abs(wz_cmd_)), wz_cmd_);

    // compute (gyro_filter_hz is pinned to 0 by load_config)
    gyro_filt_ = s.gyro[2];
    ++since_command_;
    const bool expired = since_command_ >= config_.watchdog_steps;
    const bool active = wz_cmd_ != 0.f && !expired;
    const float error = wz_cmd_ - gyro_filt_;
    if (active && std::abs(error) > config_.deadband)
        integral_ += -config_.wheel_kp * StepDt * error;
    if (!active) integral_ *= config_.zero_decay;
    if (std::abs(integral_) < 1e-3f) integral_ = 0.f;
    const float bound = teacher_channel_for(std::abs(wz_cmd_)) * config_.bound_factor;
    integral_ = std::clamp(integral_, -bound, bound);
    // common channel: vx -> wheel rate through the semantic tanh
    const float vx_wanted = expired ? 0.f : vx_target_;
    vx_served_ += std::clamp(vx_wanted - vx_served_,
                             -config_.common_slew_mps2 * StepDt,
                             config_.common_slew_mps2 * StepDt);
    const float w_common = vx_served_ / config_.wheel_radius;
    const bool common_saturated = std::abs(w_common) > config_.semantic_k * .99f;
    u_common_ = common_saturated
        ? std::copysign(.99f * std::atanh(.99f), w_common)
        : std::atanh(std::clamp(w_common / config_.semantic_k, -.99f, .99f));

    // effective action: policy legs + controller wheel channels
    Action14 effective{};
    for (std::size_t i = 0; i < 12; ++i) effective[i] = output[i];
    effective[12] = u_common_;
    effective[13] = integral_;
    previous_ = effective;   // obs[42:58] remembers the EFFECTIVE action
    last_effective_ = effective;

    // ---- targets ----
    // Leg PD follows the training contract (55/2) in the default build;
    // the isolated stiff candidate (see header) sends 85/3.2 with the
    // SAME policy targets: field data showed the rear legs sink to the
    // load/kp55 equilibrium (heel drag) while the policy commands stay
    // correct, and 85/3.2 is the field-proven pairing (getup1199 rev2)
    // that halves-plus the sag without approaching torque limits.
    constexpr float leg_kp
#if defined(AS2W_T15_STIFF_CANDIDATE)
        = 85.f;
#else
        = 55.f;
#endif
    constexpr float leg_kd
#if defined(AS2W_T15_STIFF_CANDIDATE)
        = 3.2f;
#else
        = 2.f;
#endif
    Targets result;
    result.active = true;
    const float common_speed = config_.semantic_k * std::tanh(u_common_);
    const float diff_speed = config_.semantic_k * std::tanh(integral_);
    for (std::size_t i = 0; i < 12; ++i) {
        // training wrapper: NO clip, NO joint-limit clamp (PhysX enforced
        // limits in-solver; the publisher's field guards are the backstop)
        result.motors[i].q = config_.defaults[i] + config_.leg_action_scale * effective[i];
        result.motors[i].kp = leg_kp;
        result.motors[i].kd = leg_kd;
        result.action[i] = effective[i];
    }
    for (std::size_t i = 0; i < 4; ++i) {
        const float target = std::clamp(common_speed + diff_speed * Side[i],
                                        -config_.wheel_speed_limit,
                                        config_.wheel_speed_limit);
        result.motors[12 + i].dq = target;
        result.motors[12 + i].kp = 0.f;
        result.motors[12 + i].kd = 2.f;
        result.action[12 + i] = target;
    }
    return result;
}
}  // namespace as2w_t15_deploy
