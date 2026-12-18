#include "getup1201_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <numeric>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_getup1201_deploy {
namespace {
constexpr float PiF = 3.14159265358979323846f;
// Leg geometry (locked official AS2-W URDF/XML snapshot, same values the
// getup1199 height estimator was validated with on 2026-11-13): hip bodies at
// (+-0.2119, +-0.06, 0) in policy order FL,FR,RL,RR, thigh offset y +0.1054
// left / -0.1054 right, both links 0.212 m, wheel radius 0.086 m.
constexpr std::array<float, 4> ThighOffsetY{.1054f, -.1054f, .1054f, -.1054f};
constexpr float LinkLength = .212f;

constexpr std::uint32_t rotr32(std::uint32_t x, int n) {
    return (x >> n) | (x << (32 - n));
}

// Minimal SHA-256 (same public-domain-style block as t15_controller.cpp) so the
// two ONNX files can be pinned by the exact hashes the delivery's
// onnx-parity.json records. Fail-closed: a mismatch throws in load_config().
class Sha256 {
public:
    explicit Sha256() { reset(); }
    void reset() {
        len_ = 0;
        buf_len_ = 0;
        std::copy(kInit.begin(), kInit.end(), state_.begin());
    }
    void update(const void* data, std::size_t n) {
        const auto* p = static_cast<const std::uint8_t*>(data);
        len_ += n;
        while (n) {
            const std::size_t take = std::min(n, std::size_t(64) - buf_len_);
            std::memcpy(buf_.data() + buf_len_, p, take);
            buf_len_ += take;
            p += take;
            n -= take;
            if (buf_len_ == 64) {
                block(buf_.data());
                buf_len_ = 0;
            }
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
            for (int i = 28; i >= 0; i -= 4) out += "0123456789abcdef"[(w >> i) & 0xf];
        }
        return out;
    }

private:
    void block(const std::uint8_t* p) {
        static const std::uint32_t K[64] = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
            0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
            0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
            0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
            0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
            0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
            0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
            0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
            0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
            0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
            0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};
        std::uint32_t w[64];
        for (int i = 0; i < 16; ++i)
            w[i] = (std::uint32_t(p[4 * i]) << 24) | (std::uint32_t(p[4 * i + 1]) << 16) |
                   (std::uint32_t(p[4 * i + 2]) << 8) | std::uint32_t(p[4 * i + 3]);
        for (int i = 16; i < 64; ++i) {
            const std::uint32_t s0 =
                rotr32(w[i - 15], 7) ^ rotr32(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 =
                rotr32(w[i - 2], 17) ^ rotr32(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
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
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        state_[0] += a;
        state_[1] += b;
        state_[2] += c;
        state_[3] += d;
        state_[4] += e;
        state_[5] += f;
        state_[6] += g;
        state_[7] += h;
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
    if (!f) throw std::runtime_error("getup1201 cannot open for hashing: " + p.string());
    Sha256 sha;
    std::array<char, 65536> chunk{};
    while (f.read(chunk.data(), chunk.size()) || f.gcount())
        sha.update(chunk.data(), std::size_t(f.gcount()));
    return sha.hex();
}

std::string checked_hash(const std::filesystem::path& p, const char* expected,
                         const char* slot) {
    const std::string got = sha256_file(p);
    if (got != expected)
        throw std::runtime_error(std::string("getup1201 ") + slot +
                                 " ONNX SHA-256 mismatch: got " + got + " expected " +
                                 expected);
    return got;
}

template <class Range> bool finite_all(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(), [](float x) { return std::isfinite(x); });
}
bool finite(float x) { return std::isfinite(x); }
float clampf(float x, float lo, float hi) { return std::clamp(x, lo, hi); }

template <class T, std::size_t N> std::array<T, N> read_array(const YAML::Node& n,
                                                             const char* key) {
    if (!n.IsSequence() || n.size() != N)
        throw std::runtime_error(std::string("getup1201 YAML array length: ") + key);
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

void checked_model(const std::filesystem::path& path, const char* slot) {
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "as2w_getup1201_contract");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(1);
    Ort::Session session(env, path.c_str(), options);
    Ort::AllocatorWithDefaultOptions allocator;
    if (session.GetInputCount() != 1 || session.GetOutputCount() != 1)
        throw std::runtime_error(std::string("getup1201 ") + slot +
                                 " expects one ONNX input and output");
    const auto input = session.GetInputNameAllocated(0, allocator);
    const auto output = session.GetOutputNameAllocated(0, allocator);
    // The TypeInfo objects must stay alive: GetTensorTypeAndShapeInfo() returns
    // an UNOWNED view of them (binding it to a temporary TypeInfo dangles and
    // makes GetShape() read garbage dimensions).
    const auto input_type = session.GetInputTypeInfo(0);
    const auto output_type = session.GetOutputTypeInfo(0);
    const auto in = input_type.GetTensorTypeAndShapeInfo();
    const auto out = output_type.GetTensorTypeAndShapeInfo();
    if (std::string(input.get()) != "obs" || std::string(output.get()) != "actions" ||
        in.GetShape() != std::vector<int64_t>{1, static_cast<int64_t>(ObsCount)} ||
        out.GetShape() != std::vector<int64_t>{1, static_cast<int64_t>(ActCount)} ||
        in.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT ||
        out.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT)
        throw std::runtime_error(std::string("getup1201 ") + slot +
                                 " ONNX tensor contract mismatch");
}

// numpy-style clip on a 12-vector.
Legs clip12(const Legs& x, const Legs& lo, const Legs& hi) {
    Legs out{};
    for (std::size_t i = 0; i < LegAxisCount; ++i) out[i] = clampf(x[i], lo[i], hi[i]);
    return out;
}
}  // namespace

Config load_config(const std::filesystem::path& path) {
    const auto root = YAML::LoadFile(path.string());
    Config c;
    const auto dir = path.parent_path();
    c.onnx_random_getup =
        std::filesystem::absolute(dir / root["policy_file_random_getup"].as<std::string>());
    c.onnx_push_retry =
        std::filesystem::absolute(dir / root["policy_file_push_retry"].as<std::string>());
    c.model_version = root["model_version"].as<std::string>();
    c.joint_names = read_array<std::string, MotorCount>(root["joint_names"], "joint_names");
    c.defaults = read_array<float, MotorCount>(root["default_joint_pos"], "default_joint_pos");
    c.stiffness = read_array<float, MotorCount>(root["stiffness"], "stiffness");
    c.damping = read_array<float, MotorCount>(root["damping"], "damping");
    c.effort_limit = read_array<float, MotorCount>(root["effort_limit_nm"], "effort_limit_nm");
    c.angle_lower = read_array<float, LegAxisCount>(root["angle_lower_rad"], "angle_lower_rad");
    c.angle_upper = read_array<float, LegAxisCount>(root["angle_upper_rad"], "angle_upper_rad");
    c.staged_crouch = read_array<float, LegAxisCount>(root["staged_crouch"], "staged_crouch");
    c.staged_final = read_array<float, LegAxisCount>(root["staged_final"], "staged_final");

    const auto opt_f = [&](const char* key, float& dst) {
        if (root[key]) dst = root[key].as<float>();
    };
    const auto opt_b = [&](const char* key, bool& dst) {
        if (root[key]) dst = root[key].as<bool>();
    };
    const auto ramp = [&](const char* key, float& a, float& b) {
        if (!root[key]) return;
        const auto n = root[key];
        if (!n.IsSequence() || n.size() != 2)
            throw std::runtime_error(std::string("getup1201 ramp length: ") + key);
        a = n[0].as<float>();
        b = n[1].as<float>();
    };
    ramp("staged_entry_ramp_s", c.entry_ramp0, c.entry_ramp1);
    ramp("staged_plant_ramp_s", c.plant_ramp0, c.plant_ramp1);
    ramp("staged_extend_ramp_s", c.extend_ramp0, c.extend_ramp1);
    opt_f("effort_fraction", c.effort_fraction);
    opt_f("action_scale", c.action_scale);
    opt_f("action_clip", c.action_clip);
    opt_f("staged_authority", c.staged_authority);
    opt_f("righting_up_full", c.righting_up_full);
    opt_f("righting_up_span", c.righting_up_span);
    opt_f("stable_height", c.stable_height);
    opt_f("stable_speed", c.stable_speed);
    opt_f("stable_spin", c.stable_spin);
    opt_f("latch_quiet_s", c.latch_quiet_s);
    opt_f("latch_min_height", c.latch_min_height);
    opt_f("blend_tau_s", c.blend_tau_s);
    opt_f("integral_min_height", c.integral_min_height);
    opt_f("integral_decay", c.integral_decay);
    opt_f("integral_gain", c.integral_gain);
    opt_f("integral_clip", c.integral_clip);
    opt_f("command_margin", c.command_margin);
    opt_f("safe_torque_frac", c.safe_torque_frac);
    opt_f("safe_vel_max", c.safe_vel_max);
    opt_f("safe_kd", c.safe_kd);
    opt_f("wheel_hold_kp", c.wheel_hold_kp);
    opt_f("wheel_hold_kd", c.wheel_hold_kd);
    opt_b("wheel_position_hold", c.wheel_position_hold);
    opt_f("entry_min_up_z", c.entry_min_up_z);
    opt_f("entry_max_height_est", c.entry_max_height_est);
    opt_f("entry_wheel_quiet_dq", c.entry_wheel_quiet_dq);
    opt_f("getup_cap_s", c.getup_cap_s);
    opt_f("preopen_seconds", c.preopen_seconds);
    opt_f("preopen_hold_s", c.preopen_hold_s);
    opt_f("preopen_calf", c.preopen_calf);
    opt_f("preopen_hip", c.preopen_hip);
    opt_f("preopen_thigh_fold", c.preopen_thigh_fold);
    opt_f("preopen_hip_target", c.preopen_hip_target);
    opt_f("preopen_calf_fold", c.preopen_calf_fold);
    opt_f("preopen_kp", c.preopen_kp);
    opt_f("preopen_kd", c.preopen_kd);
    opt_f("preopen_converge_rad", c.preopen_converge_rad);
    opt_f("preopen_hip_converge_rad", c.preopen_hip_converge_rad);
    opt_f("preopen_converge_dq", c.preopen_converge_dq);
    opt_f("preopen_converge_s", c.preopen_converge_s);
    opt_f("takeover_ramp_s", c.takeover_ramp_s);
    opt_f("takeover_step_rad", c.takeover_step_rad);
    if (root["guard_warn_frames"])
        c.guard_warn_frames = root["guard_warn_frames"].as<int>();
    opt_b("enable_retry", c.enable_retry);
    opt_f("retry_up_drop", c.retry_up_drop);
    opt_f("retry_up_drop_window", c.retry_up_drop_window);
    opt_f("retry_ang_vel", c.retry_ang_vel);
    opt_f("retry_height_lo", c.retry_height_lo);
    opt_f("retry_height_hi", c.retry_height_hi);
    opt_f("abort_height", c.abort_height);
    opt_f("abort_up", c.abort_up);
    opt_f("abort_overturn_s", c.abort_overturn_s);
    opt_f("height_abort_min_up", c.height_abort_min_up);

    // ---- hard contract checks (a mismatch here is a different policy) -------
    if (c.model_version != "getup1201-fallrecovery-dual-v12")
        throw std::runtime_error("getup1201 model_version mismatch "
                                 "(expected getup1201-fallrecovery-dual-v12)");
    if (root["observation_size"].as<int>() != static_cast<int>(ObsCount) ||
        root["action_size"].as<int>() != static_cast<int>(ActCount) ||
        std::abs(root["step_dt"].as<float>() - StepDt) > 1e-9f)
        throw std::runtime_error("getup1201 obs/act/dt contract mismatch");
    if (!finite_all(c.defaults) || !finite_all(c.stiffness) || !finite_all(c.damping) ||
        !finite_all(c.effort_limit) || !finite_all(c.angle_lower) ||
        !finite_all(c.angle_upper) || !finite_all(c.staged_crouch) ||
        !finite_all(c.staged_final))
        throw std::runtime_error("getup1201 non-finite contract value");
    if (std::abs(c.action_scale - ActionScale) > 1e-6f ||
        std::abs(c.action_clip - ActionClip) > 1e-6f)
        throw std::runtime_error("getup1201 action scale/clip mismatch");
    if (std::abs(c.staged_authority - .42f) > 1e-6f ||
        std::abs(c.righting_up_full - .82f) > 1e-6f ||
        std::abs(c.righting_up_span - .35f) > 1e-6f ||
        std::abs(c.stable_height - .27f) > 1e-6f ||
        std::abs(c.stable_speed - .08f) > 1e-6f ||
        std::abs(c.stable_spin - .18f) > 1e-6f ||
        std::abs(c.latch_quiet_s - .45f) > 1e-6f ||
        std::abs(c.latch_min_height - .25f) > 1e-6f ||
        std::abs(c.blend_tau_s - .85f) > 1e-6f ||
        std::abs(c.integral_min_height - .25f) > 1e-6f ||
        std::abs(c.integral_decay - .04f) > 1e-6f ||
        std::abs(c.integral_gain - 1.10f) > 1e-6f ||
        std::abs(c.integral_clip - .34f) > 1e-6f ||
        std::abs(c.command_margin - .06f) > 1e-6f ||
        std::abs(c.safe_torque_frac - .5f) > 1e-6f ||
        std::abs(c.safe_vel_max - 12.f) > 1e-6f ||
        std::abs(c.entry_ramp0 - .22f) > 1e-6f ||
        std::abs(c.entry_ramp1 - .50f) > 1e-6f ||
        std::abs(c.plant_ramp0 - .22f) > 1e-6f ||
        std::abs(c.plant_ramp1 - 1.10f) > 1e-6f ||
        std::abs(c.extend_ramp0 - 1.45f) > 1e-6f ||
        std::abs(c.extend_ramp1 - 1.20f) > 1e-6f ||
        std::abs(c.getup_cap_s - 12.f) > 1e-6f)
        throw std::runtime_error("getup1201 action-chain constant mismatch");
    if (std::abs(c.effort_fraction - .9f) > 1e-6f || c.safe_kd <= 0.f ||
        c.safe_kd > 10.f || c.abort_height <= 0.f || c.abort_overturn_s <= 0.f ||
        c.wheel_hold_kd < 0.f || c.wheel_hold_kp < 0.f ||
        c.guard_warn_frames < 1 || c.guard_warn_frames > 50 ||
        c.preopen_thigh_fold < .5f || c.preopen_thigh_fold > 2.5f ||
        c.preopen_hip_target < .05f || c.preopen_hip_target > .30f ||
        c.preopen_calf_fold < -2.60f || c.preopen_calf_fold > -1.80f ||
        c.preopen_kp < 50.f || c.preopen_kp > 250.f ||
        c.preopen_kd < 1.f || c.preopen_kd > 10.f ||
        c.preopen_converge_rad <= 0.f || c.preopen_converge_dq <= 0.f ||
        c.preopen_hip_converge_rad <= 0.f || c.preopen_hip_converge_rad > .30f ||
        c.takeover_step_rad <= 0.f || c.takeover_ramp_s <= 0.f)
        throw std::runtime_error("getup1201 deployment constant out of range");
    // v1.2 chain: hip term == the official toe-in +-0.15 in BOTH the crouch
    // anchor and the post-extend hold; every other joint's final term is 0.
    {
        static const float kHip[4] = {-.15f, .15f, -.15f, .15f};
        for (std::size_t i = 0; i < 4; ++i)
            if (std::abs(c.staged_crouch[i] - kHip[i]) > 1e-6f ||
                std::abs(c.staged_final[i] - kHip[i]) > 1e-6f)
                throw std::runtime_error("getup1201 v1.2 hip015 anchor mismatch");
        for (std::size_t i = 4; i < LegAxisCount; ++i)
            if (std::abs(c.staged_final[i]) > 1e-6f)
                throw std::runtime_error("getup1201 staged_final non-hip term != 0");
        if (std::abs(c.staged_crouch[4] - .46f) > 1e-6f ||
            std::abs(c.staged_crouch[8] + .72f) > 1e-6f)
            throw std::runtime_error("getup1201 staged_crouch thigh/calf mismatch");
    }
    // The wheel pair must be one of the two documented sets: the field damping
    // recipe (default) or the delivered 25/4 position hold (explicit opt-in).
    const bool damping_pair = !c.wheel_position_hold &&
        std::abs(c.wheel_hold_kp - WheelDampKp) < 1e-6f &&
        std::abs(c.wheel_hold_kd - WheelDampKd) < 1e-6f;
    const bool contract_pair = c.wheel_position_hold &&
        std::abs(c.wheel_hold_kp - WheelContractKp) < 1e-6f &&
        std::abs(c.wheel_hold_kd - WheelContractKd) < 1e-6f;
    if (!damping_pair && !contract_pair)
        throw std::runtime_error("getup1201 wheel hold pair mismatch "
                                 "(expected 0/2 damping or 25/4 position hold)");
    for (std::size_t i = 0; i < MotorCount; ++i) {
        // stiffness/damping are the DELIVERED Isaacs actuator table (legs
        // 85/3.2, wheels 25/4); the wheel pair actually published is chosen by
        // wheel_hold_* above (field recipe 0/2 by default).
        if (c.joint_names[i].empty() ||
            std::abs(c.defaults[i] - Defaults[i]) > 1e-5f ||
            std::abs(c.stiffness[i] - (i < LegAxisCount ? LegKp : WheelContractKp)) > 1e-5f ||
            std::abs(c.damping[i] - (i < LegAxisCount ? LegKd : WheelContractKd)) > 1e-5f)
            throw std::runtime_error("getup1201 q/default/gain contract mismatch");
    }
    // Delivered angle table (gains_table.json): these ARE the 0.90 URDF
    // envelope the training clipped against.
    if (std::abs(c.angle_lower[0] + .7065f) > 1e-6f ||
        std::abs(c.angle_upper[0] - .7065f) > 1e-6f ||
        std::abs(c.angle_lower[4] + 1.72f) > 1e-6f ||
        std::abs(c.angle_upper[4] - 3.2228f) > 1e-4f ||
        std::abs(c.angle_lower[6] + 1.09f) > 1e-6f ||
        std::abs(c.angle_upper[6] - 3.851f) > 1e-4f ||
        std::abs(c.angle_lower[8] + 2.65093f) > 1e-4f ||
        std::abs(c.angle_upper[8] + .89197f) > 1e-4f)
        throw std::runtime_error("getup1201 angle table mismatch");
    // Effort guard = effort_fraction * URDF, and the legs the chain budgets
    // against must be exactly hip 54 / thigh 54 / calf 81 Nm.
    const auto guard = [&](std::size_t i) { return c.effort_limit[i] * c.effort_fraction; };
    if (std::abs(guard(0) - 54.f) > 1e-3f || std::abs(guard(4) - 54.f) > 1e-3f ||
        std::abs(guard(8) - 81.f) > 1e-3f)
        throw std::runtime_error("getup1201 effort guard mismatch");

    // Fail-closed model identity: the two ONNX files are pinned to the exact
    // SHA-256 values the delivery's onnx-parity.json records. A swapped or
    // half-copied model can never load.
    checked_hash(c.onnx_random_getup, kOnnxShaRandomGetup, "random_getup");
    checked_hash(c.onnx_push_retry, kOnnxShaPushRetry, "push_retry");
    checked_model(c.onnx_random_getup, "random_getup");
    checked_model(c.onnx_push_retry, "push_retry");
    return c;
}

bool in_envelope(const Legs& q, const Config& config) {
    for (std::size_t i = 0; i < LegAxisCount; ++i) {
        if (q[i] < config.angle_lower[i] + config.command_margin ||
            q[i] > config.angle_upper[i] - config.command_margin)
            return false;
    }
    return true;
}

float Controller::height_estimate(const Legs& q) {
    // Wheel axle z in the base frame per leg; the body height is
    // wheel radius - axle z. Taking the minimum over the four legs is the
    // conservative bound (a leg lifted off the ground reports a larger value).
    float zmin = 1e9f;
    for (std::size_t k = 0; k < 4; ++k) {
        const float h = q[k], t = q[4 + k], c = q[8 + k];
        const float z = ThighOffsetY[k] * std::sin(h) +
                        (-LinkLength * std::cos(t) - LinkLength * std::cos(t + c)) *
                            std::cos(h);
        zmin = std::min(zmin, z);
    }
    return WheelRadius - zmin;
}

Controller::Controller(Config config)
    : config_(std::move(config)),
      random_getup_(config_.onnx_random_getup.string()),
      push_retry_(config_.onnx_push_retry.string()) {}

void Controller::arm() {
    initial_norm_.fill(0.f);
    previous_.fill(0.f);
    last_raw_.fill(0.f);
    last_output_.fill(0.f);
    bias_.fill(0.f);
    last_command_.fill(0.f);
    wheel_reference_.fill(0.f);
    last_obs_.fill(0.f);
    policy_frames_ = steady_frames_ = latch_frames_ = 0;
    blend_ = 0.f;
    entry_ = plant_ = extend_ = 0.f;
    guard_warn_active_ = false;
    guard_warn_joint_ = guard_warn_last_joint_ = -1;
    guard_warn_value_ = 0.f;
    guard_warn_run_ = 0;
    last_up_ = 1.f;
    last_height_ = 0.f;
    retry_switched_ = false;
    stage_ = Stage::Rise;
    slot_ = Slot::RandomGetup;
    abort_reason_ = "";
    up_hist_count_ = up_hist_head_ = 0;
    up_hist_.fill(0.f);
    low_up_since_ = -1.f;
    armed_ = true;
    initialized_ = false;
}
void Controller::stop() { armed_ = false; }

void Controller::reset(const Legs& q_enter) {
    for (std::size_t i = 0; i < LegAxisCount; ++i)
        initial_norm_[i] = (q_enter[i] - Defaults[i]) / config_.action_scale;
    initialized_ = true;
}

TaskSignals Controller::estimate(const SensorState& s) const {
    TaskSignals out;
    const auto& qw = s.body_to_world_wxyz;
    float norm2 = std::inner_product(qw.begin(), qw.end(), qw.begin(), 0.f);
    const float inv = norm2 > 1e-6f ? 1.f / std::sqrt(norm2) : 1.f;
    const float x = qw[1] * inv, y = qw[2] * inv;
    out.up = 1.f - 2.f * (x * x + y * y);
    Legs legs{};
    for (std::size_t i = 0; i < LegAxisCount; ++i) legs[i] = s.position[i];
    out.height = height_estimate(legs);
    float max_wheel_dq = 0.f;
    for (std::size_t i = LegAxisCount; i < MotorCount; ++i)
        max_wheel_dq = std::max(max_wheel_dq, std::abs(s.velocity[i]));
    out.wheels_loaded = max_wheel_dq < config_.entry_wheel_quiet_dq;
    out.speed = WheelRadius * max_wheel_dq;
    out.spin = std::sqrt(s.gyro[0] * s.gyro[0] + s.gyro[1] * s.gyro[1] +
                         s.gyro[2] * s.gyro[2]);
    return out;
}

Targets Controller::step(const SensorState& sensors, float age_seconds) {
    return step(sensors, estimate(sensors), age_seconds);
}

Targets Controller::step(const SensorState& sensors, const Vector3& command,
                         float age_seconds) {
    if (command[0] != 0.f || command[1] != 0.f || command[2] != 0.f) {
        stop();
        return {};
    }
    return step(sensors, age_seconds);
}

Targets Controller::step(const SensorState& sensors, const TaskSignals& signals,
                         float age_seconds) {
    if (!armed_) return {};
    // Sensor watchdog: the caller measures the gap since the frame arrived.
    if (!finite(age_seconds) || age_seconds < 0.f || age_seconds > .05f ||
        !finite_all(sensors.gyro) || !finite_all(sensors.body_to_world_wxyz) ||
        !finite_all(sensors.position) || !finite_all(sensors.velocity)) {
        stop();
        return {};
    }
    if (stage_ == Stage::Handoff) {
        // The delivered FSM stops stepping at HANDOFF; the publisher switches
        // to its frozen hold in this same tick.
        return {};
    }
    if (stage_ == Stage::Abort) return {};
    if (stage_ == Stage::Idle) return {};

    const auto& qw = sensors.body_to_world_wxyz;
    const float norm2 = std::inner_product(qw.begin(), qw.end(), qw.begin(), 0.f);
    if (norm2 < .81f || norm2 > 1.21f) {
        stop();
        return {};
    }
    const float inv = 1.f / std::sqrt(norm2);
    const float w = qw[0] * inv, x = qw[1] * inv, y = qw[2] * inv, z = qw[3] * inv;

    Legs q{}, dq{};
    for (std::size_t i = 0; i < LegAxisCount; ++i) {
        q[i] = sensors.position[i];
        dq[i] = sensors.velocity[i];
    }
    if (!initialized_) {
        reset(q);
        for (std::size_t i = 0; i < 4; ++i)
            wheel_reference_[i] = sensors.position[LegAxisCount + i];
        last_up_ = signals.up;
        last_height_ = signals.height;
    }

    // ---- observation (42) ---------------------------------------------------
    Features obs{};
    for (std::size_t i = 0; i < 3; ++i) obs[i] = sensors.gyro[i];
    if (sensors.has_gravity_b_override) {
        for (std::size_t i = 0; i < 3; ++i) obs[3 + i] = sensors.gravity_b_override[i];
    } else {
        // projected_gravity = R^T [0,0,-1] = -third ROW of the body->world
        // rotation (NOT the third column; they differ once yaw != 0).
        obs[3] = -2.f * (x * z - w * y);
        obs[4] = -2.f * (y * z + w * x);
        obs[5] = 2.f * (x * x + y * y) - 1.f;
    }
    const float up = -obs[5];
    for (std::size_t i = 0; i < LegAxisCount; ++i) {
        obs[6 + i] = q[i] - Defaults[i];
        obs[18 + i] = dq[i];
        obs[30 + i] = previous_[i];
    }
    last_obs_ = obs;
    last_up_ = up;
    last_height_ = signals.height;

    // ---- policy (random_getup; push_retry only after the switch) -----------
    auto run = [&](isaaclab::OrtRunner& runner) {
        auto output =
            runner.forward({{"obs", std::vector<float>(obs.begin(), obs.end())}})
                .at("actions");
        if (output.size() != ActCount || !finite_all(output)) return false;
        for (std::size_t i = 0; i < ActCount; ++i)
            last_raw_[i] = clampf(output[i], -config_.action_clip, config_.action_clip);
        return true;
    };
    if (!run(slot_ == Slot::RandomGetup ? random_getup_ : push_retry_)) {
        stop();
        return {};
    }
    // The reference FSM calls the policy first and, when the disturbance
    // detector fires on this tick, calls the retry policy on the SAME obs.
    if (config_.enable_retry && !retry_switched_ && stage_ == Stage::Rise) {
        const int keep = std::max(1, int(std::lround(config_.retry_up_drop_window / StepDt)));
        up_hist_[up_hist_head_] = up;
        up_hist_head_ = (up_hist_head_ + 1) % int(up_hist_.size());
        if (up_hist_count_ < int(up_hist_.size())) ++up_hist_count_;
        bool dropped = false;
        if (up_hist_count_ >= keep) {
            const int oldest =
                (up_hist_head_ - keep + int(up_hist_.size())) % int(up_hist_.size());
            dropped = (up_hist_[oldest] - up) >= config_.retry_up_drop;
        }
        const float spin_xy = std::sqrt(sensors.gyro[0] * sensors.gyro[0] +
                                        sensors.gyro[1] * sensors.gyro[1]);
        const bool in_window = signals.height >= config_.retry_height_lo &&
                               signals.height <= config_.retry_height_hi;
        if (in_window && (dropped || spin_xy > config_.retry_ang_vel)) {
            slot_ = Slot::PushRetry;
            retry_switched_ = true;
            if (!run(push_retry_)) {
                stop();
                return {};
            }
        }
    }

    // ---- action chain (docs/action_contract.md, step by step) --------------
    const float age = float(policy_frames_) * StepDt;
    const float entry = clampf((age - config_.entry_ramp0) / config_.entry_ramp1, 0.f, 1.f);
    const float plant = clampf((age - config_.plant_ramp0) / config_.plant_ramp1, 0.f, 1.f);
    const float extend = clampf((age - config_.extend_ramp0) / config_.extend_ramp1, 0.f, 1.f);
    entry_ = entry;
    plant_ = plant;
    extend_ = extend;
    Legs target{};
    for (std::size_t i = 0; i < LegAxisCount; ++i) {
        // v1.2 staged_target (runtime/action.py hip015 branch):
        //   prior = initial + plant*(crouch - initial)
        //   target = prior*(1 - extend) + final*extend + 0.42*entry*raw
        // v1.1 folded the "*(1-extend)" into prior and had no final term,
        // because its hip target was 0 == the default pose. Both crouch and
        // final carry the official toe-in +-0.15 on the hip now.
        const float crouch = config_.staged_crouch[i] / config_.action_scale;
        const float final_t = config_.staged_final[i] / config_.action_scale;
        const float prior = initial_norm_[i] + plant * (crouch - initial_norm_[i]);
        target[i] = prior * (1.f - extend) + final_t * extend +
                    config_.staged_authority * entry * last_raw_[i];
    }
    // righting blend
    {
        const float w_right = clampf((config_.righting_up_full - up) /
                                         config_.righting_up_span,
                                     0.f, 1.f);
        for (std::size_t i = 0; i < LegAxisCount; ++i) {
            const float relative = (q[i] - Defaults[i]) / config_.action_scale +
                                   clampf(last_raw_[i], -1.f, 1.f) * config_.righting_delta;
            target[i] = target[i] + w_right * (relative - target[i]);
        }
    }
    // stable -> steady -> frames/blend
    last_staged_ = target;
    const bool stable = signals.height > config_.stable_height && up > .95f &&
                        signals.wheels_loaded && signals.speed < config_.stable_speed &&
                        signals.spin < config_.stable_spin;
    steady_frames_ = stable ? steady_frames_ + 1 : 0;
    {
        const bool begin = float(steady_frames_) * StepDt >= config_.latch_quiet_s;
        const bool viable = signals.height > config_.latch_min_height && up > .90f;
        latch_frames_ = (viable && (begin || latch_frames_ > 0)) ? latch_frames_ + 1 : 0;
        blend_ = clampf(float(latch_frames_) * StepDt / config_.blend_tau_s, 0.f, 1.f);
    }
    // stand integral
    {
        const bool enabled = blend_ >= .80f && up > .93f &&
                             signals.height > config_.integral_min_height;
        for (std::size_t i = 0; i < LegAxisCount; ++i) {
            if (enabled) {
                bias_[i] = clampf((1.f - config_.integral_decay * StepDt) * bias_[i] -
                                      config_.integral_gain * StepDt * (q[i] - Defaults[i]),
                                  -config_.integral_clip, config_.integral_clip);
            } else {
                bias_[i] = 0.f;
            }
        }
    }
    Action wrapped{};
    for (std::size_t i = 0; i < LegAxisCount; ++i)
        wrapped[i] = target[i] * (1.f - blend_) + blend_ * bias_[i] / config_.action_scale;
    last_output_ = wrapped;
    previous_ = wrapped;

    // angle clip (lo + margin, hi - margin), then the command-safety layer
    Legs command{};
    Legs lo{}, hi{};
    for (std::size_t i = 0; i < LegAxisCount; ++i) {
        lo[i] = config_.angle_lower[i] + config_.command_margin;
        hi[i] = config_.angle_upper[i] - config_.command_margin;
        command[i] = Defaults[i] + config_.action_scale * wrapped[i];
    }
    command = clip12(command, lo, hi);
    if (config_.safe_torque_frac > 0.f) {
        for (std::size_t i = 0; i < LegAxisCount; ++i) {
            float budget = config_.safe_torque_frac * config_.effort_limit[i] *
                           config_.effort_fraction;
            budget -= std::abs(config_.safe_kd) * std::abs(dq[i]);
            const float allow = std::max(budget, 0.f) / std::max(LegKp, 1e-6f);
            command[i] = clampf(command[i], q[i] - allow, q[i] + allow);
        }
    }
    if (config_.safe_vel_max > 0.f && policy_frames_ > 0) {
        const float step = config_.safe_vel_max * StepDt;
        for (std::size_t i = 0; i < LegAxisCount; ++i)
            command[i] = clampf(command[i], last_command_[i] - step, last_command_[i] + step);
    }
    command = clip12(command, lo, hi);
    last_command_ = command;

    // ---- state advancement (fsm.py order: transitions, then abort) ---------
    ++policy_frames_;
    if (blend_ >= 1.f && stage_ == Stage::Rise) stage_ = Stage::StandHold;
    if (stage_ == Stage::StandHold && blend_ >= 1.f &&
        float(latch_frames_) * StepDt >= config_.blend_tau_s)
        stage_ = Stage::Handoff;
    {
        // abort (docs/entry_exit.md §5), with the two-level joint guard (note 5)
        const char* reason = nullptr;
        int worst_joint = -1;
        float worst_value = 0.f;
        bool outside_envelope = false;
        for (std::size_t i = 0; i < LegAxisCount; ++i) {
            if (q[i] < UrdfLower[i] || q[i] > UrdfUpper[i]) {
                reason = "joint_angle_beyond_urdf";
                worst_joint = static_cast<int>(i);
                worst_value = q[i];
                break;
            }
            if (q[i] < config_.angle_lower[i] || q[i] > config_.angle_upper[i]) {
                outside_envelope = true;
                if (worst_joint < 0) {
                    worst_joint = static_cast<int>(i);
                    worst_value = q[i];
                }
            }
        }
        guard_warn_active_ = outside_envelope || reason != nullptr;
        guard_warn_joint_ = worst_joint;
        guard_warn_value_ = worst_value;
        if (!reason && outside_envelope) {
            // A single sample just past the 0.90 line is only a WARN; it has to
            // persist on the SAME joint for guard_warn_frames consecutive
            // frames to become the delivered hard abort.
            guard_warn_run_ = (worst_joint == guard_warn_last_joint_) ? guard_warn_run_ + 1 : 1;
            if (guard_warn_run_ >= config_.guard_warn_frames)
                reason = "joint_angle_outside_guard";
        } else if (!outside_envelope) {
            guard_warn_run_ = 0;
        }
        guard_warn_last_joint_ = worst_joint;
        if (!reason && signals.height < config_.abort_height &&
            up > config_.height_abort_min_up)
            reason = "height_below_0.10m";
        if (!reason && up < config_.abort_up) {
            if (low_up_since_ < 0.f) low_up_since_ = age;
            if (age - low_up_since_ >= config_.abort_overturn_s)
                reason = "overturned_over_3s";
        } else if (up >= config_.abort_up) {
            low_up_since_ = -1.f;
        }
        if (!reason && age > config_.getup_cap_s) reason = "episode_timeout_12s";
        if (reason) {
            // The delivered contract's abort action is "stop commanding the
            // get-up and go to damping" (kp=0, kd held == EmergencyDamping in
            // the publisher). An abort always wins over a same-tick handoff.
            stage_ = Stage::Abort;
            abort_reason_ = reason;
            return {};
        }
    }

    Targets result;
    result.active = true;
    result.action = wrapped;
    for (std::size_t i = 0; i < LegAxisCount; ++i)
        result.motors[i] = {command[i], 0.f, LegKp, LegKd};
    if (config_.wheel_position_hold) {
        for (std::size_t i = 0; i < 4; ++i)
            result.motors[LegAxisCount + i] = {wheel_reference_[i], 0.f,
                                          config_.wheel_hold_kp, config_.wheel_hold_kd};
    } else {
        for (std::size_t i = 0; i < 4; ++i)
            result.motors[LegAxisCount + i] = {0.f, 0.f, config_.wheel_hold_kp,
                                          config_.wheel_hold_kd};
    }
    return result;
}

}  // namespace as2w_getup1201_deploy
