// AS2-W candidate-C control layer -- contract constants (C++ port).
//
// Mirrors runtime/s2s_common.py exactly. 57 obs / 16 act, 50 Hz, legs 55/2,
// wheels 0/2. Joint order is the CONTRACT order [FL,FR,RL,RR]x[hip,thigh,calf,
// wheel] (by joint type), NOT the per-leg interleaved MuJoCo order.
#pragma once

#include <array>
#include <cstddef>

namespace as2w_hs {

inline constexpr std::size_t kMotorCount = 16;
inline constexpr std::size_t kLegCount = 12;
inline constexpr std::size_t kObsSize = 57;

inline constexpr std::array<const char*, 16> kJointNames = {
    "FL_hip", "FL_thigh", "FL_calf", "FL_foot",
    "FR_hip", "FR_thigh", "FR_calf", "FR_foot",
    "RL_hip", "RL_thigh", "RL_calf", "RL_foot",
    "RR_hip", "RR_thigh", "RR_calf", "RR_foot"};

// The 12 leg joints (the tape records q_tgt_* only for these, no feet).
inline constexpr std::array<const char*, 12> kLegNames12 = {
    "FL_hip", "FL_thigh", "FL_calf", "FR_hip", "FR_thigh", "FR_calf",
    "RL_hip", "RL_thigh", "RL_calf", "RR_hip", "RR_thigh", "RR_calf"};

// Isaac robot.data.default_joint_pos (official pigeon-toed stance), 12 legs + 4 wheels.
inline constexpr std::array<double, 16> kDefaultQ16 = {
    -0.15, 0.60, -1.20, 0.0,
     0.15, 0.60, -1.20, 0.0,
    -0.15, 0.60, -1.20, 0.0,
     0.15, 0.60, -1.20, 0.0};

inline constexpr std::array<double, 12> kDefaultQ12 = {
    -0.15, 0.60, -1.20,
     0.15, 0.60, -1.20,
    -0.15, 0.60, -1.20,
     0.15, 0.60, -1.20};

// hip 0.125, thigh/calf 0.25
inline constexpr std::array<double, 12> kActScale = {
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25,
    0.125, 0.25, 0.25};

inline constexpr double kWheelActScale = 5.0;   // raw wheel action -> rad/s
inline constexpr double kActionTargetClip = 100.0;  // config value, == no clip

inline constexpr double kLegKp = 55.0, kLegKd = 2.0;
inline constexpr double kWheelKp = 0.0, kWheelKd = 2.0;
inline constexpr double kEffortHip = 60.0, kEffortThigh = 60.0, kEffortCalf = 90.0;
inline constexpr double kEffortWheel = 15.0;
inline constexpr double kPolicyDt = 0.02;       // 50 Hz

struct DecodedTargets {
    std::array<double, 12> q{};    // leg position targets (contract order)
    std::array<double, 4> dq{};    // wheel velocity targets (FL,FR,RL,RR)
};

// Exactly the training-side decode: target = default + raw*scale, clamp +-100.
inline DecodedTargets decode_action(const std::array<double, 16>& raw) {
    DecodedTargets out{};
    for (std::size_t i = 0; i < 12; ++i) {
        double q = kDefaultQ12[i] + raw[i] * kActScale[i];
        if (q < -kActionTargetClip) q = -kActionTargetClip;
        if (q > kActionTargetClip) q = kActionTargetClip;
        out.q[i] = q;
    }
    for (std::size_t j = 0; j < 4; ++j) {
        double dq = raw[12 + j] * kWheelActScale;
        if (dq < -kActionTargetClip) dq = -kActionTargetClip;
        if (dq > kActionTargetClip) dq = kActionTargetClip;
        out.dq[j] = dq;
    }
    return out;
}

}  // namespace as2w_hs
