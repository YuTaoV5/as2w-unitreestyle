#include "factorystand_controller.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

#include <yaml-cpp/yaml.h>

namespace as2w_factorystand_deploy {
namespace {

constexpr float StepDt = .02f;
constexpr std::array<const char*, MotorCount> ExpectedJoints{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

template <class T, std::size_t N>
std::array<T, N> read_array(const YAML::Node& n, const char* what) {
    if (!n || !n.IsSequence() || n.size() != N)
        throw std::runtime_error(std::string("factorystand YAML array length: ") + what);
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

float scalar(const YAML::Node& root, const char* key) {
    const auto node = root[key];
    if (!node || !node.IsScalar())
        throw std::runtime_error(std::string("factorystand missing ") + key);
    const float v = node.as<float>();
    if (!std::isfinite(v))
        throw std::runtime_error(std::string("factorystand invalid ") + key);
    return v;
}

}  // namespace

Config load_config(const std::filesystem::path& yaml) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(yaml.string());
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("factorystand YAML load failed: ") + e.what());
    }
    Config config;
    const auto version = root["model_version"];
    if (!version || !version.IsScalar() || version.as<std::string>().empty())
        throw std::runtime_error("factorystand missing model_version");
    config.model_version = version.as<std::string>();

    const auto names = read_array<std::string, MotorCount>(root["joint_names"], "joint_names");
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (names[i] != ExpectedJoints[i])
            throw std::runtime_error("factorystand joint_names contract mismatch");
    config.joint_names = names;

    config.defaults = read_array<float, MotorCount>(root["default_joint_pos"], "default_joint_pos");
    config.stiffness = read_array<float, MotorCount>(root["stiffness"], "stiffness");
    config.damping = read_array<float, MotorCount>(root["damping"], "damping");

    // The rise PD is fixed at the measured factory ai_stand_up values; the
    // yaml must state the same contract so a mismatched file fails loud.
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const float want_kp = i < LegJointCount ? 200.f : 0.f;
        const float want_kd = i < LegJointCount ? 4.f : .5f;
        if (std::abs(config.stiffness[i] - want_kp) > 1e-5f ||
            std::abs(config.damping[i] - want_kd) > 1e-5f)
            throw std::runtime_error(
                "factorystand gain contract mismatch (rise legs 200/4, wheels kp0/kd0.5)");
    }

    config.dt = scalar(root, "step_dt");
    if (std::abs(config.dt - StepDt) > 1e-6f)
        throw std::runtime_error("factorystand step_dt must be 0.02");

    config.vx_limit = scalar(root, "vx_limit");
    config.wz_limit = scalar(root, "wz_limit");
    if (config.vx_limit <= 0.f || config.wz_limit <= 0.f)
        throw std::runtime_error("factorystand limits must be positive");

    // Configurable final gains (the B-blend endpoint).
    config.stand_target_kp = scalar(root, "stand_target_kp");
    config.stand_target_kd = scalar(root, "stand_target_kd");
    if (!(config.stand_target_kp > 0.f && config.stand_target_kp <= 300.f))
        throw std::runtime_error("factorystand stand_target_kp must be in (0, 300]");
    if (config.stand_target_kd < 0.f || config.stand_target_kd > 10.f)
        throw std::runtime_error("factorystand stand_target_kd must be in [0, 10]");
    return config;
}

Controller::Controller(Config config) : config_(std::move(config)) {}

}  // namespace as2w_factorystand_deploy
