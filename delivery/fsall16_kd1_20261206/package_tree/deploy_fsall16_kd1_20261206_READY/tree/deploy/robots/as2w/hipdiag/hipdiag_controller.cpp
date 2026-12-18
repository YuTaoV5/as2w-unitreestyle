#include "hipdiag_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace as2w_hipdiag_deploy {
namespace {

constexpr float StepDt = .02f;

// Expected joint order / default pose / gains: the SAME contract order as
// every other AS2-W policy in this project (part-major; hips are indices
// 0..3), the T2 training stand pose, and the audited 55/2 leg PD.
constexpr std::array<const char*, MotorCount> ExpectedJoints{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};
constexpr Motors ExpectedDefaults{0, 0, 0, 0, .8f, .8f, .8f, .8f,
                                   -1.6f, -1.6f, -1.6f, -1.6f, 0, 0, 0, 0};

template <class Range> bool finite(const Range& xs) {
    return std::all_of(xs.begin(), xs.end(),
                       [](float x) { return std::isfinite(x); });
}

template <class T, std::size_t N>
std::array<T, N> read_array(const YAML::Node& n, const char* what) {
    if (!n || !n.IsSequence() || n.size() != N)
        throw std::runtime_error(std::string("hipdiag YAML array length: ") + what);
    std::array<T, N> out{};
    for (std::size_t i = 0; i < N; ++i) out[i] = n[i].as<T>();
    return out;
}

float expect(const YAML::Node& root, const char* key, float value) {
    const auto node = root[key];
    if (!node || !node.IsScalar())
        throw std::runtime_error(std::string("hipdiag missing ") + key);
    const float got = node.as<float>();
    if (!std::isfinite(got) || std::abs(got - value) > 1e-5f)
        throw std::runtime_error(std::string("hipdiag contract mismatch: ") + key);
    return got;
}

[[noreturn]] void plan_reject(const std::string& reason) {
    throw std::runtime_error("hipdiag sweep plan rejected: " + reason);
}

}  // namespace

Config load_config(const std::filesystem::path& yaml) {
    YAML::Node root;
    try {
        root = YAML::LoadFile(yaml.string());
    } catch (const std::exception& e) {
        throw std::runtime_error(std::string("hipdiag YAML load failed: ") + e.what());
    }
    Config config;
    auto version = root["model_version"];
    if (!version || !version.IsScalar() || version.as<std::string>().empty())
        throw std::runtime_error("hipdiag missing model_version");
    config.model_version = version.as<std::string>();

    const auto names =
        read_array<std::string, MotorCount>(root["joint_names"], "joint_names");
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (names[i] != ExpectedJoints[i])
            throw std::runtime_error("hipdiag joint_names contract mismatch");
    config.joint_names = names;

    config.defaults =
        read_array<float, MotorCount>(root["default_joint_pos"], "default_joint_pos");
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (std::abs(config.defaults[i] - ExpectedDefaults[i]) > 1e-5f)
            throw std::runtime_error("hipdiag default_joint_pos contract mismatch (T2)");

    config.stiffness = read_array<float, MotorCount>(root["stiffness"], "stiffness");
    config.damping = read_array<float, MotorCount>(root["damping"], "damping");
    // Gain contract: legs follow the build's audited PD pairing, wheels are
    // always velocity-mode 0:2 (P55 build 55/2, models/hipdiag/deploy.yaml;
    // P85D build 85/3.2, models/hipdiag/deploy-p85d.yaml — the only
    // high-gain pairing with field precedent on this robot). Loading the
    // wrong yaml for this binary fails here, before any session starts.
#if defined(AS2W_HIPDIAG_P85D)
    constexpr float want_leg_kp = 85.f, want_leg_kd = 3.2f;
    constexpr const char* gain_contract = "legs 85/3.2, wheels kp0/kd2";
#else
    constexpr float want_leg_kp = 55.f, want_leg_kd = 2.f;
    constexpr const char* gain_contract = "legs 55/2, wheels kp0/kd2";
#endif
    for (std::size_t i = 0; i < MotorCount; ++i) {
        const float want_kp = i < LegJointCount ? want_leg_kp : 0.f;
        const float want_kd = i < LegJointCount ? want_leg_kd : 2.f;
        if (std::abs(config.stiffness[i] - want_kp) > 1e-5f ||
            std::abs(config.damping[i] - want_kd) > 1e-5f)
            throw std::runtime_error(std::string(
                "hipdiag gain contract mismatch (") + gain_contract + ")");
    }

    expect(root, "step_dt", StepDt);
    for (const char* key : {"vx_limit", "wz_limit"}) {
        const auto node = root[key];
        if (!node || !node.IsScalar() || !std::isfinite(node.as<float>()) ||
            node.as<float>() <= 0.f)
            throw std::runtime_error(std::string("hipdiag invalid ") + key);
    }
    config.vx_limit = root["vx_limit"].as<float>();
    config.wz_limit = root["wz_limit"].as<float>();

    // Frozen sweep contract. max_amplitude is the CAP: 0.01 and 0.02 plans
    // both load; 0.04 (or anything above the cap) can never pass the plan
    // audit. Any value change here is a new revision (header comment).
    const auto sweep = root["sweep"];
    if (!sweep || !sweep.IsMap())
        throw std::runtime_error("hipdiag missing sweep section");
    config.max_amplitude = expect(sweep, "max_amplitude", .02f);
    config.max_velocity = expect(sweep, "max_velocity", .05f);
    config.max_accel = expect(sweep, "max_accel", .5f);
    config.min_settle_seconds = expect(sweep, "min_settle_seconds", 1.f);
    return config;
}

Controller::Controller(Config config) : config_(std::move(config)) {}

void Controller::arm() {
    tick_ = 0;
    last_offset_ = 0.f;
    last_phase_ = "hold";
    last_raw_.fill(0.f);
    armed_ = true;
}

void Controller::stop() { armed_ = false; }

void Controller::load_plan(const std::filesystem::path& csv) {
    std::ifstream file(csv);
    if (!file.is_open()) plan_reject("cannot open " + csv.string());

    SweepPlan plan;
    std::string line;
    unsigned line_no = 0;
    bool header_seen = false;
    long expected_tick = 0;
    std::string meta_axis;
    float meta_amplitude = -1.f;
    int meta_rate = -1;
    while (std::getline(file, line)) {
        ++line_no;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty()) continue;
        if (line[0] == '#') {
            if (line.rfind("# axis: ", 0) == 0) {
                meta_axis = line.substr(8);
            } else if (line.rfind("# amplitude: ", 0) == 0) {
                meta_amplitude = std::stof(line.substr(13));
            } else if (line.rfind("# rate_hz: ", 0) == 0) {
                meta_rate = std::stoi(line.substr(11));
            }
            continue;
        }
        if (!header_seen) {
            if (line != "tick,offset,phase")
                plan_reject("line " + std::to_string(line_no) +
                            ": expected header tick,offset,phase");
            header_seen = true;
            continue;
        }
        const auto c1 = line.find(',');
        const auto c2 = c1 == std::string::npos ? std::string::npos
                                                : line.find(',', c1 + 1);
        if (c1 == std::string::npos || c2 == std::string::npos ||
            line.find(',', c2 + 1) != std::string::npos)
            plan_reject("line " + std::to_string(line_no) + ": expected 3 columns");
        const long tick = std::stol(line.substr(0, c1));
        const float offset = std::stof(line.substr(c1 + 1, c2 - c1 - 1));
        const std::string phase = line.substr(c2 + 1);
        if (tick != expected_tick)
            plan_reject("line " + std::to_string(line_no) + ": tick " +
                        std::to_string(tick) + " breaks the consecutive "
                        "50 Hz sequence (expected " +
                        std::to_string(expected_tick) + ")");
        if (!std::isfinite(offset))
            plan_reject("line " + std::to_string(line_no) + ": non-finite offset");
        if (phase != "hold" && phase != "move" && phase != "settle" && phase != "final")
            plan_reject("line " + std::to_string(line_no) + ": unknown phase '" +
                        phase + "'");
        plan.offset.push_back(offset);
        plan.phase.push_back(phase);
        ++expected_tick;
    }
    if (!header_seen) plan_reject("missing header");
    const std::size_t n = plan.offset.size();
    if (n < 150) plan_reject("plan too short (" + std::to_string(n) + " ticks, min 150)");
    if (n > 15000) plan_reject("plan too long (" + std::to_string(n) + " ticks, max 15000)");
    if (meta_axis.empty()) plan_reject("missing '# axis:' metadata");
    if (meta_rate != 50) plan_reject("rate_hz metadata must be 50");
    if (meta_amplitude < 0.f) plan_reject("missing '# amplitude:' metadata");

    // Axis: must resolve to one of the four hips in contract order.
    plan.axis_name = meta_axis;
    plan.axis_index = -1;
    for (std::size_t i = 0; i < MotorCount; ++i)
        if (config_.joint_names[i] == meta_axis) plan.axis_index = int(i);
    if (plan.axis_index < 0 || plan.axis_index >= int(HipCount))
        plan_reject("axis '" + meta_axis + "' is not one of the four hips");

    // Amplitude cap and metadata cross-check.
    float max_abs = 0.f;
    for (float v : plan.offset) max_abs = std::max(max_abs, std::abs(v));
    plan.amplitude = max_abs;
    if (max_abs > config_.max_amplitude + 1e-9f)
        plan_reject("amplitude " + std::to_string(max_abs) +
                    " exceeds the yaml cap " + std::to_string(config_.max_amplitude));
    if (std::abs(max_abs - meta_amplitude) > 1e-6f)
        plan_reject("amplitude metadata " + std::to_string(meta_amplitude) +
                    " != actual max |offset| " + std::to_string(max_abs));

    // Endpoints: starts and ends at offset 0; the first 100 ticks (the 2 s
    // PolicyHandoff window) hold offset 0 so the handoff blend is a no-op.
    if (std::abs(plan.offset.front()) > 1e-9f ||
        std::abs(plan.offset.back()) > 1e-9f)
        plan_reject("plan must start and end at offset 0");
    for (std::size_t t = 0; t < n && t < 100; ++t)
        if (std::abs(plan.offset[t]) > 1e-9f)
            plan_reject("tick " + std::to_string(t) +
                        " moves before the 2 s handoff window is complete");
    if (plan.phase.front() != "hold")
        plan_reject("first phase must be 'hold'");

    // Velocity / acceleration bounds (per 50 Hz tick, no exceptions: a
    // single out-of-bound step rejects the whole plan). The 1e-7 epsilon
    // absorbs the CSV round-trip noise (planner writes %.6f; re-parsed
    // float32 offsets at 0.02-magnitude carry up to ~8e-9 of step/delta
    // noise), so a plan built EXACTLY at the contract bound still loads.
    // The smallest real violation is one planner quantum (0.0002) above the
    // bound — 2000x the epsilon — and still rejects.
    const float step_bound = config_.max_velocity * config_.dt + 1e-7f;
    const float accel_bound = config_.max_accel * config_.dt * config_.dt + 1e-7f;
    for (std::size_t t = 1; t < n; ++t) {
        const float step = std::abs(plan.offset[t] - plan.offset[t - 1]);
        if (step > step_bound)
            plan_reject("tick " + std::to_string(t) + ": step " +
                        std::to_string(step) + " exceeds " +
                        std::to_string(step_bound));
        if (t >= 2) {
            const float prev = plan.offset[t - 1] - plan.offset[t - 2];
            const float now = plan.offset[t] - plan.offset[t - 1];
            if (std::abs(now - prev) > accel_bound)
                plan_reject("tick " + std::to_string(t) + ": accel step " +
                            std::to_string(std::abs(now - prev)) + " exceeds " +
                            std::to_string(accel_bound));
        }
    }

    // Settle structure: every settle run is at least min_settle_seconds,
    // and every direction reversal at nonzero offset sits inside a settle
    // run (waypoints must be HELD, not driven through).
    const std::size_t min_settle_ticks =
        std::size_t(std::lround(config_.min_settle_seconds / config_.dt));
    auto run_length = [&](std::size_t i) {
        std::size_t begin = i;
        while (i < n && plan.phase[i] == plan.phase[begin]) ++i;
        return i - begin;
    };
    for (std::size_t i = 0; i < n;) {
        const std::size_t len = run_length(i);
        if (plan.phase[i] == "settle") {
            ++plan.settle_runs;
            if (len < min_settle_ticks)
                plan_reject("settle run at tick " + std::to_string(i) + " is " +
                            std::to_string(len) + " ticks (< " +
                            std::to_string(min_settle_ticks) + ")");
        }
        i += len;
    }
    float last_dir = 0.f;
    for (std::size_t t = 1; t < n; ++t) {
        const float d = plan.offset[t] - plan.offset[t - 1];
        if (std::abs(d) <= 1e-12f) continue;
        const float dir = d > 0.f ? 1.f : -1.f;
        if (last_dir != 0.f && dir != last_dir &&
            std::abs(plan.offset[t - 1]) > 1e-9f) {
            // Reversal: the extremum tick t-1 must be a held waypoint.
            if (plan.phase[t - 1] != "settle")
                plan_reject("reversal at tick " + std::to_string(t - 1) +
                            " (offset " + std::to_string(plan.offset[t - 1]) +
                            ") is not inside a settle run");
            // The reversal must happen after the settle hold, not inside
            // the first ticks of it (waypoint actually held).
            std::size_t s = t - 1;
            while (s > 0 && plan.phase[s - 1] == "settle") --s;
            if (t - 1 - s + 1 < min_settle_ticks)
                plan_reject("reversal at tick " + std::to_string(t - 1) +
                            " occurs before the settle hold completed");
        }
        last_dir = dir;
    }

    plan_ = std::move(plan);
    has_plan_ = true;
    std::cout << "HIPDIAG_PLAN axis=" << plan_.axis_name
              << " axis_index=" << plan_.axis_index
              << " ticks=" << plan_.offset.size()
              << " duration_s=" << plan_.offset.size() * StepDt
              << " amplitude=" << plan_.amplitude
              << " settle_runs=" << plan_.settle_runs
              << " walk_cap_ms=" << plan_walk_cap_ms()
              << " cycle_cap_ms=" << plan_cycle_cap_ms() << '\n';
}

int Controller::plan_walk_cap_ms() const {
    if (!has_plan_) return 30000;
    const long long total_ms = (long long)plan_.offset.size() * 2000 / 100;
    return int(std::max<long long>(1000, total_ms - 2000 + 1500));
}

int Controller::plan_cycle_cap_ms() const {
    if (!has_plan_) return 60000;
    const long long total_ms = (long long)plan_.offset.size() * 2000 / 100;
    return int(total_ms + 45000);
}

Targets Controller::step(const SensorState& sensors, const Vector3& command,
                         float age_seconds) {
    if (!armed_) return {};
    const bool bad_command = std::abs(command[0]) > 1e-6f ||
        std::abs(command[1]) > 1e-6f || std::abs(command[2]) > 1e-6f;
    if (!(age_seconds >= 0.f) || age_seconds > .05f || bad_command ||
        !finite(sensors.position) || !finite(sensors.velocity)) {
        armed_ = false;
        last_phase_ = "disarmed";
        last_raw_.fill(0.f);
        return {};
    }
    const std::size_t n = plan_.offset.size();
    const std::size_t idx = n ? std::min<std::size_t>(tick_, n - 1) : 0;
    const float offset = has_plan_ ? plan_.offset[idx] : 0.f;
    last_offset_ = offset;
    if (has_plan_) last_phase_ = plan_.phase[idx];
    ++tick_;

    Targets t{};
    t.active = true;
    for (std::size_t i = 0; i < MotorCount; ++i) {
        if (i < LegJointCount) {
            t.motors[i].q = config_.defaults[i] +
                (has_plan_ && int(i) == plan_.axis_index ? offset : 0.f);
            t.motors[i].kp = config_.stiffness[i];
            t.motors[i].kd = config_.damping[i];
        } else {
            t.motors[i].dq = 0.f;
            t.motors[i].kp = 0.f;
            t.motors[i].kd = config_.damping[i];
        }
        t.action[i] = i < LegJointCount ? t.motors[i].q : t.motors[i].dq;
    }
    last_raw_ = t.action;
    return t;
}

}  // namespace as2w_hipdiag_deploy
