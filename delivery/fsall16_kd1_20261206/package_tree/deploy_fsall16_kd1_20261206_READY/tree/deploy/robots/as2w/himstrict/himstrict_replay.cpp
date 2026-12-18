#include "himstrict_controller.hpp"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Offline fixture replay for the HIMSTRICT candidate (build with
// AS2W_HIMSTRICT_REPLAY_TESTING; the field binary never defines it).
//
// The HIMSTRICT controller carries NO hidden filter state (no low-pass, no
// integrator): its only state is the 6-frame history and last_action, both of
// which follow deterministically from the sensor stream itself. The replay
// therefore runs the REAL step() path over the delivered 200-frame tape
// (replay/tape_contract.json, rendered to a whitespace CSV by
// tools/himstrict_cpp_parity.py) with no state injection at all.
//
// Fixture rows (whitespace CSV, one row per tape frame):
//   reset(1) quat_wxyz(4) gyro_body(3) cmd(3) q16(16) dq16(16)
//   expected_obs(342) expected_raw(16) leg_target(12) wheel_dq(4)
// reset=1 on the first row of each tape segment (zero/fwd/rev/yaw+): the
// delivered tape restarts the observation history there (6 copies of the
// current frame, last_action = 0) and the replay re-arms the controller.
//
// Output: per-run max abs errors and HIMSTRICT_REPLAY_PASS / FAIL; exit 0
// only when every channel is inside its threshold.

namespace {

// Thresholds follow the established cross-arch parity standard (flatstep,
// hardware-validated 2026-11-26): 1e-5 for obs/raw/target channels. The
// residual is float32 rounding across x86 (SSE) and ARM64 (NEON/FMA) —
// measured 2.6e-6 on x86 and 5.5e-6 on ARM64, ~1e-6 relative to max|obs| 3.5.
// leg_q/wheel_dq keep wider budgets because their magnitudes are larger
// (leg targets up to 1.35 rad, wheel dq up to 10x|raw|).
constexpr double kTolObs = 1e-5;
constexpr double kTolRaw = 1e-5;
constexpr double kTolLegQ = 1e-4;
constexpr double kTolWheelDq = 1e-3;

std::vector<double> read_row(std::ifstream& in, std::size_t n) {
    std::vector<double> v(n);
    for (std::size_t i = 0; i < n; ++i)
        if (!(in >> v[i])) throw std::runtime_error("fixture row truncated");
    return v;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "usage: himstrict_replay <fixture.csv>\n";
        return 2;
    }
    std::ifstream in(argv[1]);
    if (!in) {
        std::cerr << "cannot open fixture " << argv[1] << "\n";
        return 2;
    }
    const auto yaml = std::filesystem::path(argv[1]);
    (void)yaml;

    using namespace as2w_himstrict_deploy;
    // The fixture generator pins the deploy.yaml path via the environment so
    // the replay loads the same contract the field binary loads.
    const char* yaml_env = std::getenv("HIMSTRICT_DEPLOY_YAML");
    if (!yaml_env) {
        std::cerr << "HIMSTRICT_DEPLOY_YAML not set\n";
        return 2;
    }
    Controller controller(load_config(std::filesystem::path(yaml_env)));
    controller.arm();

    double max_obs = 0, max_raw = 0, max_leg_q = 0, max_wheel_dq = 0;
    unsigned frames = 0;
    try {
        for (;;) {
            const auto reset = read_row(in, 1);
            const auto quat = read_row(in, 4);
            const auto gyro = read_row(in, 3);
            const auto cmd = read_row(in, 3);
            const auto q16 = read_row(in, 16);
            const auto dq16 = read_row(in, 16);
            const auto obs = read_row(in, ObsDim);
            const auto raw = read_row(in, ActionDim);
            const auto leg_q = read_row(in, LegJointCount);
            const auto wheel_dq = read_row(in, 4);

            SensorState s{};
            for (std::size_t i = 0; i < 4; ++i) s.body_to_world_wxyz[i] = static_cast<float>(quat[i]);
            for (std::size_t i = 0; i < 3; ++i) s.gyro[i] = static_cast<float>(gyro[i]);
            for (std::size_t i = 0; i < MotorCount; ++i) {
                s.position[i] = static_cast<float>(q16[i]);
                s.velocity[i] = static_cast<float>(dq16[i]);
            }
            if (reset[0] > 0.5) controller.arm();  // tape segment boundary
            const Targets t = controller.step(
                s, Vector3{static_cast<float>(cmd[0]), static_cast<float>(cmd[1]),
                           static_cast<float>(cmd[2])},
                0.f);
            if (!t.active) {
                std::cerr << "controller disarmed at frame " << frames << "\n";
                return 1;
            }
            const auto& got_obs = controller.last_observation();
            for (std::size_t i = 0; i < ObsDim; ++i)
                max_obs = std::max(max_obs,
                    std::abs(static_cast<double>(got_obs[i]) - obs[i]));
            const auto& got_raw = controller.last_raw_action();
            for (std::size_t i = 0; i < ActionDim; ++i)
                max_raw = std::max(max_raw,
                    std::abs(static_cast<double>(got_raw[i]) - raw[i]));
            for (std::size_t i = 0; i < LegJointCount; ++i) {
                if (std::abs(t.motors[i].kp - LegKp) > 1e-6f ||
                    std::abs(t.motors[i].kd - LegKd) > 1e-6f)
                    throw std::runtime_error("leg gain contract mismatch in replay");
                max_leg_q = std::max(max_leg_q,
                    std::abs(static_cast<double>(t.motors[i].q) - leg_q[i]));
            }
            for (std::size_t i = 0; i < 4; ++i) {
                if (t.motors[LegJointCount + i].kp != WheelKp ||
                    std::abs(t.motors[LegJointCount + i].kd - WheelKd) > 1e-6f)
                    throw std::runtime_error("wheel gain contract mismatch in replay");
                max_wheel_dq = std::max(max_wheel_dq,
                    std::abs(static_cast<double>(t.motors[LegJointCount + i].dq) - wheel_dq[i]));
            }
            ++frames;
        }
    } catch (const std::runtime_error& e) {
        if (std::string(e.what()) != "fixture row truncated" || frames == 0) {
            std::cerr << "replay error after " << frames << " frames: " << e.what() << "\n";
            return 1;
        }
    }

    std::cout << "HIMSTRICT_REPLAY frames=" << frames
              << " max|obs|=" << max_obs
              << " max|raw|=" << max_raw
              << " max|leg_q|=" << max_leg_q
              << " max|wheel_dq|=" << max_wheel_dq << '\n';
    const bool pass = frames > 0 && max_obs <= kTolObs && max_raw <= kTolRaw &&
        max_leg_q <= kTolLegQ && max_wheel_dq <= kTolWheelDq;
    std::cout << (pass ? "HIMSTRICT_REPLAY_PASS" : "HIMSTRICT_REPLAY_FAIL") << '\n';
    return pass ? 0 : 1;
}
